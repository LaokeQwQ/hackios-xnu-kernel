/*
 * /dev/annibale-audio: the sound that iOS plays (see sys/annibale_audio.h).
 *
 * What is written goes two ways:
 *
 *   to a sink   AudioReach on the phone or virtio sound under QEMU. A
 *               worker with an open USB playback stream temporarily
 *               takes the local output, retaining its normal fallback.
 *
 *   into a recording, with boot-arg rec_sound=N: the first N seconds of sound are also kept
 *               in one piece of memory that is left in place when the kernel returns to the
 *               loader, which hands it to the host ("xl sound"; under QEMU, the monitor's
 *               pmemsave), where tools/sound.py makes a WAV file of it. Only what is played
 *               takes room, the silence in between does not: every write is stored with the
 *               time it was made.
 *
 *                 struct rec_header, then per write: struct rec_block, frames * 4 bytes
 *
 *               With rec_sound_fed=1 as well, the recording has instead what the speakers' guard
 *               let through (annibale_guard.c, on the phone): what reaches the amplifiers. With
 *               rec_sound_mic=1, what the main microphone hears (mic=3), in both
 *               channels.
 *
 * When the writer has stopped, a line in the log says how long it wrote, at what rate, how much
 * of it was not silence and how loud: the only way to "hear" a machine one cannot listen to.
 * (The audio server writes for as long as its device runs, a second or two beyond the sound.)
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread_call.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <miscfs/devfs/devfs.h>
#include <pexpert/pexpert.h>
#include <sys/conf.h>
#include <sys/errno.h>
#include <sys/proc.h>
#include <sys/annibale_rpmh.h>
#include <sys/annibale_audio.h>
#include <sys/annibale_ir.h>
#include <sys/systm.h>
#include <sys/sysctl.h>
#include <sys/uio.h>
#include <vm/vm_kern.h>

extern uint64_t kvtophys(vm_offset_t va);       /* pmap_paddr_t */

#define CHUNK_FRAMES    1024            /* what one pass of write() moves */
#define QUIET_MS        500             /* no write for this long: the writer has stopped */
#define SILENCE         8               /* samples no larger than this are silence */
#define REC_MAX_SECONDS 1200            /* 220 MB */

struct rec_header {
	char     magic[8];              /* "RWSND001" */
	uint32_t rate, channels;        /* ANNIBALE_AUDIO_RATE, ANNIBALE_AUDIO_CHANNELS; the samples are 16-bit */
	uint32_t blocks;
	uint32_t reserved;
};
struct rec_block {
	uint64_t nanoseconds;           /* when it was written, since the kernel started */
	uint32_t frames;
	uint32_t reserved;
};

/* { physical address, bytes, kernel address } of the recording, for the loader: osfmk/arm64/loader_return.c */
extern uint64_t loader_sound[3];

static LCK_GRP_DECLARE(audio_lck_grp, "annibale-audio");
static LCK_MTX_DECLARE(audio_lock, &audio_lck_grp);

static annibale_audio_sink_t audio_sink;

#include "annibale_usb_route.inc"

/* A USB epoch means the DAC is connected, not that it may play every
 * CoreAudio path. The receiver is a separate, explicitly local device. */
enum audio_pcm_path {
	PCM_PATH_MEDIA,
	PCM_PATH_RECEIVER,
	PCM_PATH_SWITCHING,
	PCM_PATH_BLOCKED,
};
static enum audio_pcm_path pcm_path;

static const char *
pcm_sink_name(void)
{
	if (pcm_path == PCM_PATH_SWITCHING || pcm_path == PCM_PATH_BLOCKED) {
		return "blocked";
	}
	if (pcm_path == PCM_PATH_RECEIVER) {
		return audio_sink ? "receiver" : "none";
	}
	return usb_pcm.epoch ? "usb" : audio_sink ? "local" : "none";
}

/* Do not hold audio_lock across the amplifier power sequence. Reject
 * concurrent switches and suppress PCM until the outcome is known. A
 * changed path gets a fresh HAL volume; never reuse the receiver gain. */
static int
pcm_set_route(uint32_t route)
{
	if (route != ANNIBALE_AUDIO_ROUTE_SPEAKER && route != ANNIBALE_AUDIO_ROUTE_RECEIVER) {
		return EINVAL;
	}
	enum audio_pcm_path next = route == ANNIBALE_AUDIO_ROUTE_RECEIVER ?
	    PCM_PATH_RECEIVER : PCM_PATH_MEDIA;
	lck_mtx_lock(&audio_lock);
	enum audio_pcm_path previous = pcm_path;
	if (previous == PCM_PATH_SWITCHING) {
		lck_mtx_unlock(&audio_lock);
		return EBUSY;
	}
	pcm_path = PCM_PATH_SWITCHING;
	if (previous != next) {
		usb_pcm_volume(0, true);
		/* Same lock order as audio_play(). The HAL control worker can
		 * retry on fresh demand; never wait for DSP completions here. */
		if (!annibale_audio_reach_end_route(audio_sink)) {
			pcm_path = PCM_PATH_BLOCKED;
			lck_mtx_unlock(&audio_lock);
			return EBUSY;
		}
	}
	lck_mtx_unlock(&audio_lock);
	bool ok = annibale_audio_amp_set_route(route);
	lck_mtx_lock(&audio_lock);
	if (!ok && previous == next) {
		usb_pcm_volume(0, true);
	}
	pcm_path = ok ? next : PCM_PATH_BLOCKED;
	lck_mtx_unlock(&audio_lock);
	return ok ? 0 : EIO;
}

static uint8_t *rec_base;
static bool rec_fed;                    /* boot-arg rec_sound_fed=1: what the guard let through is recorded, not what was written */
static bool rec_mic;                    /* boot-arg rec_sound_mic=1: what the microphone hears */
static uint64_t rec_size, rec_used;
static uint64_t rec_frames, rec_frames_max;

SYSCTL_DECL(_kern_annibale);

/* Counters are cumulative across USB streams. Submitted frames were
 * accepted by the host; these counters do not claim audible playback. */
static int
annibale_sound_route(__unused struct sysctl_oid *oidp, __unused void *arg1,
    __unused int arg2, struct sysctl_req *req)
{
	char text[320];
	lck_mtx_lock(&audio_lock);
	int len = snprintf(text, sizeof(text),
	    "sink=%s epoch=%llu slot=%llu buffered=%u accepted=%llu dropped=%llu "
	    "discarded=%llu retries=%llu submitted=%llu\n",
	    pcm_sink_name(),
	    (unsigned long long)usb_pcm.epoch, (unsigned long long)usb_pcm.slot,
	    usb_pcm.head - usb_pcm.tail, (unsigned long long)usb_pcm.accepted,
	    (unsigned long long)usb_pcm.dropped, (unsigned long long)usb_pcm.discarded,
	    (unsigned long long)usb_pcm.retries, (unsigned long long)usb_pcm.submitted);
	lck_mtx_unlock(&audio_lock);
	if (len < 0 || (size_t)len >= sizeof(text)) {
		return EOVERFLOW;
	}
	return SYSCTL_OUT(req, text, (size_t)len + 1);
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, sound_route, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, annibale_sound_route, "A", "Local HAL sink, USB stream and input frame counts");

static int
annibale_sound_snapshot(__unused struct sysctl_oid *oidp, __unused void *arg1,
    __unused int arg2, struct sysctl_req *req)
{
	struct rec_header header;
	const uint8_t *data;
	size_t capacity, used;

	lck_mtx_lock(&audio_lock);
	data = rec_base;
	capacity = (size_t)rec_size;
	used = (size_t)rec_used;
	if (data != NULL) {
		memcpy(&header, data, sizeof(header));
	}
	lck_mtx_unlock(&audio_lock);

	/* Size queries report the fixed allocation size; appends only change used. */
	if (req->oldptr == USER_ADDR_NULL) {
		return SYSCTL_OUT(req, NULL, capacity);
	}
	if (data == NULL) {
		return 0;
	}
	/* Blocks below used are immutable; only the header's block count needs a private copy. */
	int error = SYSCTL_OUT(req, &header, sizeof(header));
	return error != 0 ? error : SYSCTL_OUT(req, data + sizeof(header), used - sizeof(header));
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, sound_snapshot, CTLTYPE_OPAQUE | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, annibale_sound_snapshot, "S", "Completed RWSND001 blocks; size queries return recording capacity");

/* the stretch of writing in progress */
static uint64_t stretch_first, stretch_last;    /* mach_absolute_time() of its first and its latest write */
static uint64_t stretch_frames, stretch_latest; /* frames written, and how many of them by the latest write */
static uint64_t stretch_sound, stretch_lost;    /* frames in writes that were not silence; frames the sink did not take */
static uint32_t stretch_peak;                   /* the largest sample, as an absolute value */
static thread_call_t report_call;
static bool report_armed;

static void
audio_report(__unused thread_call_param_t p0, __unused thread_call_param_t p1)
{
	uint64_t frames, latest, sound, lost, deadline, since = 0, lasted = 0;
	uint32_t loudest;

	lck_mtx_lock(&audio_lock);
	absolutetime_to_nanoseconds(mach_absolute_time() - stretch_last, &since);
	if (since < QUIET_MS * NSEC_PER_MSEC) {
		/* still writing: look again later */
		clock_interval_to_deadline(2 * QUIET_MS, NSEC_PER_MSEC, &deadline);
		thread_call_enter_delayed(report_call, deadline);
		lck_mtx_unlock(&audio_lock);
		return;
	}
	absolutetime_to_nanoseconds(stretch_last - stretch_first, &lasted);
	frames = stretch_frames;
	latest = stretch_latest;
	sound = stretch_sound;
	lost = stretch_lost;
	loudest = stretch_peak;
	stretch_frames = stretch_sound = stretch_lost = 0;
	stretch_peak = 0;
	report_armed = false;
	lck_mtx_unlock(&audio_lock);

	printf("annibale-audio: %llu.%02llu s written", frames / ANNIBALE_AUDIO_RATE,
	    frames % ANNIBALE_AUDIO_RATE * 100 / ANNIBALE_AUDIO_RATE);
	if (lasted >= NSEC_PER_SEC) {
		/* what was written before the latest write took the time between the first and the latest */
		printf(" at %llu frames a second", (frames - latest) * NSEC_PER_SEC / lasted);
	}
	printf(", %llu.%02llu s of it sound, peak %u%% of full scale", sound / ANNIBALE_AUDIO_RATE,
	    sound % ANNIBALE_AUDIO_RATE * 100 / ANNIBALE_AUDIO_RATE, loudest * 100 / 32768);
	if (lost) {
		printf(", %llu ms lost (the sink was full)", lost * 1000 / ANNIBALE_AUDIO_RATE);
	}
	printf("\n");
}

/* With audio_lock held. */
static void
audio_record(const int16_t *frames, uint32_t count)
{
	struct rec_header *header = (struct rec_header *)(void *)rec_base;
	struct rec_block *block;
	uint64_t bytes = (uint64_t)count * ANNIBALE_AUDIO_FRAME;

	if (rec_base == NULL || rec_frames >= rec_frames_max || rec_used + sizeof(*block) + bytes > rec_size) {
		return;
	}
	block = (struct rec_block *)(void *)(rec_base + rec_used);
	absolutetime_to_nanoseconds(mach_absolute_time(), &block->nanoseconds);
	block->frames = count;
	block->reserved = 0;
	memcpy(block + 1, frames, bytes);
	rec_used += sizeof(*block) + bytes;
	rec_frames += count;
	header->blocks++;
	loader_sound[1] = rec_used;
	if (rec_frames >= rec_frames_max) {
		printf("annibale-audio: recording finished: %llu s in %u writes\n", rec_frames / ANNIBALE_AUDIO_RATE, header->blocks);
	}
}

bool
annibale_audio_recording_fed(void)
{
	return rec_fed && rec_base != NULL && rec_frames < rec_frames_max;
}

bool
annibale_audio_recording_mic(void)
{
	return rec_mic && rec_base != NULL && rec_frames < rec_frames_max;
}

/* From the speakers' feeder: what the guard let through, into the recording (rec_sound_fed=1). */
void
annibale_audio_record_fed(const int16_t *frames, uint32_t count)
{
	lck_mtx_lock(&audio_lock);
	audio_record(frames, count);
	lck_mtx_unlock(&audio_lock);
}

static void
audio_play(const int16_t *frames, uint32_t count)
{
	uint32_t loudest = 0, taken = 0;
	uint64_t deadline;

	for (uint32_t i = 0; i < count * ANNIBALE_AUDIO_CHANNELS; i++) {
		uint32_t level = frames[i] < 0 ? -(int32_t)frames[i] : frames[i];

		if (level > loudest) {
			loudest = level;
		}
	}
	lck_mtx_lock(&audio_lock);
	if (!rec_fed && !rec_mic) {
		audio_record(frames, count);
	}
	if (pcm_path == PCM_PATH_MEDIA && usb_pcm.epoch) {
		taken = usb_pcm_write(frames, count);
	} else if ((pcm_path == PCM_PATH_MEDIA || pcm_path == PCM_PATH_RECEIVER) && audio_sink != NULL) {
		taken = audio_sink(frames, count);
	}
	stretch_lost += count - taken;
	stretch_last = mach_absolute_time();
	if (stretch_frames == 0) {
		stretch_first = stretch_last;
	}
	stretch_frames += count;
	stretch_latest = count;
	if (loudest > SILENCE) {
		stretch_sound += count;
	}
	if (loudest > stretch_peak) {
		stretch_peak = loudest;
	}
	if (!report_armed && report_call != NULL) {
		report_armed = true;
		clock_interval_to_deadline(2 * QUIET_MS, NSEC_PER_MSEC, &deadline);
		thread_call_enter_delayed(report_call, deadline);
	}
	lck_mtx_unlock(&audio_lock);
}

void
annibale_audio_set_sink(const char *name, annibale_audio_sink_t sink)
{
	lck_mtx_lock(&audio_lock);
	audio_sink = sink;
	lck_mtx_unlock(&audio_lock);
	printf("annibale-audio: sound goes to %s\n", name);
}

static int
audio_open(__unused dev_t dev, __unused int flags, __unused int devtype, __unused struct proc *p)
{
	return 0;
}

static int
audio_close(__unused dev_t dev, __unused int flags, __unused int devtype, __unused struct proc *p)
{
	return 0;
}

extern bool annibale_audio_reach_failed(void);

/* Report a stopped DSP before uiomove consumes the caller's frames. This
 * is distinct from a full ring (best-effort) or an independent USB DAC. */
static int
audio_write(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	int16_t frames[CHUNK_FRAMES * ANNIBALE_AUDIO_CHANNELS];
	int error = 0;

	if (annibale_audio_reach_failed()) {
		lck_mtx_lock(&audio_lock);
		bool local = audio_sink != NULL && (pcm_path == PCM_PATH_RECEIVER ||
		    (pcm_path == PCM_PATH_MEDIA && !usb_pcm.epoch));
		lck_mtx_unlock(&audio_lock);
		if (local) {
			return EIO;
		}
	}
	while (uio_resid(uio) >= ANNIBALE_AUDIO_FRAME) {
		user_ssize_t bytes = uio_resid(uio);

		if (bytes > (user_ssize_t)sizeof(frames)) {
			bytes = sizeof(frames);
		}
		bytes -= bytes % ANNIBALE_AUDIO_FRAME;
		error = uiomove((caddr_t)frames, (int)bytes, uio);
		if (error) {
			break;
		}
		audio_play(frames, (uint32_t)(bytes / ANNIBALE_AUDIO_FRAME));
	}
	return error;
}

/* the speakers' volume, as iOS sets it (sys/annibale_audio.h): kept for the sink's driver to look at */
static uint32_t volume_below, volume_generation;
static bool volume_muted;

extern void annibale_audio_reach_wake(void);

static int
audio_ioctl(__unused dev_t dev, u_long command, caddr_t data, __unused int flags, __unused struct proc *p)
{
	const struct annibale_audio_volume *volume = (const struct annibale_audio_volume *)(const void *)data;

	if (command == ANNIBALE_AUDIO_SET_ROUTE) {
		const struct annibale_audio_route *route = (const struct annibale_audio_route *)(const void *)data;

		return pcm_set_route(route->route);
	}
	if (command != ANNIBALE_AUDIO_SET_VOLUME) {
		return ENOTTY;
	}
	lck_mtx_lock(&audio_lock);
	if (pcm_path == PCM_PATH_SWITCHING || pcm_path == PCM_PATH_BLOCKED) {
		int error = pcm_path == PCM_PATH_SWITCHING ? EBUSY : EIO;
		lck_mtx_unlock(&audio_lock);
		return error;
	}
	volume_below = volume->below;
	volume_muted = volume->muted != 0;
	if (pcm_path == PCM_PATH_MEDIA) {
		usb_pcm_volume(volume_below, volume_muted);
	}
	volume_generation++;
	lck_mtx_unlock(&audio_lock);
	annibale_audio_reach_wake();
	printf("annibale-audio: the volume: %s%u.%03u dB under the loudest\n", volume->muted ? "muted; " : "", volume->below / 8,
	    volume->below % 8 * 125);
	return 0;
}

bool
annibale_audio_volume(uint32_t *below, bool *muted, uint32_t *generation)
{
	lck_mtx_lock(&audio_lock);
	*below = volume_below;
	*muted = volume_muted;
	*generation = volume_generation;
	lck_mtx_unlock(&audio_lock);
	return *generation != 0;
}

extern int annibale_mic_read(struct uio *uio, int ioflag);

static int
audio_read(__unused dev_t dev, struct uio *uio, int ioflag)
{
	return annibale_mic_read(uio, ioflag);
}

static const struct cdevsw audio_cdevsw = {
	.d_open = audio_open, .d_close = audio_close, .d_read = audio_read, .d_write = audio_write,
	.d_ioctl = audio_ioctl, .d_stop = eno_stop, .d_reset = eno_reset, .d_select = eno_select,
	.d_mmap = eno_mmap, .d_strategy = eno_strat, .d_type = 0
};

static void
audio_recording_init(void)
{
	struct rec_header *header;
	uint32_t seconds = 0, fed = 0;
	vm_offset_t memory = 0;
	uint64_t size;

	if (!PE_parse_boot_argn("rec_sound", &seconds, sizeof(seconds)) || seconds == 0) {
		return;
	}
	if (seconds > REC_MAX_SECONDS) {
		seconds = REC_MAX_SECONDS;
	}
	/* the samples, and a block header for every write of ten milliseconds or more */
	size = sizeof(*header) + (uint64_t)seconds * (ANNIBALE_AUDIO_RATE * ANNIBALE_AUDIO_FRAME + 100 * sizeof(struct rec_block));
	size = round_page(size);
	/* one piece of physical memory: the loader will send it over USB as it lies */
	if (kmem_alloc_contig(kernel_map, &memory, size, PAGE_MASK, 0, 0, KMA_KOBJECT | KMA_ZERO | KMA_DATA,
	    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		printf("annibale-audio: no memory for a recording of %u s (%llu MB)\n", seconds, size >> 20);
		return;
	}
	header = (struct rec_header *)memory;
	memcpy(header->magic, "RWSND001", 8);
	header->rate = ANNIBALE_AUDIO_RATE;
	header->channels = ANNIBALE_AUDIO_CHANNELS;
	rec_size = size;
	rec_used = sizeof(*header);
	rec_frames_max = (uint64_t)seconds * ANNIBALE_AUDIO_RATE;
	rec_base = (uint8_t *)memory;
	loader_sound[0] = kvtophys(memory);
	loader_sound[1] = rec_used;
	loader_sound[2] = (uint64_t)memory;
	PE_parse_boot_argn("rec_sound_fed", &fed, sizeof(fed));
	rec_fed = fed != 0;
	fed = 0;
	PE_parse_boot_argn("rec_sound_mic", &fed, sizeof(fed));
	rec_mic = fed != 0;
	printf("annibale-audio: recording the first %u s of sound%s, into %llu MB at %#llx\n", seconds,
	    rec_fed ? " as the speakers' guard lets it through" : rec_mic ? " the microphone hears (in both channels)" : "", size >> 20,
	    loader_sound[0]);
}

void
annibale_audio_init(void)
{
	annibale_reboot_probe();
	annibale_pon_log();
	int major = cdevsw_add(-1, &audio_cdevsw);

	if (major < 0 || devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "annibale-audio") == NULL) {
		printf("annibale-audio: cannot create the device\n");
		return;
	}
	report_call = thread_call_allocate(audio_report, NULL);
	audio_recording_init();
	annibale_virtio_sound_init();
	annibale_haptic_init();
	annibale_buttons_init();
	annibale_battery_init();
	annibale_torch_init();
	annibale_ir_init();
	extern void annibale_adsp_init(void);
	extern void annibale_audio_reach_init(void);
	extern void annibale_mic_init(void);
	extern void annibale_camera_init(void);
	extern void annibale_iris_init(void);
	extern void annibale_pcie_unit_start(void);
	extern void annibale_rest_start(void);
	extern bool annibale_platform_is_annibale(void);
	annibale_adsp_init();
	annibale_audio_reach_init();
	annibale_mic_init();
	/* The firmware left the display its rail, and the first vote of another device replaces that: SVS for 337 MHz. */
	(void)annibale_rpmh_arc_request(ANNIBALE_RPMH_CLIENT_DISPLAY, "mmcx.lvl", ANNIBALE_RPMPD_LEVEL_SVS);
	/* (and nobody else may be left with a vote for this one, under everything on the chip: 0 would switch it off) */
	(void)annibale_rpmh_arc_request(ANNIBALE_RPMH_CLIENT_DISPLAY, "cx.lvl", ANNIBALE_RPMPD_LEVEL_SVS);
	annibale_camera_init();
	annibale_iris_init();
	if (annibale_platform_is_annibale()) {
		annibale_pcie_unit_start();
		annibale_rest_start();
	}
	mhi_pcie_init();
	adreno8_init();                   /* boot-arg adreno8=N: the Adreno 830's stepper, on this phone (bsd/dev/adreno8.c) */
	annibale_outbox_init();            /* boot-arg outbox_mb=N: memory in one piece for kern.annibale.outbox (annibale_threads.c) */
}
