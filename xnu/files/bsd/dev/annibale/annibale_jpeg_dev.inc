/*
 * /dev/annibale-jpeg: root-only kernel-to-userland job bridge for AppleJPEGDriver
 * (Live Photo M10 / #121, included by bsd/dev/annibale/annibale_iris.c).
 *
 * Design invariants:
 *   1. Controlled via boot-arg apple_jpeg=0|1 (C default 1 on normal boot;
 *      boot_defaults=0 or explicit apple_jpeg=0 creates zero devfs node, zero
 *      queues, and zero idle wakeups; explicit apple_jpeg=1 overrides
 *      boot_defaults=0).
 *   2. Zero codec logic and zero untrusted JPEG parsing in kernel space.
 *   3. Root-only access (0600, suser() check in open()).
 *   4. Single leaf mutex (jpeg_lock) with bounded job slots; msleep() releases
 *      jpeg_lock atomically while waiting, and worker close() immediately fails
 *      every pending/in-flight job with APPLEJPEG_IORET_NOT_READY.
 */

#ifndef _ANNIBALE_JPEG_DEV_INC_
#define _ANNIBALE_JPEG_DEV_INC_

#ifndef ANNIBALE_JPEG_HOST_TEST
#include <pexpert/pexpert.h>
#include <sys/conf.h>
#include <sys/errno.h>
#include <sys/fcntl.h>
#include <sys/ioccom.h>
#include <sys/kauth.h>
#include <sys/proc.h>
#include <sys/systm.h>
#include <miscfs/devfs/devfs.h>
#include <kern/locks.h>
#include <string.h>
#endif
#include <sys/annibale_jpeg.h>

#define ANNIBALE_JPEG_MAX_SLOTS 4u

enum annibale_jpeg_slot_state {
	AJ_SLOT_FREE = 0,
	AJ_SLOT_PENDING = 1,
	AJ_SLOT_IN_FLIGHT = 2,
	AJ_SLOT_DONE = 3,
};

struct annibale_jpeg_slot {
	uint8_t state;
	uint32_t selector;
	uint32_t struct_size;
	uint32_t io_return;
	uint64_t job_id;
	int wait_chan;
	struct applejpeg_encode_ext payload;
};

static LCK_GRP_DECLARE(jpeg_lck_grp, "annibale-jpeg");
static LCK_MTX_DECLARE(jpeg_lock, &jpeg_lck_grp);

static struct annibale_jpeg_slot jpeg_slots[ANNIBALE_JPEG_MAX_SLOTS];
static struct annibale_jpeg_stats jpeg_stats;
static uint64_t jpeg_next_job_id = 1u;
static bool jpeg_worker_active;
static int jpeg_worker_wait;
static int jpeg_slot_wait;
static bool jpeg_enabled_probed;
static bool jpeg_enabled_cached;

bool
annibale_jpeg_is_enabled(void)
{
	if (!jpeg_enabled_probed) {
		uint32_t val = 1u;
		uint32_t boot_def = 1u;
		if (PE_parse_boot_argn("boot_defaults", &boot_def, sizeof(boot_def)) && boot_def == 0u) {
			val = 0u;
		}
		(void)PE_parse_boot_argn("apple_jpeg", &val, sizeof(val));
		jpeg_enabled_cached = (val != 0u);
		jpeg_enabled_probed = true;
	}
	return jpeg_enabled_cached;
}

static void
jpeg_record_completion_locked(uint32_t selector, uint32_t io_ret)
{
	if (selector == APPLEJPEG_SEL_DECODE || selector == APPLEJPEG_SEL_DECODE_V2) {
		if (io_ret == APPLEJPEG_IORET_SUCCESS) {
			jpeg_stats.decode_ok++;
		} else {
			jpeg_stats.decode_err++;
		}
		return;
	}
	if (io_ret == APPLEJPEG_IORET_SUCCESS) {
		jpeg_stats.encode_ok++;
	} else if (io_ret == APPLEJPEG_IORET_NOSPACE) {
		jpeg_stats.encode_nospace++;
	} else {
		jpeg_stats.encode_err++;
	}
}

static int
jpeg_find_free_slot_locked(void)
{
	for (uint32_t i = 0u; i < ANNIBALE_JPEG_MAX_SLOTS; i++) {
		if (jpeg_slots[i].state == AJ_SLOT_FREE) {
			return (int)i;
		}
	}
	return -1;
}

static int
jpeg_find_pending_slot_locked(void)
{
	int best = -1;
	uint64_t best_id = 0u;
	for (uint32_t i = 0u; i < ANNIBALE_JPEG_MAX_SLOTS; i++) {
		if (jpeg_slots[i].state == AJ_SLOT_PENDING) {
			if (best < 0 || jpeg_slots[i].job_id < best_id) {
				best = (int)i;
				best_id = jpeg_slots[i].job_id;
			}
		}
	}
	return best;
}

uint32_t
annibale_jpeg_submit_job(uint32_t selector, struct applejpeg_encode_ext *io_payload,
    uint32_t struct_size, uint32_t timeout_ms)
{
	if (io_payload == NULL || !annibale_jpeg_is_enabled()) {
		return APPLEJPEG_IORET_NOT_READY;
	}
	if (selector == APPLEJPEG_SEL_DECODE || selector == APPLEJPEG_SEL_ENCODE) {
		if (struct_size != APPLEJPEG_PARAMS_SIZE) {
			return APPLEJPEG_IORET_BAD_ARG;
		}
	} else if (selector == APPLEJPEG_SEL_ENCODE_EXT) {
		if (struct_size != APPLEJPEG_ENCODE_EXT_SIZE) {
			return APPLEJPEG_IORET_BAD_ARG;
		}
	} else if (selector == APPLEJPEG_SEL_ENCODE_V2 || selector == APPLEJPEG_SEL_DECODE_V2) {
		if (struct_size != APPLEJPEG_V2_SIZE) {
			return APPLEJPEG_IORET_BAD_ARG;
		}
	} else {
		return APPLEJPEG_IORET_UNSUPPORTED;
	}
	if (timeout_ms == 0u) {
		timeout_ms = ANNIBALE_JPEG_DEFAULT_TIMEOUT_MS;
	}

	struct timespec ts;
	ts.tv_sec = (time_t)(timeout_ms / 1000u);
	ts.tv_nsec = (long)((timeout_ms % 1000u) * 1000000u);

	lck_mtx_lock(&jpeg_lock);
	if (!jpeg_worker_active) {
		lck_mtx_unlock(&jpeg_lock);
		return APPLEJPEG_IORET_NOT_READY;
	}

	int idx = jpeg_find_free_slot_locked();
	while (idx < 0 && jpeg_worker_active) {
		int err = msleep(&jpeg_slot_wait, &jpeg_lock, PZERO | PCATCH, "annibale_jpeg_q", &ts);
		if (err != 0) {
			jpeg_stats.timeouts++;
			lck_mtx_unlock(&jpeg_lock);
			return APPLEJPEG_IORET_NOT_READY;
		}
		idx = jpeg_find_free_slot_locked();
	}
	if (idx < 0 || !jpeg_worker_active) {
		lck_mtx_unlock(&jpeg_lock);
		return APPLEJPEG_IORET_NOT_READY;
	}

	struct annibale_jpeg_slot *slot = &jpeg_slots[idx];
	slot->state = AJ_SLOT_PENDING;
	slot->selector = selector;
	slot->struct_size = struct_size;
	slot->io_return = APPLEJPEG_IORET_NOT_READY;
	slot->job_id = jpeg_next_job_id++;
	if (jpeg_next_job_id == 0u) {
		jpeg_next_job_id = 1u;
	}
	memset(&slot->payload, 0, sizeof(slot->payload));
	memcpy(&slot->payload, io_payload, struct_size);

	wakeup_one((caddr_t)&jpeg_worker_wait);

	uint32_t result = APPLEJPEG_IORET_NOT_READY;
	while (slot->state == AJ_SLOT_PENDING || slot->state == AJ_SLOT_IN_FLIGHT) {
		int err = msleep(&slot->wait_chan, &jpeg_lock, PZERO | PCATCH, "annibale_jpeg_j", &ts);
		if (err != 0) {
			if (slot->state != AJ_SLOT_DONE) {
				jpeg_stats.timeouts++;
				slot->state = AJ_SLOT_FREE;
				slot->job_id = 0u;
				wakeup_one((caddr_t)&jpeg_slot_wait);
				lck_mtx_unlock(&jpeg_lock);
				return APPLEJPEG_IORET_NOT_READY;
			}
			break;
		}
	}

	result = slot->io_return;
	if (result == APPLEJPEG_IORET_SUCCESS) {
		memcpy(io_payload, &slot->payload, struct_size);
	}
	slot->state = AJ_SLOT_FREE;
	slot->job_id = 0u;
	wakeup_one((caddr_t)&jpeg_slot_wait);
	lck_mtx_unlock(&jpeg_lock);
	return result;
}

static int
jpeg_dev_open(dev_t dev __unused, int flags, int devtype __unused, struct proc *p)
{
#ifndef ANNIBALE_JPEG_HOST_TEST
	kauth_cred_t cred = kauth_cred_proc_ref(p);
	int rc = suser(cred, NULL);
	kauth_cred_unref(&cred);
	if (rc != 0) {
		return rc;
	}
#else
	if (annibale_jpeg_test_suser(p) != 0) {
		return EPERM;
	}
#endif
	if ((flags & FWRITE) != 0) {
		lck_mtx_lock(&jpeg_lock);
		if (jpeg_worker_active) {
			lck_mtx_unlock(&jpeg_lock);
			return EBUSY;
		}
		jpeg_worker_active = true;
		jpeg_stats.worker_connected = 1u;
		lck_mtx_unlock(&jpeg_lock);
	}
	return 0;
}

static int
jpeg_dev_close(dev_t dev __unused, int flags __unused, int devtype __unused, struct proc *p __unused)
{
	/* BSD cdevsw d_close runs on last close of the device across all open descriptors. */
	lck_mtx_lock(&jpeg_lock);
	if (jpeg_worker_active) {
		jpeg_worker_active = false;
		jpeg_stats.worker_connected = 0u;
		for (uint32_t i = 0u; i < ANNIBALE_JPEG_MAX_SLOTS; i++) {
			if (jpeg_slots[i].state == AJ_SLOT_PENDING ||
			    jpeg_slots[i].state == AJ_SLOT_IN_FLIGHT) {
				jpeg_slots[i].io_return = APPLEJPEG_IORET_NOT_READY;
				jpeg_slots[i].state = AJ_SLOT_DONE;
				wakeup(&jpeg_slots[i].wait_chan);
			}
		}
		wakeup(&jpeg_slot_wait);
		wakeup(&jpeg_worker_wait);
	}
	lck_mtx_unlock(&jpeg_lock);
	return 0;
}

static int
jpeg_dev_ioctl(dev_t dev __unused, u_long cmd, caddr_t data, int fflag, struct proc *p __unused)
{
	switch (cmd) {
	case ANNIBALE_JPEG_IOC_WAIT_JOB: {
		if ((fflag & FWRITE) == 0) {
			return EPERM;
		}
		struct annibale_jpeg_job *job = (struct annibale_jpeg_job *)(void *)data;
		lck_mtx_lock(&jpeg_lock);
		int idx = jpeg_find_pending_slot_locked();
		while (idx < 0) {
			if ((fflag & FNONBLOCK) != 0) {
				lck_mtx_unlock(&jpeg_lock);
				return EAGAIN;
			}
			int err = msleep(&jpeg_worker_wait, &jpeg_lock, PZERO | PCATCH, "annibale_jpeg_w", 0);
			if (err != 0) {
				lck_mtx_unlock(&jpeg_lock);
				return err;
			}
			idx = jpeg_find_pending_slot_locked();
		}
		struct annibale_jpeg_slot *slot = &jpeg_slots[idx];
		slot->state = AJ_SLOT_IN_FLIGHT;
		memset(job, 0, sizeof(*job));
		job->job_id = slot->job_id;
		job->selector = slot->selector;
		job->io_return = APPLEJPEG_IORET_NOT_READY;
		job->struct_size = slot->struct_size;
		memcpy(&job->payload, &slot->payload, slot->struct_size);
		lck_mtx_unlock(&jpeg_lock);
		return 0;
	}

	case ANNIBALE_JPEG_IOC_COMPLETE_JOB: {
		if ((fflag & FWRITE) == 0) {
			return EPERM;
		}
		const struct annibale_jpeg_job *job = (const struct annibale_jpeg_job *)(const void *)data;
		if (job->job_id == 0u) {
			return EINVAL;
		}
		lck_mtx_lock(&jpeg_lock);
		for (uint32_t i = 0u; i < ANNIBALE_JPEG_MAX_SLOTS; i++) {
			struct annibale_jpeg_slot *slot = &jpeg_slots[i];
			if (slot->state == AJ_SLOT_IN_FLIGHT && slot->job_id == job->job_id) {
				slot->io_return = job->io_return;
				if (job->io_return == APPLEJPEG_IORET_SUCCESS) {
					memcpy(&slot->payload, &job->payload, slot->struct_size);
				}
				jpeg_record_completion_locked(slot->selector, job->io_return);
				slot->state = AJ_SLOT_DONE;
				wakeup(&slot->wait_chan);
				lck_mtx_unlock(&jpeg_lock);
				return 0;
			}
		}
		/* Stale job_id (caller timed out or interrupted): harmlessly ignore. */
		lck_mtx_unlock(&jpeg_lock);
		return 0;
	}

	case ANNIBALE_JPEG_IOC_GET_STATS: {
		struct annibale_jpeg_stats *out = (struct annibale_jpeg_stats *)(void *)data;
		lck_mtx_lock(&jpeg_lock);
		*out = jpeg_stats;
		lck_mtx_unlock(&jpeg_lock);
		return 0;
	}

	default:
		return ENOTTY;
	}
}

#ifndef ANNIBALE_JPEG_HOST_TEST
static struct cdevsw jpeg_cdevsw = {
	.d_open = jpeg_dev_open,
	.d_close = jpeg_dev_close,
	.d_read = eno_rdwrt,
	.d_write = eno_rdwrt,
	.d_ioctl = jpeg_dev_ioctl,
	.d_stop = eno_stop,
	.d_reset = eno_reset,
	.d_select = eno_select,
	.d_mmap = eno_mmap,
	.d_strategy = eno_strat,
	.d_type = 0
};
#endif

void
annibale_jpeg_init(void)
{
	static bool initialized = false;
	if (initialized) {
		return;
	}
	initialized = true;
	if (!annibale_jpeg_is_enabled()) {
		return;
	}
#ifndef ANNIBALE_JPEG_HOST_TEST
	int major = cdevsw_add(-1, &jpeg_cdevsw);
	if (major >= 0 &&
	    devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0600, "annibale-jpeg") != NULL) {
		printf("annibale-jpeg: registered %s (apple_jpeg=1, mode 0600)\n", ANNIBALE_JPEG_DEVICE);
	} else {
		printf("annibale-jpeg: warning: failed to create %s\n", ANNIBALE_JPEG_DEVICE);
	}
#endif
}

#endif /* _ANNIBALE_JPEG_DEV_INC_ */
