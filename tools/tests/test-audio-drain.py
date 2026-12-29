#!/usr/bin/env python3
"""Run the production feeder with simulated ring, DSP and amplifier results."""
from pathlib import Path
import os
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
SOURCE = Path(os.environ.get('AUDIO_REACH_SOURCE', ROOT / 'xnu/files/bsd/dev/annibale/annibale_audio_reach.c'))
text = SOURCE.read_text()
retry_define = next(line for line in text.splitlines() if line.startswith("#define AMP_RETRY_"))
FLOW = SOURCE.with_name('annibale_audio_reach_flow.inc')
W63 = SOURCE.with_name('annibale_audio_reach_w63.inc').read_text()
w63_state = "static uint32_t reach_lowlat_mode;\n"
w63_state += W63[W63.index("static volatile uint32_t reach_lowlat_active_atomic;"):W63.index("static uint64_t reach_gpu_prev_us")]
w63_eval = W63[W63.index("static uint64_t reach_lowlat_next_eval;"):W63.index("static uint32_t\nreach_sample_gpu_busy_pct(")]
w63_eval += W63[W63.index("static uint32_t\nreach_w63_feeder_eval("):W63.index("SYSCTL_DECL(")]
functions = []
for name in ('reach_gpr_event', 'reach_feeder_thread', 'annibale_audio_reach_failed', 'reach_audio_sink', 'annibale_audio_reach_is_active', 'annibale_audio_reach_wake'):
    match = re.search(r'(?:static )?(?:void|bool|uint32_t)\s+' + name + r'\([^;]*?\)\s*\{', text)
    assert match, name
    end, depth = match.end(), 1
    while depth:
        depth += (text[end] == '{') - (text[end] == '}')
        end += 1
    functions.append(text[match.start():end])
function = '\n'.join(functions)
audio = SOURCE.with_name('annibale_audio.c').read_text()
write_path = audio[audio.index('static int\naudio_write('):audio.index('/* the speakers\' volume, as iOS sets it')]
paths = audio[audio.index('enum audio_pcm_path {'):audio.index('static const char *\npcm_sink_name(')]
REST_H = '#include "%s"\n' % (ROOT / 'xnu/files/bsd/sys/annibale_rest.h')
SPEAKER_BUSY = REST_H + r'''
static bool speaker_busy;
void annibale_busy(enum annibale_busy who, bool busy) { assert(who == ANNIBALE_BUSY_SPEAKER); speaker_busy = busy; }
'''
HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <setjmp.h>
#include <errno.h>
#include <sys/types.h>
#ifndef __unused
#define __unused __attribute__((unused))
#endif
#define PERIOD_FRAMES 960
#define QUIET_PERIODS 250
#define IDLE_ROUNDS 40u
AMP_RETRY_DEFINE
#define SLOTS 8
#define IN_FLIGHT 4
#define RING_FRAMES 32768u
#define RING_MASK (RING_FRAMES-1u)
#define NSEC_PER_MSEC 1000000
#define ANNIBALE_GUARD_SILENT 999
#define THREAD_UNINT 0
#define THREAD_AWAKENED 0
#define THREAD_CONTINUE_NULL 0
#define audio_spin_lock ((void *)1)
#define CHANNELS 2u
#define PERIOD_BYTES (PERIOD_FRAMES * CHANNELS * 2u)
#ifndef __DEVOLATILE
#define __DEVOLATILE(t, v) ((t)(uintptr_t)(v))
#endif
static uint8_t mock_dma[0x10000];
static volatile uint8_t *reach_buffer = mock_dma;
typedef int wait_result_t;
typedef void *event_t;
typedef uint32_t (*annibale_audio_sink_t)(const int16_t *, uint32_t);
static uint32_t reach_program_mask;
static uint32_t ring_head=960, ring_tail, in_flight_mask, reach_sent_count=100, reach_done_count=100;
static uint32_t reach_sync_mode;
static bool reach_write_failed, reach_stream_active, locked;
static volatile bool reach_init_pending = true;
static volatile uint32_t reach_vol_wake_gen;
static unsigned reports, iterations, feeds, amp_on, amp_off, wakeups, vol_applied;
static uint32_t mock_vol_below, mock_vol_gen, last_guard_atten, last_amp_below;
static bool mock_vol_muted, last_amp_muted, mute_wakeup_mode;
static bool loud, fail, second, late, invalid;
static bool handoff, returning_muted;
static unsigned amp_gap_ms, failed_power_ons;
static uint64_t amp_failure_time;
void annibale_audio_reach_wake(void);
static uint32_t reach_audio_sink(const int16_t *frames, uint32_t count);
static bool fail_start, fail_stop, fail_submission, graphs=true, refuse;
static unsigned graph_starts, graph_stops, refusals, sleeps;
static int16_t ring_data[2*RING_FRAMES];
static int16_t *ring_storage=ring_data;
static jmp_buf finished;
static void lck_spin_lock(void *p) { (void)p;assert(!locked);locked=true; }
static void lck_spin_unlock(void *p) { (void)p;assert(locked);locked=false; }
static void say(const char *format,...) {
    if(strncmp(format,"PCM drained:",12)) return;
    assert(!locked);
    va_list ap;va_start(ap,format);
    unsigned sent=va_arg(ap,unsigned),done=va_arg(ap,unsigned),backlog=va_arg(ap,unsigned);
    unsigned inflight=va_arg(ap,unsigned),error=va_arg(ap,unsigned);va_end(ap);
    assert(sent==reach_sent_count && done==reach_done_count && sent==done && sent>100);
    assert(!backlog && !inflight && !error && !reach_stream_active);
    reports++;
}
static bool annibale_adsp_gpr_ready(void) { return true; }
static bool build_audioreach_graphs(void) { assert(speaker_busy); return true; }
static bool run_graphs(bool on) {
    assert(!locked);
    if(on) {assert(!graphs && ring_head!=ring_tail);if(refuse && refusals<3) {refusals++;return false;}graph_starts++;}
    else if(graphs) {assert(reach_write_failed || (ring_head==ring_tail && !in_flight_mask && amp_on==amp_off+failed_power_ons));graph_stops++;}
    if(on && handoff) {
        /* A2DP disconnect: the HAL restores the built-in gain while START is pending. */
        assert(second && mock_vol_gen==1 && vol_applied==1);
        mock_vol_gen=2;mock_vol_muted=returning_muted;mock_vol_below=96;
        annibale_audio_reach_wake();
    }
    graphs=on;return true;
}
static void delay_for_interval(int a,int b) { (void)a;(void)b; }
static void *current_thread(void) { return NULL; }
static void thread_terminate(void *p) {
    (void)p;assert((fail || fail_submission || invalid) && reports==0u);
    assert(reach_write_failed && !reach_stream_active && !graphs);longjmp(finished,1);
}
static bool annibale_audio_volume(uint32_t *a,bool *b,uint32_t *c) {
    *a=mock_vol_below;*b=mock_vol_muted;*c=mock_vol_gen;return mock_vol_gen!=0;
}
static void annibale_guard_attenuation(uint32_t a) { last_guard_atten=a; }
static uint32_t reach_loudness_mode;
#define ANNIBALE_REACH_W63_HOST_TEST 1
#include "annibale_audio_reach_w63.inc"
static bool reach_bad_completion, recovery, ack_error, ll_short, ll_spin, ll_parked;
static uint64_t fake_time;
static unsigned clears;
static void clock_get_uptime(uint64_t *out) { *out=fake_time; }
static void clock_interval_to_deadline(uint32_t ms,int scale,uint64_t *out) { (void)scale;*out=fake_time+ms; }
static uint32_t reach_sample_gpu_busy_pct(void) { return 0; }
W63_FEEDER
static void reach_w63_sync_controls(uint32_t vol_below, bool vol_muted, uint32_t loudness_mode) {
    (void)loudness_mode;
    annibale_guard_attenuation(vol_muted ? ANNIBALE_GUARD_SILENT : vol_below + 3 * 8);
}
static void annibale_audio_amp_set_volume(uint32_t a,bool b) { vol_applied++;last_amp_below=a;last_amp_muted=b; }
static bool annibale_audio_amp_power(bool on) {
    if(on) {
        amp_on++;
        if(amp_gap_ms && amp_on==1) {
            amp_failure_time=fake_time;
            failed_power_ons++;
            return false;
        }
        return !fail_start;
    }
    amp_off++;return !fail_stop;
}
static bool fill_period_slot(uint32_t slot,bool muted) {
    (void)slot;
    if(handoff && second) {
        /* The first returning period must not use the previous mute flag or gain. */
        assert(vol_applied==2 && muted==returning_muted && last_amp_muted==muted);
        assert(last_amp_below==96 && last_guard_atten==(muted ? ANNIBALE_GUARD_SILENT : 120));
    }
    assert(graphs);ring_tail=ring_head;feeds++;return amp_gap_ms || (loud && feeds==1);
}
static bool queue_audio_period_async(uint32_t slot) {
    if(fail_submission) return false;
    assert(!(in_flight_mask&(1u<<slot)));in_flight_mask|=1u<<slot;reach_sent_count++;return true;
}
static bool send_audio_period(uint32_t slot) { (void)slot;reach_sent_count++;reach_done_count++;return true; }

static void assert_wait_deadline(event_t e,int mode,uint64_t deadline) {
    (void)e;(void)mode;assert((deadline==0)==!graphs);if(!deadline) sleeps++;
    if (!deadline && ll_parked && !second) {
        assert(!ring_head && !ring_tail);
        ring_head = 100;
        second = true; /* emulate PCM arriving during assert_wait */
    }
}
static void clear_wait(void *thread,int reason) { (void)thread;(void)reason;assert(++clears < 8); }
static void thread_wakeup(event_t e) { (void)e; wakeups++; }
#define IID_PLAY_SHMEM 0x6001u
#define OUR_PORT 0x2001u
#define OP_WRITE_DONE 0x05001004u
static const uint32_t map_handle = 21;
static const uint64_t dsp_address = 0x120000;
static bool reach_gpr_event(uint32_t, uint32_t, uint32_t, uint32_t, const void *, uint32_t);
static bool annibale_mic_gpr_event(uint32_t src, uint32_t dst, uint32_t op, const void *data, uint32_t bytes) {
    (void)src; (void)dst; (void)op; (void)data; (void)bytes;
    return false;
}
static void thread_block(int mode) {
    (void)mode;assert(++iterations<1000);
    fake_time+=5;
    if(ll_parked) {
        if (second) {
            assert(graphs && graph_starts==1 && clears==1);
            if(feeds) longjmp(finished,1);
        }
        return;
    }
    if(ll_short || ll_spin) {
        assert(reach_lowlat_state.backoff_active && reach_lowlat_state.backoff_hold_rem==(iterations > 4 ? 749u : 750u));
        if(ll_spin && iterations==1) ring_head+=480;
        if(feeds) {
            assert(feeds==1 && iterations==(ll_spin ? 2u : 5u) && !clears);
            longjmp(finished,1);
        }
        assert(iterations<6);
        return;
    }
    if(fail) { reach_write_failed=true; return; }
    if(ack_error && !second && graphs) {
        assert(in_flight_mask==1);
        uint32_t event[8]={(uint32_t)dsp_address, 0, map_handle+(invalid ? 1u : 0u), 1};
        assert(reach_gpr_event(IID_PLAY_SHMEM,OUR_PORT,OP_WRITE_DONE,0,event,sizeof(event)));
        assert(reach_write_failed && reach_bad_completion==invalid && in_flight_mask==(invalid ? 1u : 0u));
        return;
    }
    if(fail_submission || recovery || ack_error) {
        if(!graphs) {
            assert(!second && !in_flight_mask && ring_tail==ring_head && !reach_write_failed);
            second=true;
            if(recovery) fail_submission=false;
            const int16_t fresh[2]={210,-310};
            assert(reach_audio_sink(fresh,1)==1);
            mock_vol_gen=1;mock_vol_muted=true;
            annibale_audio_reach_wake();
            return;
        }
        assert(second && feeds==2 && graph_starts==1 && amp_off==1 && !reach_write_failed);
        assert(last_amp_muted && last_guard_atten==ANNIBALE_GUARD_SILENT);
        longjmp(finished,1);
    }
    reach_done_count+=(unsigned)__builtin_popcount(in_flight_mask);in_flight_mask=0;
    if(amp_gap_ms) {
        /* After one failed warm-up and a single short sound, wait until the
         * graph has parked. The next short cue must obey elapsed time,
         * not the number of submitted (or silent) PCM blocks. */
        if(!graphs && !second) {
            assert(feeds==1 && amp_on==1 && failed_power_ons==1);
            assert(fake_time<amp_failure_time+amp_gap_ms);
            fake_time=amp_failure_time+amp_gap_ms;
            int16_t fresh[2*PERIOD_FRAMES]={123,-123};
            assert(reach_audio_sink(fresh,PERIOD_FRAMES)==PERIOD_FRAMES);
            second=true;
        } else if(second && feeds>=2) {
            assert(graph_starts==1 && !reach_write_failed);
            assert(amp_on==(amp_gap_ms>=1000 ? 2u : 1u));
            longjmp(finished,1);
        }
        return;
    }
    if(mute_wakeup_mode) {
        if(!graphs && mock_vol_gen==0) {
            /* Park with graphs stopped and zero backlog, then inject a mute ioctl wakeup. */
            mock_vol_below=384;mock_vol_muted=true;mock_vol_gen=1;
            annibale_audio_reach_wake();
            return;
        }
        if(vol_applied>=1 && mock_vol_gen==1) longjmp(finished,1);
        return;
    }
    if(handoff && !graphs && !second) {
        const int16_t frames[2]={100,-100};
        assert(reports==1 && reach_audio_sink(frames,1)==1);
        second=true;
        return;
    }
    /* New PCM arrives while the graphs run, or only once they were stopped. */
    if(reports==1 && !second && (!late || !graphs)) {ring_head+=960;second=true;}
    if(fail_start && iterations >= 10) longjmp(finished, 1);
    if(reports==2 && iterations>300) longjmp(finished,1);
}
#include "annibale_audio_reach_flow.inc"
PRODUCTION_FUNCTION

/* Only a failed local DSP rejects the write before consuming it.
 * A media USB sink and a healthy ring retain the original semantics. */
#define CHUNK_FRAMES 1024
#define ANNIBALE_AUDIO_CHANNELS 2
#define ANNIBALE_AUDIO_FRAME 4
#define user_ssize_t int64_t
struct uio { int64_t bytes; };
#define uio_resid(u) ((u)->bytes)
static int audio_lock;
static struct { unsigned epoch; } usb_pcm;
static uint32_t (*audio_sink)(const int16_t *, uint32_t) = reach_audio_sink;
static void lck_mtx_lock(int *p) { assert(!*p); *p=1; }
static void lck_mtx_unlock(int *p) { assert(*p); *p=0; }
static int uiomove(void *out, int bytes, struct uio *u) {
    assert(!audio_lock && bytes<=u->bytes);
    memset(out,0,(size_t)bytes);
    u->bytes-=bytes;
    return 0;
}
static void audio_play(const int16_t *pcm, uint32_t frames) { assert(pcm && frames==1); }
WRITE_PATH

static void verify_write_status(void) {
    struct uio u = {4};
    reach_write_failed=true;
    pcm_path=PCM_PATH_MEDIA;
    assert(audio_write(0,&u,0)==EIO && u.bytes==4);
    usb_pcm.epoch=1;
    assert(audio_write(0,&u,0)==0 && !u.bytes);
    pcm_path=PCM_PATH_RECEIVER;
    u.bytes=4;
    assert(audio_write(0,&u,0)==EIO && u.bytes==4);
    reach_write_failed=false;
    assert(audio_write(0,&u,0)==0 && !u.bytes);
}

int main(int argc,char **argv) {
    assert(argc==2);
    if(!strcmp(argv[1],"write-status")) {
        verify_write_status();
        puts("PASS: DSP errors propagate before PCM consumption, USB independent");
        return 0;
    }
    reach_sync_mode=!strcmp(argv[1],"sync");fail=!strcmp(argv[1],"error");
    fail_start=!strcmp(argv[1],"startup-failure");fail_stop=!strcmp(argv[1],"shutdown-failure");
    recovery=!strcmp(argv[1],"recover-once");
    invalid=!strcmp(argv[1],"bad-completion");
    ack_error=invalid || !strcmp(argv[1],"recover-ack");
    fail_submission=recovery || !strcmp(argv[1],"submission-failure");
    if(!strcmp(argv[1],"amp-return")) amp_gap_ms=2000;
    if(!strcmp(argv[1],"amp-early")) amp_gap_ms=999;
    if(!strcmp(argv[1],"amp-deadline")) amp_gap_ms=1000;
    if(amp_gap_ms) {
        fake_time=(uint64_t)UINT32_MAX-500;
        ring_data[0]=100;
    }
    ll_parked=!strcmp(argv[1],"ll-parked");
    if(ll_parked) {
        reach_lowlat_mode=REACH_LOWLAT_MODE_FORCE;
        ring_head=0;
    }
    ll_spin=!strcmp(argv[1],"ll-spin");
    ll_short=!strcmp(argv[1],"ll-short");
    if(ll_spin || ll_short) {
        reach_lowlat_mode=REACH_LOWLAT_MODE_FORCE;
        uint32_t prefill=0;
        reach_w63_feeder_eval(true,true,0,0,&prefill);
        fake_time=20;
        reach_w63_feeder_eval(true,true,0,0,&prefill);
        assert(prefill==1440);
        if(ll_spin) in_flight_mask=2;
        else ring_head=256;
    }
    mute_wakeup_mode=!strcmp(argv[1],"mute-wakeup");
    loud=!strcmp(argv[1],"loud") || fail_start || fail_stop;
    refuse=!strcmp(argv[1],"graph-refused");late=!strcmp(argv[1],"late") || refuse;
    returning_muted=!strcmp(argv[1],"handoff-mute");
    handoff=returning_muted || !strcmp(argv[1],"handoff-unmute");
    if(handoff) {
        late=true;
        mock_vol_gen=1;mock_vol_muted=!returning_muted;mock_vol_below=192;
        annibale_audio_reach_wake();
    }
    if(!setjmp(finished)) reach_feeder_thread(NULL,0);
    assert(!reach_init_pending);
    if(amp_gap_ms) {
        assert(second && !reach_write_failed && !locked);
        puts("PASS: amplifier retry after parked graph follows monotonic time");
        return 0;
    }
    if(ll_parked || ll_short || ll_spin || recovery || (ack_error && !invalid)) {
        assert(!annibale_audio_reach_failed());
        puts("PASS: prefill/transport recovery");
        return 0;
    }
    if(mute_wakeup_mode) {
        assert(reports==1u && !graphs && sleeps>=1 && wakeups>=1);
        assert(vol_applied==1u && last_guard_atten==ANNIBALE_GUARD_SILENT);
        assert(last_amp_below==384u && last_amp_muted);
        puts("PASS: mute wakeup applied immediately while parked");
        return 0;
    }
    bool failed=fail || fail_submission || invalid;
    assert(reports==(failed ? 0u : 2u));
    if(failed) assert(!amp_on && amp_off==(fail_submission ? 2u : 1u) && annibale_audio_reach_failed());
    else if(fail_start) assert(amp_on>=1 && !amp_off && !reach_write_failed);
    else if(fail_stop) assert(amp_on==1 && amp_off==1 && !reach_write_failed);
    else assert(amp_on==(loud || (handoff && !returning_muted) ? 1u : 0u) && amp_off==amp_on);
    if(late) assert(graph_starts==1 && graph_stops==2 && !graphs && refusals==(refuse ? 3u : 0u) && sleeps);
    if(handoff) assert(feeds>=2 && vol_applied==2 && wakeups==3);
    if(failed) {
        uint32_t head=ring_head,pending=in_flight_mask;
        const int16_t frames[2]={100,-100};
        assert(reach_audio_sink(frames,1)==0 && ring_head==head);
        assert(in_flight_mask==pending && ring_storage==ring_data);
        assert(annibale_audio_reach_is_active()==(pending!=0));
    } else if(fail_start || fail_stop) {
        const int16_t frames[2]={100,-100};
        assert(reach_audio_sink(frames,1)==1);
    }
    puts("PASS: feeder drain and amplifier failure contract");
}
'''
with tempfile.TemporaryDirectory(prefix='audio-drain-') as temp:
    folder = Path(temp)
    src = folder / 'test.c'
    binary = folder / 'test'
    code = HARNESS.replace('#include <setjmp.h>\n', '#include <setjmp.h>\n' + SPEAKER_BUSY)
    code = code.replace('AMP_RETRY_DEFINE', retry_define)
    code = code.replace('W63_FEEDER', w63_state + w63_eval)
    code = code.replace('PRODUCTION_FUNCTION', function)
    src.write_text(code.replace('WRITE_PATH', paths + write_path))
    subprocess.run(['clang', '-I', str(FLOW.parent), '-std=gnu11', '-O1', '-Wall', '-Wextra', '-Werror',
                    '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
                    str(src), '-o', str(binary)], check=True)
    for case in ['async', 'sync', 'loud', 'error', 'submission-failure', 'startup-failure', 'shutdown-failure', 'late', 'graph-refused', 'mute-wakeup',
                 'handoff-unmute', 'handoff-mute', 'll-spin', 'll-short', 'll-parked', 'recover-once', 'recover-ack', 'bad-completion', 'write-status',
                 'amp-early', 'amp-return', 'amp-deadline']:
        result = subprocess.run([binary, case], capture_output=True, text=True, timeout=5)
        assert result.returncode == 0, (case, result.stdout, result.stderr)
        print(f'PASS {case}: {result.stdout.strip()}')
