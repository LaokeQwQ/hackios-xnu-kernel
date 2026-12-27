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
functions = []
for name in ('stop_feeder', 'reach_feeder_thread', 'reach_audio_sink', 'annibale_audio_reach_is_active', 'annibale_audio_reach_wake'):
    match = re.search(r'(?:static )?(?:void|bool|uint32_t)\s+' + name + r'\([^;]*?\)\s*\{', text)
    assert match, name
    end, depth = match.end(), 1
    while depth:
        depth += (text[end] == '{') - (text[end] == '}')
        end += 1
    functions.append(text[match.start():end])
function = '\n'.join(functions)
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
#ifndef __unused
#define __unused __attribute__((unused))
#endif
#define PERIOD_FRAMES 960
#define QUIET_PERIODS 250
#define IDLE_ROUNDS 40u
#define AMP_RETRY_PERIODS 50u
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
#ifndef __DECONST
#define __DECONST(t, v) ((t)(uintptr_t)(const void *)(v))
#endif
static uint8_t mock_dma[0x10000];
static volatile uint8_t *reach_buffer = mock_dma;
typedef int wait_result_t;
typedef void *event_t;
static uint32_t ring_head=960, ring_tail, in_flight_mask, reach_sent_count=100, reach_done_count=100;
static uint32_t reach_sync_mode;
static bool reach_write_failed, reach_stream_active, locked;
static volatile bool reach_init_pending = true;
static volatile uint32_t reach_vol_wake_gen;
static unsigned reports, iterations, feeds, amp_on, amp_off, wakeups, vol_applied;
static uint32_t mock_vol_below, mock_vol_gen, last_guard_atten, last_amp_below;
static bool mock_vol_muted, last_amp_muted, mute_wakeup_mode;
static bool loud, fail, second, late;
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
    else if(graphs) {assert(reach_write_failed || (ring_head==ring_tail && !in_flight_mask && amp_on==amp_off));graph_stops++;}
    graphs=on;return true;
}
static void delay_for_interval(int a,int b) { (void)a;(void)b; }
static void *current_thread(void) { return NULL; }
static void thread_terminate(void *p) {
    (void)p;assert((fail || fail_submission) && reports==0u);
    assert(reach_write_failed && !reach_stream_active && !graphs);longjmp(finished,1);
}
static bool annibale_audio_volume(uint32_t *a,bool *b,uint32_t *c) {
    *a=mock_vol_below;*b=mock_vol_muted;*c=mock_vol_gen;return mock_vol_gen!=0;
}
static void annibale_guard_attenuation(uint32_t a) { last_guard_atten=a; }
static void annibale_audio_amp_set_volume(uint32_t a,bool b) { vol_applied++;last_amp_below=a;last_amp_muted=b; }
static bool annibale_audio_amp_power(bool on) {
    if(on) {amp_on++;return !fail_start;}
    amp_off++;return !fail_stop;
}
static bool fill_period_slot(uint32_t slot,bool muted) {
    (void)slot;(void)muted;
    assert(graphs);ring_tail=ring_head;feeds++;return loud && feeds==1;
}
static bool queue_audio_period_async(uint32_t slot) {
    if(fail_submission) return false;
    assert(!(in_flight_mask&(1u<<slot)));in_flight_mask|=1u<<slot;reach_sent_count++;return true;
}
static bool send_audio_period(uint32_t slot) { (void)slot;reach_sent_count++;reach_done_count++;return true; }
static void clock_interval_to_deadline(uint32_t ms,int scale,uint64_t *out) { (void)ms;(void)scale;*out=1; }
static void assert_wait_deadline(event_t e,int mode,uint64_t deadline) {
    (void)e;(void)mode;assert((deadline==0)==!graphs);if(!deadline) sleeps++;
}
static void clear_wait(void *thread,int reason) { (void)thread;(void)reason; }
static void thread_wakeup(event_t e) { (void)e; wakeups++; }
void annibale_audio_reach_wake(void);
static void thread_block(int mode) {
    (void)mode;assert(++iterations<1000);
    if(fail) {reach_write_failed=true;return;}
    reach_done_count+=(unsigned)__builtin_popcount(in_flight_mask);in_flight_mask=0;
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
    /* New PCM arrives while the graphs run, or only once they were stopped. */
    if(reports==1 && !second && (!late || !graphs)) {ring_head+=960;second=true;}
    if(fail_start && iterations >= 10) longjmp(finished, 1);
    if(reports==2 && iterations>300) longjmp(finished,1);
}
PRODUCTION_FUNCTION
int main(int argc,char **argv) {
    assert(argc==2);
    reach_sync_mode=!strcmp(argv[1],"sync");fail=!strcmp(argv[1],"error");
    fail_start=!strcmp(argv[1],"startup-failure");fail_stop=!strcmp(argv[1],"shutdown-failure");
    fail_submission=!strcmp(argv[1],"submission-failure");
    mute_wakeup_mode=!strcmp(argv[1],"mute-wakeup");
    loud=!strcmp(argv[1],"loud") || fail_start || fail_stop;
    refuse=!strcmp(argv[1],"graph-refused");late=!strcmp(argv[1],"late") || refuse;
    if(!setjmp(finished)) reach_feeder_thread(NULL,0);
    assert(!reach_init_pending);
    if(mute_wakeup_mode) {
        assert(reports==1u && !graphs && sleeps>=1 && wakeups>=1);
        assert(vol_applied==1u && last_guard_atten==ANNIBALE_GUARD_SILENT);
        assert(last_amp_below==384u && last_amp_muted);
        puts("PASS: mute wakeup applied immediately while parked");
        return 0;
    }
    bool failed=fail || fail_submission;
    assert(reports==(failed ? 0u : 2u));
    if(fail || fail_submission) assert(!amp_on && amp_off==1);
    else if(fail_start) assert(amp_on>=1 && !amp_off && !reach_write_failed);
    else if(fail_stop) assert(amp_on==1 && amp_off==1 && !reach_write_failed);
    else assert(amp_on==(loud ? 1u : 0u) && amp_off==amp_on);
    if(late) assert(graph_starts==1 && graph_stops==2 && !graphs && refusals==(refuse ? 3u : 0u) && sleeps);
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
    src.write_text(HARNESS.replace('#include <setjmp.h>\n', '#include <setjmp.h>\n' + SPEAKER_BUSY).replace('PRODUCTION_FUNCTION', function))
    subprocess.run(['clang', '-std=gnu11', '-O1', '-Wall', '-Wextra', '-Werror',
                    '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
                    str(src), '-o', str(binary)], check=True)
    for case in ['async', 'sync', 'loud', 'error', 'submission-failure', 'startup-failure', 'shutdown-failure', 'late', 'graph-refused', 'mute-wakeup']:
        result = subprocess.run([binary, case], capture_output=True, text=True, timeout=5)
        assert result.returncode == 0, (case, result.stdout, result.stderr)
        print(f'PASS {case}: {result.stdout.strip()}')
