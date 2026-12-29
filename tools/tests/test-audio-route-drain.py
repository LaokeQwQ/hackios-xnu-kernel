#!/usr/bin/env python3
"""Host only: exercise local PCM across receiver/speaker changes, including DMA ownership."""
from pathlib import Path
import os
import shlex
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
BSD = ROOT / "xnu/files/bsd"
DEV = BSD / "dev/annibale"


def fn(text, name):
    i = text.index("\n" + name + "(")
    return text[text.rindex("\n", 0, i) + 1:text.index("\n}\n", i) + 3]


def production():
    audio = (DEV / "annibale_audio.c").read_text()
    reach = (DEV / "annibale_audio_reach.c").read_text()
    flow = (DEV / "annibale_audio_reach_flow.inc").read_text()
    abi = (BSD / "sys/annibale_audio.h").read_text()
    defines = ("CHANNELS", "SLOTS", "PERIOD_FRAMES", "PERIOD_BYTES", "RING_FRAMES", "RING_MASK")
    consts = [s for s in reach.splitlines() if s.startswith(tuple("#define " + n + " " for n in defines))]
    assert len(consts) == len(defines)
    consts += [s for s in abi.splitlines() if s.startswith("#define ANNIBALE_AUDIO_ROUTE_")]
    state = audio[audio.index("enum audio_pcm_path {"):audio.index("static const char *\npcm_sink_name")]
    funcs = [fn(reach, n) for n in ("reach_audio_sink", "fill_period_slot", "reach_gpr_event",
                                   "queue_audio_period_async", "send_audio_period")]
    funcs += [fn(flow, "annibale_audio_reach_end_route"), fn(audio, "pcm_set_route")]
    return "\n".join(consts + [state, MOCK, *funcs, CHECKS])


MOCK = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define __builtin_arm_dsb(t) ((void)(t))
#ifndef __unused
#define __unused __attribute__((unused))
#endif
#ifndef __DEVOLATILE
#define __DEVOLATILE(t, v) ((t)(uintptr_t)(v))
#endif
static void say(const char *s, ...) { (void)s; }
enum { IID_PLAY_SHMEM=1, OUR_PORT, OP_WRITE, OP_WRITE_DONE };
typedef void *event_t;
typedef uint32_t (*annibale_audio_sink_t)(const int16_t *, uint32_t);
static annibale_audio_sink_t audio_sink;
static int audio_lock, spin;
static int *audio_spin_lock = &spin;
static int16_t ring_data[2*RING_FRAMES], *ring_storage=ring_data;
static uint32_t ring_head, ring_tail, in_flight_mask, reach_program_mask;
static uint32_t reach_audio_spin, reach_sent_count, reach_done_count;
static bool reach_write_failed, reach_bad_completion, fail_send;
static uint32_t map_handle=99, route_calls, hardware=ANNIBALE_AUDIO_ROUTE_SPEAKER;
static uint64_t dsp_address=0x100001000ull;
static int16_t dma[SLOTS][2*PERIOD_FRAMES];
static volatile uint8_t *reach_buffer=(volatile uint8_t *)dma;
static void lck_mtx_lock(int *p) { assert(!*p && !spin); *p=1; }
static void lck_mtx_unlock(int *p) { assert(*p && !spin); *p=0; }
static void lck_spin_lock(int *p) { assert(!*p); *p=1; }
static void lck_spin_unlock(int *p) { assert(*p); *p=0; }
static void thread_wakeup(event_t e) { assert(e && !spin); }
static void usb_pcm_volume(unsigned gain, bool mute) { assert(audio_lock && !gain && mute); }
static bool annibale_audio_amp_set_route(uint32_t r) {
    assert(!audio_lock && !spin && pcm_path==PCM_PATH_SWITCHING);
    hardware=r; ++route_calls; return true;
}
static bool annibale_mic_gpr_event(uint32_t a, uint32_t b, uint32_t c, const void *d, uint32_t e) {
    (void)a; (void)b; (void)c; (void)d; (void)e; return false;
}
static void annibale_reach_apply_stereo_spin(int16_t *p, unsigned n, unsigned s) {
    assert(p && n==PERIOD_FRAMES && !s && !spin);
}
static void annibale_guard_process(int16_t *p, unsigned n) { assert(p && n==PERIOD_FRAMES && !spin); }
static bool annibale_audio_recording_fed(void) { return false; }
static void annibale_audio_record_fed(const int16_t *p, unsigned n) { (void)p; (void)n; assert(false); }
struct gpr_pkt { uint32_t buf[16]; uint32_t len; };
static void gpr_begin(struct gpr_pkt *p, int a, int b, int op) {
    assert(a==OUR_PORT && b==IID_PLAY_SHMEM && op==OP_WRITE); p->len=0;
}
static void gpr_put32(struct gpr_pkt *p, uint32_t v) { assert(p->len<16); p->buf[p->len++]=v; }
static void gpr_finish(struct gpr_pkt *p) { assert(p->len>=4); }
static bool annibale_adsp_gpr_send(const uint32_t *p, uint32_t len, int a, void *b, void *c, int d) {
    assert(!spin && p && len && !a && !b && !c && !d);
    return !fail_send;
}
static bool annibale_audio_reach_send_cmd(const uint32_t *p, uint32_t n, const char *label,
                                          uint32_t *opcode, uint32_t *words, uint32_t count) {
    assert(!spin && n && label && count==8);
    *opcode=OP_WRITE_DONE; memcpy(words,p,3*sizeof(*words)); return !fail_send;
}
"""

CHECKS = r"""
static void done(unsigned slot, bool bad) {
    uint64_t addr=dsp_address+slot*PERIOD_BYTES;
    uint32_t words[8]={(uint32_t)addr, (uint32_t)(addr>>32), map_handle+(unsigned)bad};
    assert(reach_gpr_event(IID_PLAY_SHMEM, OUR_PORT, OP_WRITE_DONE, 0, words, sizeof(words)));
}
static void fresh(void) {
    const int16_t pcm[2]={1234,-4321};
    assert(audio_sink(pcm,1)==1);
}
static void blocked(unsigned want) {
    unsigned calls=route_calls, pending=in_flight_mask, old=hardware;
    assert(pcm_set_route(want)==EBUSY);
    assert(route_calls==calls && hardware==old && pcm_path==PCM_PATH_BLOCKED);
    assert(in_flight_mask==pending && !audio_lock && !spin);
}
int main(int argc, char **argv) {
    assert(argc==2);
    audio_sink=reach_audio_sink;
    const uint32_t rx=ANNIBALE_AUDIO_ROUTE_RECEIVER, sp=ANNIBALE_AUDIO_ROUTE_SPEAKER;
    ring_head=ring_tail=UINT32_MAX;
    assert(!pcm_set_route(rx) && hardware==rx);
    fresh();
    if (!strcmp(argv[1],"queued")) {
        assert(!pcm_set_route(rx) && ring_head!=ring_tail);
        assert(pcm_set_route(UINT32_MAX)==EINVAL && ring_head!=ring_tail);
        assert(!pcm_set_route(sp) && hardware==sp);
        assert(!fill_period_slot(0,false) && !dma[0][0] && !dma[0][1]);
    } else if (!strcmp(argv[1],"filling")) {
        assert(fill_period_slot(0,false) && dma[0][0]==1234);
        blocked(sp);
        done(0,false); /* no transfer posted yet */
        blocked(sp);
        assert(queue_audio_period_async(0)); blocked(sp); done(0,false);
        assert(!pcm_set_route(sp) && hardware==sp);
    } else if (!strcmp(argv[1],"outstanding")) {
        for (unsigned i=0;i<4;i++) {
            if (i) fresh();
            assert(fill_period_slot(i,false) && queue_audio_period_async(i));
        }
        fresh(); blocked(sp); assert(ring_head==ring_tail);
        done(2,false); done(0,false); done(3,false); blocked(sp);
        assert(!fill_period_slot(4,false) && queue_audio_period_async(4));
        done(1,false);
        assert(!pcm_set_route(sp) && in_flight_mask==(1u<<4)); /* silent tail */
        fresh(); assert(fill_period_slot(5,false) && queue_audio_period_async(5));
        done(4,false); blocked(rx); done(5,false);
        assert(!pcm_set_route(rx) && hardware==rx);
    } else if (!strcmp(argv[1],"rejected")) {
        assert(fill_period_slot(3,false)); fail_send=true;
        assert(!queue_audio_period_async(3) && !in_flight_mask);
        assert(!pcm_set_route(sp) && hardware==sp);
    } else if (!strcmp(argv[1],"ambiguous")) {
        assert(fill_period_slot(7,false) && queue_audio_period_async(7));
        done(7,true); assert(reach_write_failed && reach_bad_completion); blocked(sp);
    } else if (!strcmp(argv[1],"sync")) {
        assert(fill_period_slot(6,false)); blocked(sp);
        assert(send_audio_period(6) && !pcm_set_route(sp));
        fresh(); assert(fill_period_slot(5,false)); fail_send=true;
        assert(!send_audio_period(5)); blocked(rx);
    } else assert(false);
    assert(!audio_lock && !spin);
    printf("PASS local route: %s\n",argv[1]);
}
"""


if __name__ == "__main__":
    with tempfile.TemporaryDirectory(prefix="local-pcm-") as td:
        src, exe = Path(td)/"probe.c", Path(td)/"probe"
        src.write_text(production())
        cc = shlex.split(os.environ.get("CC", "clang"))
        subprocess.run([*cc, "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-O2",
                        str(src), "-o", str(exe)], check=True)
        modes = ("queued", "filling", "outstanding", "rejected", "ambiguous", "sync")
        results = [subprocess.run([str(exe), mode], cwd=td, timeout=10).returncode for mode in modes]
        if any(results):
            raise SystemExit(f"local PCM handoff failed: {dict(zip(modes, results))}")

