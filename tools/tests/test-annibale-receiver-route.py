#!/usr/bin/env python3
"""Exercise the HAL route ABI, audio ioctl and smart-amp state transitions without I/O."""

import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
BSD = ROOT / "xnu/files/bsd"
DEV = BSD / "dev/annibale"


def route_abi(path):
    text = path.read_text(encoding="utf-8")
    start = text.index("#define ANNIBALE_AUDIO_ROUTE_SPEAKER")
    end = text.index("\n", text.index("#define ANNIBALE_AUDIO_SET_ROUTE", start))
    return text[start:end]


def production():
    header = route_abi(BSD / "sys/annibale_audio.h")
    peer = ROOT.parent / "hackios-xnu-userland/userland/src/services/annibale_audio.h"
    if peer.is_file() and route_abi(peer) != header:
        raise SystemExit("receiver route ABI mismatch between kernel and HAL")
    amp = (DEV / "annibale_audio_amp.c").read_text(encoding="utf-8")
    start = amp.index("bool\nannibale_audio_amp_set_route(")
    end = amp.index("\n}\n", start) + 3
    audio = (DEV / "annibale_audio.c").read_text(encoding="utf-8")
    branch = audio.index("if (command == ANNIBALE_AUDIO_SET_ROUTE)")
    after = audio.index("if (command != ANNIBALE_AUDIO_SET_VOLUME)", branch)
    routes = audio
    state = routes[routes.index("enum audio_pcm_path {"):routes.index("static const char *\npcm_sink_name")]
    select = routes.index("static int\npcm_set_route(")
    return (PREAMBLE + header + "\n" + MOCK + amp[start:end] + state +
            routes[select:routes.index("\n}\n", select) + 3] +
            "\nstatic int issue(unsigned command, void *data) {\n" +
            audio[branch:after] + "return ENOTTY;\n}\n" + CASES)


PREAMBLE = r"""
#include <stdint.h>
#include <assert.h>
#include <stdbool.h>
#include <errno.h>
#include <stdio.h>
/* Only the route number is needed for the switch; compare real _IOW text above. */
#ifdef _IOW
#undef _IOW
#endif
#define _IOW(group, number, type) (number)
#define say(...) ((void)0)
"""

MOCK = r"""
_Static_assert(sizeof(struct annibale_audio_route) == 4, "unexpected ABI");
enum { AMP_POWER_OFF, AMP_POWER_ON, AMP_POWER_UNKNOWN };
static unsigned power_state = AMP_POWER_OFF;
static uint32_t amp_route = ANNIBALE_AUDIO_ROUTE_SPEAKER;
static bool amp_route_repower;
static int held, initialized;
static int amp, audio_lock;
static void *audio_sink;
static bool annibale_audio_reach_end_route(void *sink) { assert(held && sink == audio_sink); return true; }
static int *amp_state_lock = &amp;
static void usb_pcm_volume(unsigned gain, bool mute) { assert(held && !gain && mute); }
static void gpio_init_once(void) { initialized = 1; }
static void lck_mtx_lock(int *lock) {
    assert((lock == &audio_lock || (lock == &amp && initialized)) && !held && !*lock);
    held = *lock = 1;
}
static void lck_mtx_unlock(int *lock) { assert(*lock && held); held = *lock = 0; }
static int calls, fail;
static bool annibale_audio_amp_power_locked(bool on) {
    assert(held && calls < 2 && on == (calls == 1));
    if (++calls == fail) {
        power_state = AMP_POWER_UNKNOWN;
        return false;
    }
    power_state = on ? AMP_POWER_ON : AMP_POWER_OFF;
    return true;
}
"""

CASES = r"""
static void submit(uint32_t wanted, int fail_call, int expected_calls, int result) {
    struct annibale_audio_route cmd = { .route = wanted };
    fail = fail_call;
    calls = 0;
    assert(issue(ANNIBALE_AUDIO_SET_ROUTE, &cmd) == result);
    assert(!held && calls == expected_calls);
    if (result != EINVAL) {
        assert(amp_route == wanted);
        assert(amp_route_repower == (result == EIO));
        if (result == 0 && expected_calls) assert(power_state == AMP_POWER_ON);
    }
}
int main(void) {
    const uint32_t receiver = ANNIBALE_AUDIO_ROUTE_RECEIVER;
    const uint32_t speaker = ANNIBALE_AUDIO_ROUTE_SPEAKER;
    assert(!annibale_audio_amp_set_route(UINT32_MAX));
    submit(2, 0, 0, EINVAL);
    assert(!initialized && amp_route == speaker);
    submit(receiver, 0, 0, 0); /* while idle, no unsolicited power-up */
    assert(power_state == AMP_POWER_OFF);
    power_state = AMP_POWER_ON;
    submit(speaker, 0, 2, 0);
    submit(speaker, 0, 0, 0);
    for (int part = 1; part <= 2; ++part) {
        submit(receiver, part, part, EIO);
        submit(UINT32_MAX, 0, 0, EINVAL);
        assert(amp_route_repower && amp_route == receiver);
        submit(receiver, 0, 2, 0); /* same-route retry after either failure */
        submit(receiver, 0, 0, 0);
        submit(speaker, part, part, EIO);
        submit(receiver, 0, 2, 0); /* change of mind during recovery */
        submit(speaker, 0, 2, 0);
    }
    puts("receiver route: ABI, idle, live, no-op, off/on errors and retries passed");
    return 0;
}
"""


def main():
    with tempfile.TemporaryDirectory(prefix="receiver-route-") as td:
        src = Path(td) / "route.c"
        exe = Path(td) / ("route.exe" if os.name == "nt" else "route")
        src.write_text(production(), encoding="utf-8")
        subprocess.run([os.environ.get("CC", "cc"), "-std=c11", "-Wall", "-Wextra",
                        "-Werror", str(src), "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    main()
