#!/usr/bin/env python3
"""Host ASan+UBSan and multi-threaded race tests for annibale_bt_session_handoff.h (GH #40-5a)."""

from pathlib import Path
import json
import subprocess
import sys
import tempfile

KERNEL_ROOT = Path(__file__).resolve().parents[2]
INC_DIR = KERNEL_ROOT / "xnu/files/bsd/dev/annibale"

HARNESS = r'''
#if defined(__linux__) && !defined(_DEFAULT_SOURCE)
#define _DEFAULT_SOURCE 1 /* usleep under -std=c11 */
#endif
#include <assert.h>
#include <errno.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "annibale_bt_session_handoff.h"

static void test_state_machine(void) {
	struct bt_handoff_state st;
	memset(&st, 0, sizeof(st));

	/* 1. Not serving -> ENXIO */
	assert(bt_handoff_pre_connect_decide(&st, false) == BT_HANDOFF_ENXIO);

	/* 2. First kctl claim + channel connect */
	assert(bt_handoff_kctl_claim(&st, 1) == 0);
	assert(bt_handoff_kctl_claim(&st, 2) == EBUSY);
	assert(bt_handoff_pre_connect_decide(&st, true) == BT_HANDOFF_ADMIT);
	bt_handoff_mark_pending(&st);
	/* Same live kctl unit trying a second channel while pending -> immediate EBUSY */
	assert(bt_handoff_pre_connect_decide(&st, true) == BT_HANDOFF_EBUSY);
	bt_handoff_mark_connected(&st);
	/* Same live kctl unit trying a second channel while active -> immediate EBUSY */
	assert(bt_handoff_pre_connect_decide(&st, true) == BT_HANDOFF_EBUSY);

	/* 3. Stale unit disconnect must not clear current unit */
	assert(!bt_handoff_kctl_release(&st, 99));
	assert(st.kctl_up && st.kctl_unit == 1);

	/* 4. Exact 23G90 bluetoothd teardown sequence:
	 *    D+19382c close(kctl_fd) BEFORE D+193860 os_channel_destroy(). */
	assert(bt_handoff_kctl_release(&st, 1));
	assert(!st.kctl_up);
	/* Rapid toggle OFF->ON: new session claims kctl unit 2 before old channel closes! */
	assert(bt_handoff_kctl_claim(&st, 2) == 0);
	assert(bt_handoff_pre_connect_decide(&st, true) == BT_HANDOFF_WAIT);

	/* Old channel enters pre_disconnect (closing=true) -> still WAIT */
	bt_handoff_mark_closing(&st, false, true);
	assert(bt_handoff_pre_connect_decide(&st, true) == BT_HANDOFF_WAIT);

	/* Old channel finishes disconnected -> new session immediately admitted! */
	assert(bt_handoff_mark_disconnected(&st, false, true));
	assert(bt_handoff_pre_connect_decide(&st, true) == BT_HANDOFF_ADMIT);
	bt_handoff_mark_pending(&st);
	bt_handoff_mark_connected(&st);

	/* 5. Spurious disconnect from already-cleared channel reports changed=false */
	assert(!bt_handoff_mark_disconnected(&st, true, false));
	assert(st.has_active && !st.closing);

	/* 6. Epoch wraparound never produces 0 */
	st.kctl_up = false;
	st.kctl_epoch = UINT32_MAX;
	assert(bt_handoff_kctl_claim(&st, 3) == 0);
	assert(st.kctl_epoch == 1u);
}

struct race_ctx {
	pthread_mutex_t mu;
	pthread_cond_t  cv;
	struct bt_handoff_state st;
	bool serving;
	bool old_disconnected;
	int  new_result;
};

static void * old_session_teardown_thread(void * arg) {
	struct race_ctx * rc = (struct race_ctx *)arg;
	/* Simulate 80 ms RX thread drain between close(kctl_fd) and os_channel_destroy(). */
	usleep(80000);
	pthread_mutex_lock(&rc->mu);
	bt_handoff_mark_closing(&rc->st, false, true);
	pthread_mutex_unlock(&rc->mu);
	usleep(40000);
	pthread_mutex_lock(&rc->mu);
	bool changed = bt_handoff_mark_disconnected(&rc->st, false, true);
	assert(changed);
	rc->old_disconnected = true;
	pthread_cond_broadcast(&rc->cv);
	pthread_mutex_unlock(&rc->mu);
	return NULL;
}

static int simulated_pre_connect(struct race_ctx * rc, unsigned timeout_ms) {
	struct timespec deadline;
	clock_gettime(CLOCK_REALTIME, &deadline);
	deadline.tv_sec += (time_t)(timeout_ms / 1000u);
	deadline.tv_nsec += (long)((timeout_ms % 1000u) * 1000000u);
	if (deadline.tv_nsec >= 1000000000L) {
		deadline.tv_sec++;
		deadline.tv_nsec -= 1000000000L;
	}

	pthread_mutex_lock(&rc->mu);
	for (;;) {
		enum bt_handoff_action act = bt_handoff_pre_connect_decide(&rc->st, rc->serving);
		if (act == BT_HANDOFF_ADMIT) {
			bt_handoff_mark_pending(&rc->st);
			pthread_mutex_unlock(&rc->mu);
			return 0;
		}
		if (act == BT_HANDOFF_ENXIO) {
			pthread_mutex_unlock(&rc->mu);
			return ENXIO;
		}
		if (act == BT_HANDOFF_EBUSY) {
			pthread_mutex_unlock(&rc->mu);
			return EBUSY;
		}
		int w = pthread_cond_timedwait(&rc->cv, &rc->mu, &deadline);
		if (w == ETIMEDOUT) {
			pthread_mutex_unlock(&rc->mu);
			return EBUSY;
		}
	}
}

static void test_multithreaded_rapid_reopen_race(void) {
	struct race_ctx rc;
	memset(&rc, 0, sizeof(rc));
	pthread_mutex_init(&rc.mu, NULL);
	pthread_cond_init(&rc.cv, NULL);
	rc.serving = true;

	/* Old session active on unit 1, then closes kctl_fd (D+19382c). */
	assert(bt_handoff_kctl_claim(&rc.st, 1) == 0);
	bt_handoff_mark_pending(&rc.st);
	bt_handoff_mark_connected(&rc.st);
	assert(bt_handoff_kctl_release(&rc.st, 1));

	/* New bluetoothd immediately claims kctl unit 2 while old channel is still open! */
	assert(bt_handoff_kctl_claim(&rc.st, 2) == 0);

	pthread_t tid;
	assert(pthread_create(&tid, NULL, old_session_teardown_thread, &rc) == 0);
	int err = simulated_pre_connect(&rc, BT_SK_TEARDOWN_WAIT_MS);
	assert(err == 0);
	assert(rc.old_disconnected && rc.st.has_pending && rc.st.pending_epoch == rc.st.kctl_epoch);
	pthread_join(tid, NULL);

	/* Bounded timeout: hung old channel returns EBUSY after deadline instead of deadlocking. */
	bt_handoff_mark_connected(&rc.st);
	assert(bt_handoff_kctl_release(&rc.st, 2));
	assert(bt_handoff_kctl_claim(&rc.st, 3) == 0);
	assert(simulated_pre_connect(&rc, 60u) == EBUSY);

	/* Mid-wait bt_serving=0 abort returns ENXIO immediately. */
	rc.serving = false;
	assert(simulated_pre_connect(&rc, 60u) == ENXIO);

	pthread_cond_destroy(&rc.cv);
	pthread_mutex_destroy(&rc.mu);
}

int main(void) {
	test_state_machine();
	test_multithreaded_rapid_reopen_race();
	puts("PASS: test-bt-session-handoff (ASan+UBSan, state machine + rapid toggle OFF->ON race)");
	return 0;
}
'''


def test_host_asan() -> None:
    with tempfile.TemporaryDirectory(prefix="bt-handoff-") as td:
        for ext, cc, std in (("c", "clang", "-std=c11"), ("cpp", "clang++", "-std=c++17")):
            src = Path(td) / f"test.{ext}"
            exe = Path(td) / f"test_{ext}"
            src.write_text(HARNESS, encoding="utf-8")
            subprocess.run(
                [
                    cc, std, "-O1", "-g", "-pthread",
                    "-Wall", "-Wextra", "-Werror", "-Wshadow", "-pedantic",
                    "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                    "-I", str(INC_DIR), str(src), "-o", str(exe),
                ],
                check=True,
            )
            subprocess.run([str(exe)], check=True)


def test_xnu_syntax() -> None:
    cpo = KERNEL_ROOT / "xnu-src/xnu-12377.121.6/BUILD/obj/DEVELOPMENT_ARM64_BCM2837/bsd/DEVELOPMENT/annibale_bt_ios.o.json"
    if not cpo.is_file():
        print("SKIP: local XNU annibale_bt_ios.cpo.json not present")
        return
    entry = json.loads(cpo.read_text(encoding="utf-8").strip().rstrip(","))
    if isinstance(entry, list):
        entry = entry[0]
    args = list(entry["arguments"])
    cwd = entry["directory"]
    filtered = []
    skip_next = False
    for a in args:
        if skip_next:
            skip_next = False
            continue
        if a in ("-o", "-MF", "-MT", "-MQ", "-MJ"):
            skip_next = True
            continue
        if a in ("-c", "-MMD", "-MD") or a.endswith(".c"):
            continue
        filtered.append(a)
    with tempfile.TemporaryDirectory(prefix="xnu-bt-handoff-") as td:
        tu = Path(td) / "check_handoff.c"
        tu.write_text(
            '#include "annibale_bt_session_handoff.h"\n'
            'int bt_handoff_syntax_anchor(void);\n'
            'int bt_handoff_syntax_anchor(void) { return BT_SK_TEARDOWN_WAIT_MS; }\n',
            encoding="utf-8",
        )
        cmd = filtered + ["-fsyntax-only", "-I", str(INC_DIR), "-Wall", "-Wextra", "-Werror", "-Wno-missing-include-dirs", str(tu)]
        subprocess.run(cmd, cwd=cwd, check=True)
    print("PASS: real XNU 12377 arm64 clang -fsyntax-only (annibale_bt_session_handoff.h)")


def main() -> int:
    test_host_asan()
    test_xnu_syntax()
    return 0


if __name__ == "__main__":
    sys.exit(main())
