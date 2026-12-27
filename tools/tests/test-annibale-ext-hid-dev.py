#!/usr/bin/env python3
"""Host ASan+UBSan tests and real XNU 12377 arm64 syntax check for /dev/annibale-ext-hid."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
BSD_INC = ROOT / "xnu/files/bsd"
DEV_DIR = BSD_INC / "dev/annibale"

HARNESS = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioccom.h>
#include <sys/types.h>

#define KERNEL 1
#define ANNIBALE_EXT_HID_HOST_TEST 1
#ifndef __unused
#define __unused __attribute__((unused))
#endif
#define PZERO 22
#define PCATCH 0x100
#define IO_NDELAY 0x4
#define DEVFS_CHAR 0
#define UID_ROOT 0
#define GID_WHEEL 0

struct proc;

/* Minimal XNU lock/uio/devfs mocks with lock-depth and wakeup verification. */
typedef struct { int dummy; } lck_grp_t;
typedef struct { int held; } lck_mtx_t;
#define LCK_GRP_DECLARE(name, str) lck_grp_t name
#define LCK_MTX_DECLARE(name, grp) lck_mtx_t name

static int g_lock_depth = 0;
static int g_wakeups = 0;
static int g_is_root = 1;
static uint64_t g_clock = 1000u;
static int g_cdev_added = 0;
static int g_devfs_made = 0;

static void lck_mtx_lock(lck_mtx_t *m) { assert(!m->held); m->held = 1; g_lock_depth++; }
static void lck_mtx_unlock(lck_mtx_t *m) { assert(m->held); m->held = 0; g_lock_depth--; }
static uint64_t mach_absolute_time(void) { g_clock += 10u; return g_clock; }
static void wakeup(void *chan) { (void)chan; assert(g_lock_depth == 0); g_wakeups++; }
static int msleep(void *chan, lck_mtx_t *mtx, int pri, const char *wmesg, void *ts) {
	(void)chan; (void)mtx; (void)pri; (void)wmesg; (void)ts;
	return EINTR;
}
static void *kauth_cred_get(void) { return NULL; }
static int suser(void *cred, void *acflag) { (void)cred; (void)acflag; return g_is_root ? 0 : EPERM; }

struct uio {
	uint8_t *buf;
	size_t cap;
	size_t pos;
	int dir_read;
};
static user_ssize_t uio_resid(struct uio *u) { return (user_ssize_t)(u->cap - u->pos); }
static int uiomove(caddr_t cp, int n, struct uio *u) {
	assert(g_lock_depth == 0);
	if (n < 0 || u->pos + (size_t)n > u->cap) return EFAULT;
	if (u->dir_read) memcpy(u->buf + u->pos, cp, (size_t)n);
	else memcpy(cp, u->buf + u->pos, (size_t)n);
	u->pos += (size_t)n;
	return 0;
}

struct cdevsw {
	int (*d_open)(dev_t, int, int, struct proc *);
	int (*d_close)(dev_t, int, int, struct proc *);
	int (*d_read)(dev_t, struct uio *, int);
	int (*d_write)(dev_t, struct uio *, int);
	int (*d_ioctl)(dev_t, u_long, caddr_t, int, struct proc *);
	int (*d_stop)(void);
	int (*d_reset)(void);
	int (*d_select)(void);
	int (*d_mmap)(void);
	int (*d_strategy)(void);
	int d_type;
};
static int eno_stop(void) { return 0; }
static int eno_reset(void) { return 0; }
static int eno_select(void) { return 0; }
static int eno_mmap(void) { return 0; }
static int eno_strat(void) { return 0; }
static int cdevsw_add(int idx, const struct cdevsw *sw) { (void)idx; (void)sw; g_cdev_added++; return 42; }
#ifndef makedev
static dev_t makedev(int maj, int min) { return (maj << 8) | min; }
#endif
static void *devfs_make_node(dev_t dev, int type, int uid, int gid, int mode, const char *name) {
	(void)dev; (void)type; (void)uid; (void)gid;
	assert(mode == 0600);
	assert(strcmp(name, "annibale-ext-hid") == 0);
	g_devfs_made++;
	return (void *)1;
}

#include "annibale_ext_hid_dev.inc"

static int g_cb_calls = 0;
static struct annibale_ext_hid_output g_last_cb_cmd;
static void *g_last_cb_ctx = NULL;

static void test_out_cb(void *ctx, const struct annibale_ext_hid_output *cmd) {
	/* Critical invariant: transport output callback MUST run outside ext_hid_lock. */
	assert(g_lock_depth == 0);
	g_cb_calls++;
	g_last_cb_ctx = ctx;
	g_last_cb_cmd = *cmd;
}

static struct annibale_ext_hid_device_desc make_desc(uint8_t kind, uint8_t slot, uint8_t transport,
    uint32_t caps, const char *uid) {
	struct annibale_ext_hid_device_desc d;
	memset(&d, 0, sizeof(d));
	d.abi_version = ANNIBALE_EXT_HID_ABI_VERSION;
	d.kind = kind;
	d.slot = slot;
	d.transport = transport;
	d.present = 1u;
	d.caps = caps;
	d.vendor_id = 0x1234u;
	d.product_id = 0x5678u;
	d.battery_pct = ANNIBALE_EXT_HID_BATTERY_UNKNOWN;
	if (kind == ANNIBALE_EXT_HID_KIND_POINTER) {
		d.button_count = 3u;
		d.scroll_axes = 2u;
	}
	snprintf(d.unique_id, sizeof(d.unique_id), "%s", uid);
	snprintf(d.product_name, sizeof(d.product_name), "Test-%s", uid);
	return d;
}

static size_t read_events(struct annibale_ext_hid_event *out, size_t max_n, int ioflag, int *rc_out) {
	struct uio u = { (uint8_t *)out, max_n * sizeof(*out), 0, 1 };
	int rc = ext_hid_read(0, &u, ioflag);
	if (rc_out != NULL) *rc_out = rc;
	return u.pos / sizeof(*out);
}

int main(void) {
	annibale_ext_hid_init();
	assert(g_cdev_added == 1 && g_devfs_made == 1);

	/* 1. Root-only open & non-blocking empty read */
	g_is_root = 0;
	assert(ext_hid_open(0, 0, 0, NULL) == EPERM);
	g_is_root = 1;
	assert(ext_hid_open(0, 0, 0, NULL) == 0);

	struct annibale_ext_hid_event evs[16];
	int rc = 0;
	assert(read_events(evs, 4, IO_NDELAY, &rc) == 0 && rc == EAGAIN);
	struct uio short_u = { (uint8_t *)evs, 32, 0, 1 };
	assert(ext_hid_read(0, &short_u, IO_NDELAY) == EINVAL);

	/* 2. Kernel USB keyboard + Bluetooth mouse ordered causal drain */
	void *usb_ctx = (void *)0x1111;
	annibale_ext_hid_dev_register_output_cb(ANNIBALE_EXT_HID_TRANSPORT_USB, test_out_cb, usb_ctx);
	struct annibale_ext_hid_device_desc ukbd = make_desc(ANNIBALE_EXT_HID_KIND_KEYBOARD, 0,
	    ANNIBALE_EXT_HID_TRANSPORT_USB, ANNIBALE_EXT_HID_CAP_KBD_LEDS, "usb-kbd-0");
	struct annibale_ext_hid_device_desc bptr = make_desc(ANNIBALE_EXT_HID_KIND_POINTER, 0,
	    ANNIBALE_EXT_HID_TRANSPORT_BLUETOOTH, 0u, "bt-ptr-0");

	uint64_t g_kbd = annibale_ext_hid_dev_set_device(&ukbd);
	uint64_t g_ptr = annibale_ext_hid_dev_set_device(&bptr);
	assert(g_kbd == 1u && g_ptr == 2u);
	assert(annibale_ext_hid_dev_submit_key(0, ANNIBALE_HID_PAGE_KEYBOARD, 0x04u, true));
	assert(annibale_ext_hid_dev_submit_pointer(0, 1u, ANNIBALE_EXT_HID_Q16_ONE, 0, 0, 0));

	size_t n = read_events(evs, 16, IO_NDELAY, &rc);
	assert(rc == 0 && n == 5);
	for (size_t i = 1; i < n; i++) {
		assert(evs[i].timestamp_mach >= evs[i - 1].timestamp_mach);
	}
	assert(evs[0].op == ANNIBALE_EXT_HID_OP_ATTACH && evs[0].kind == ANNIBALE_EXT_HID_KIND_KEYBOARD);
	assert(evs[1].op == ANNIBALE_EXT_HID_OP_KEY && evs[1].u.key.usage == ANNIBALE_HID_USAGE_KBD_POWER);
	assert(evs[2].op == ANNIBALE_EXT_HID_OP_ATTACH && evs[2].kind == ANNIBALE_EXT_HID_KIND_POINTER);
	assert(evs[3].op == ANNIBALE_EXT_HID_OP_KEY && evs[3].u.key.usage == 0x04u);
	assert(evs[4].op == ANNIBALE_EXT_HID_OP_POINTER_REL && evs[4].u.pointer.button_mask == 1u);

	/* 3. GET_SLOT, MARK_OPENED, and close() resetting opened */
	struct annibale_ext_hid_slot_query q;
	memset(&q, 0, sizeof(q));
	q.kind = ANNIBALE_EXT_HID_KIND_KEYBOARD;
	q.slot = 0u;
	assert(ext_hid_ioctl(0, ANNIBALE_EXT_HID_IOC_GET_SLOT, (caddr_t)&q, 0, NULL) == 0);
	assert(q.attached == 1u && q.opened == 0u && q.generation == g_kbd);
	assert(strcmp(q.desc.unique_id, "usb-kbd-0") == 0);

	struct annibale_ext_hid_mark_opened mo = { g_kbd + 99u, ANNIBALE_EXT_HID_KIND_KEYBOARD, 0u, 0u, 0u };
	assert(ext_hid_ioctl(0, ANNIBALE_EXT_HID_IOC_MARK_OPENED, (caddr_t)&mo, 0, NULL) == ESTALE);
	mo.generation = g_kbd;
	assert(ext_hid_ioctl(0, ANNIBALE_EXT_HID_IOC_MARK_OPENED, (caddr_t)&mo, 0, NULL) == 0);
	assert(ext_hid_ioctl(0, ANNIBALE_EXT_HID_IOC_GET_SLOT, (caddr_t)&q, 0, NULL) == 0 && q.opened == 1u);

	assert(ext_hid_close(0, 0, 0, NULL) == 0);
	assert(ext_hid_ioctl(0, ANNIBALE_EXT_HID_IOC_GET_SLOT, (caddr_t)&q, 0, NULL) == 0 && q.opened == 0u);

	/* 4. Reverse output via ioctl + write() (unlocked callback + dedup + stale reject) */
	struct annibale_ext_hid_output led;
	memset(&led, 0, sizeof(led));
	led.generation = g_kbd;
	led.kind = ANNIBALE_EXT_HID_KIND_KEYBOARD;
	led.slot = 0u;
	led.op = ANNIBALE_EXT_HID_OUT_KBD_LED;
	led.value = 0x2u;
	assert(ext_hid_ioctl(0, ANNIBALE_EXT_HID_IOC_SEND_OUTPUT, (caddr_t)&led, 0, NULL) == 0);
	assert(g_cb_calls == 1 && g_last_cb_ctx == usb_ctx && g_last_cb_cmd.value == 0x2u);
	assert(ext_hid_ioctl(0, ANNIBALE_EXT_HID_IOC_SEND_OUTPUT, (caddr_t)&led, 0, NULL) == EALREADY);
	assert(g_cb_calls == 1);
	led.generation = g_kbd + 1u;
	assert(ext_hid_ioctl(0, ANNIBALE_EXT_HID_IOC_SEND_OUTPUT, (caddr_t)&led, 0, NULL) == ESTALE);

	led.generation = g_kbd;
	led.value = 0x3u;
	struct uio wu = { (uint8_t *)&led, sizeof(led), 0, 0 };
	assert(ext_hid_write(0, &wu, 0) == 0 && g_cb_calls == 2 && g_last_cb_cmd.value == 0x3u);

	/* 5. Strict VIRTUAL confinement on SET_DEVICE and INJECT_EVENT */
	struct annibale_ext_hid_set_device_req sreq;
	memset(&sreq, 0, sizeof(sreq));
	sreq.desc = make_desc(ANNIBALE_EXT_HID_KIND_KEYBOARD, 1, ANNIBALE_EXT_HID_TRANSPORT_USB, 0u, "spoof");
	assert(ext_hid_ioctl(0, ANNIBALE_EXT_HID_IOC_SET_DEVICE, (caddr_t)&sreq, 0, NULL) == EPERM);
	/* Cannot detach USB-owned slot 0 from userland */
	sreq.desc = ukbd;
	sreq.desc.present = 0u;
	assert(ext_hid_ioctl(0, ANNIBALE_EXT_HID_IOC_SET_DEVICE, (caddr_t)&sreq, 0, NULL) == EPERM);
	/* Cannot inject into USB-owned slot 0 */
	struct annibale_ext_hid_event iev;
	memset(&iev, 0, sizeof(iev));
	iev.generation = g_kbd;
	iev.kind = ANNIBALE_EXT_HID_KIND_KEYBOARD;
	iev.slot = 0u;
	iev.op = ANNIBALE_EXT_HID_OP_KEY;
	iev.u.key.usage_page = ANNIBALE_HID_PAGE_KEYBOARD;
	iev.u.key.usage = 0x05u;
	iev.u.key.down = 1u;
	assert(ext_hid_ioctl(0, ANNIBALE_EXT_HID_IOC_INJECT_EVENT, (caddr_t)&iev, 0, NULL) == EPERM);

	/* Valid VIRTUAL device attach + inject + kind/op mismatch rejection */
	sreq.desc = make_desc(ANNIBALE_EXT_HID_KIND_KEYBOARD, 1, ANNIBALE_EXT_HID_TRANSPORT_VIRTUAL, 0u, "virt-kbd-1");
	assert(ext_hid_ioctl(0, ANNIBALE_EXT_HID_IOC_SET_DEVICE, (caddr_t)&sreq, 0, NULL) == 0);
	assert(sreq.generation == 3u);
	iev.generation = sreq.generation;
	iev.slot = 1u;
	iev.op = ANNIBALE_EXT_HID_OP_POINTER_REL; /* mismatch with KIND_KEYBOARD */
	assert(ext_hid_ioctl(0, ANNIBALE_EXT_HID_IOC_INJECT_EVENT, (caddr_t)&iev, 0, NULL) == EINVAL);
	iev.op = ANNIBALE_EXT_HID_OP_KEY;
	assert(ext_hid_ioctl(0, ANNIBALE_EXT_HID_IOC_INJECT_EVENT, (caddr_t)&iev, 0, NULL) == 0);

	/* 6. Transport detach releases USB slot 0 held keys while keeping BT pointer + virtual kbd */
	assert(read_events(evs, 16, IO_NDELAY, &rc) == 3 && rc == 0);
	assert(annibale_ext_hid_dev_detach_transport(ANNIBALE_EXT_HID_TRANSPORT_USB) == 1u);
	n = read_events(evs, 16, IO_NDELAY, &rc);
	assert(rc == 0 && n == 3);
	assert(evs[0].op == ANNIBALE_EXT_HID_OP_KEY && evs[0].u.key.usage == 0x04u && evs[0].u.key.down == 0u);
	assert(evs[1].op == ANNIBALE_EXT_HID_OP_KEY && evs[1].u.key.usage == ANNIBALE_HID_USAGE_KBD_POWER && evs[1].u.key.down == 0u);
	assert(evs[2].op == ANNIBALE_EXT_HID_OP_DETACH && evs[2].generation == g_kbd);

	/* Stats verify attached_mask has BT pointer + virtual keyboard, USB detached */
	struct annibale_ext_hid_stats st;
	assert(ext_hid_ioctl(0, ANNIBALE_EXT_HID_IOC_GET_STATS, (caddr_t)&st, 0, NULL) == 0);
	uint64_t exp_mask = (1ULL << annibale_ext_hid_flat_index(ANNIBALE_EXT_HID_KIND_KEYBOARD, 1)) |
	                    (1ULL << annibale_ext_hid_flat_index(ANNIBALE_EXT_HID_KIND_POINTER, 0));
	assert(st.attached_mask == exp_mask);
	assert(st.output_accepted == 2u && st.output_rejected == 2u);
	assert(g_lock_depth == 0);
	printf("test-annibale-ext-hid-dev: PASS\n");
	return 0;
}
"""


def check_xnu_arm64_input_compile(td: Path) -> None:
    obj_json = ROOT / "build/DEVELOPMENT_ARM64_BCM2837/bsd/DEVELOPMENT/annibale_input.o.json"
    if not obj_json.is_file():
        return
    cc = json.loads(obj_json.read_text().strip().rstrip(","))
    if not Path(cc["directory"]).is_dir():
        return
    out_obj = str(td / "annibale_input.o")
    args: list[str] = []
    i = 0
    while i < len(cc["arguments"]):
        a = cc["arguments"][i]
        if a == "-o":
            args.extend(["-o", out_obj])
            i += 2
            continue
        if a.endswith("annibale_input.c"):
            args.append(str(DEV_DIR / "annibale_input.c"))
            i += 1
            continue
        if a in ("-MD", "-MF", "-MT", "-MQ"):
            i += 2 if a != "-MD" else 1
            continue
        args.append(a)
        i += 1
    args[2:2] = ["-I", str(BSD_INC), "-I", str(DEV_DIR), "-Wshadow"]
    r = subprocess.run(args, cwd=cc["directory"], capture_output=True, text=True, check=False)
    assert r.returncode == 0, f"XNU arm64 annibale_input.c compile failed:\n{r.stderr}"
    warns = [l for l in r.stderr.splitlines() if "annibale_ext_hid" in l]
    assert not warns, f"unexpected warnings:\n{warns}"


def main() -> int:
    with tempfile.TemporaryDirectory(prefix="annibale-ext-hid-dev-") as td_s:
        td = Path(td_s)
        src = td / "dev_test.c"
        exe = td / "dev_test"
        src.write_text(HARNESS)
        subprocess.run(
            ["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wshadow",
             "-fsanitize=address,undefined",
             "-I", str(BSD_INC), "-I", str(DEV_DIR), str(src), "-o", str(exe)],
            check=True,
        )
        subprocess.run([str(exe)], check=True, timeout=10)
        check_xnu_arm64_input_compile(td)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
