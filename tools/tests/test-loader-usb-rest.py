#!/usr/bin/env python3
"""Host test of the USB controller's rest while a kernel runs (loader_06c_usb_rest.inc)."""
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
SOURCE = (ROOT / "xnuloader/loader_06c_usb_rest.inc").read_text()

HARNESS = r"""
#include <assert.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define FREQ 19200000ULL
static uint64_t now = 1000 * FREQ;
static uint64_t reg_CNTFRQ_EL0(void) { return FREQ; }
static uint64_t reg_CNTVCT_EL0(void) { return now; }
#define READ_SYSREG(r) reg_##r()

struct platform { int x; };
static const struct platform platform_annibale;
static const struct platform *PLAT = &platform_annibale;
#define KERNEL_LIVE_MAGIC7      0x374556494c554e58ULL
struct kernel_live { uint64_t magic7; uint32_t usb_rests; };
static struct kernel_live kernel = { KERNEL_LIVE_MAGIC7, 0 };
static const struct kernel_live *running_live = &kernel;
static int resets, usb_resting;
static const char *answer;
static void fb_reply(const char *code, const char *text) { answer = code; (void)text; }
static void print(const char *format, ...) { (void)format; }
static uint64_t parse_number(const char *c, unsigned base) { return strtoull(c, NULL, (int)base); }
static int64_t psci_reset_attempt(void) { resets++; return 0; }

@DEFINES@
@STATE@

@CODE@

static void after(uint64_t milliseconds) { now += FREQ * milliseconds / 1000; }

int
main(void)
{
	/* only for a running kernel, and not without end */
	usb_rest_command("0");
	assert(answer[0] == 'F' && usb_rest.state == USB_AWAKE);
	usb_rest_command("901");
	assert(answer[0] == 'F');
	running_live = NULL;
	usb_rest_command("30");
	assert(answer[0] == 'F' && usb_rest_round() == 0);
	running_live = &kernel;

	/* the reply goes out first, then nobody looks at the controller until the time is up */
	usb_rest_command("30");
	assert(answer[0] == 'O' && usb_rest_round() == 0);
	after(USB_REST_SETTLE_MS);
	assert(usb_rest_round() == 1 && usb_resting && kernel.usb_rests);
	after(29000);
	assert(usb_rest_round() == 1);
	after(1000);
	assert(usb_rest_round() == 0 && usb_rest.state == USB_RETURNING && !usb_resting);
	after(5000);
	assert(usb_rest_round() == 0 && resets == 0);
	usb_rest_heard();
	after(60000);
	assert(usb_rest.state == USB_AWAKE && usb_rest_round() == 0 && resets == 0);

	/* nobody can reach the phone any more: it starts anew */
	usb_rest_command("1");
	after(USB_REST_SETTLE_MS);
	assert(usb_rest_round() == 1);
	after(1000);
	assert(usb_rest_round() == 0);
	after(USB_REST_RETURN_SECONDS * 1000);
	assert(usb_rest_round() == 0 && resets == 1);

	/* a kernel that ends meanwhile takes the rest along: the next one is not reset for it */
	usb_rest_enter(USB_RESTS);
	usb_rest_run_over();
	assert(usb_rest_round() == 0 && usb_rest.state == USB_AWAKE && !usb_resting);
	after(USB_REST_RETURN_SECONDS * 1000);
	assert(usb_rest_round() == 0 && resets == 1);
	return 0;
}
"""


def main():
    code = SOURCE.split("/* UR-BEGIN", 1)[1].split("*/\n", 1)[1].split("/* UR-END */", 1)[0]
    text = HARNESS.replace("@DEFINES@", "\n".join(re.findall(r"^#define USB_REST.*$", SOURCE, re.M)))
    text = text.replace("@STATE@", re.search(r"^static struct \{.*?^\} usb_rest;$", SOURCE, re.M | re.S)[0])
    text = text.replace("@CODE@", code)
    with tempfile.TemporaryDirectory() as work:
        source, program = Path(work, "test.c"), Path(work, "test")
        source.write_text(text)
        subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter", "-o", program, source], check=True)
        subprocess.run([program], check=True)
    entry = (ROOT / "xnuloader/loader_06_usb_entry.inc").read_text()
    poll = entry.split("usb_poll_command(void)\n{", 1)[1]
    assert poll.index("usb_rest_round()") < poll.index("USB->handle_event")
    assert "usb_rest_heard();" in entry.split("fb_command(char *cmd)\n{", 1)[1][:300]
    print("the USB controller's rest: ok")


if __name__ == "__main__":
    main()
