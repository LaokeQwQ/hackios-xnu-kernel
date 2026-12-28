#!/usr/bin/env python3
"""Run the Bluetooth chip's in-band sleep (annibale_bt_sleep.inc, bt_ring_fill()) against a model of the chip and the UART."""
from pathlib import Path
import re
import subprocess
import sys
import tempfile

BSD = Path(__file__).resolve().parents[2] / "xnu/files/bsd"
SOURCE = BSD / "dev/annibale"

FIXTURE = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/annibale_rest.h>
#include <sys/annibale_wake_pin.h>
#define BT_RING 0x40000u
#define IBS_WAKE_ACK 0xfc
#define IBS_WAKE_IND 0xfd
#define IBS_SLEEP_IND 0xfe
#define NSEC_PER_USEC 1000ull
#define NSEC_PER_MSEC 1000000ull
#define MS NSEC_PER_MSEC
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define MAX(a, b) ((a) > (b) ? (a) : (b))
#define os_atomic_inc(p, order) ((*(p))++)
#define os_atomic_store(p, v, order) (*(p) = (v))
#define bt_say(...) (said++)
typedef const volatile void *event_t;
static unsigned said;

static uint8_t bt_ring[BT_RING];
static uint32_t bt_ring_in, bt_ring_out, bt_ring_staged, bt_h4_hdr_pos, bt_h4_rem, bt_h4_len_lo;
static uint8_t bt_h4_type;
static bool bt_h4_discard;
static volatile uint32_t bt_irq_event;
static uint64_t bt_stat_wire_rx_bytes, bt_stat_bad_h4;
static uint32_t frames;
static void bt_finish_wire_frame(void) { frames++; bt_ring_in = bt_ring_staged; }
enum { BAUD_IDLE, BAUD_WAITING } bt_baud_owner;

/* ---- time, the chip's bytes on their way, the receiver and its pin */
static uint64_t now = 1000 * MS, limit;
static struct { uint64_t at; uint8_t byte; } wire[256];
static unsigned wired, arrived;
static uint8_t rx[256], sent[256];
static uint64_t sent_at[256];
static uint32_t rx_len, sents, lost, pin_falls;
static bool receiving = true, masked, busy = true, pin_wakes = true, answers = true, stuck_byte;
static unsigned lose;           /* how many of the next WAKE_INDs the chip does not hear */
static uint64_t chip_takes = 4 * MS, wait_end;

static uint64_t mach_absolute_time(void) { return now += 100; }
static void clock_interval_to_deadline(uint32_t n, uint32_t u, uint64_t *t) { *t = now + (uint64_t)n * u; }
static void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) { *ns = t; }
static void thread_wakeup(event_t e) { assert(e == &bt_irq_event); }
static void chip_says(uint64_t after, uint8_t b)
{
	assert(wired < 256 && (wired == arrived || wire[wired - 1].at <= now + after));
	wire[wired].at = now + after; wire[wired++].byte = b;
}
static struct annibale_wake_pin *pin;
/* What has arrived by now. Without the receiver a byte only pulls its pin down. */
static void deliver(void)
{
	for (; arrived < wired && wire[arrived].at <= now; arrived++) {
		if (receiving) {
			rx[rx_len++] = wire[arrived].byte;
			if (!masked) { masked = true; bt_irq_event++; }
		} else {
			lost++;
			if (pin && pin->armed) { pin->armed = false; pin_falls++; pin->fell(); }
		}
	}
}
#define assert_wait_deadline(event, how, d) ((void)(event), wait_end = (d))
#define clear_wait(thread, why) ((void)0)
static void wait_for_it(void)
{
	uint32_t seen = bt_irq_event;
	uint64_t end = wait_end ? MIN(wait_end, limit) : limit;

	assert(busy || !receiving);
	while (bt_irq_event == seen && now < end) {
		now = arrived < wired ? MIN(end, MAX(now, wire[arrived].at)) : end;
		deliver();
	}
}
#define thread_block(continuation) wait_for_it()

/* ---- the UART */
void annibale_busy(enum annibale_busy who, bool yes) { assert(who == ANNIBALE_BUSY_BLUETOOTH && yes != busy && !receiving); busy = yes; }
bool annibale_wake_pin_setup(struct annibale_wake_pin *p) { assert(p->gpio == 27 && p->pdc == 84 && p->intid == 592); if (pin_wakes) p->pin = 1; return pin_wakes; }
void annibale_wake_pin_disarm(struct annibale_wake_pin *p) { p->armed = false; }
static bool annibale_bt_uart_rest(struct annibale_wake_pin *p)
{
	assert(receiving);
	if (rx_len || stuck_byte) return false;
	receiving = false; masked = true; pin = p; p->armed = true;
	return true;
}
static void annibale_bt_uart_resume(void) { assert(!receiving && busy && !pin->armed); receiving = true; }
static void annibale_bt_uart_unmask_irq(void) { assert(receiving); masked = false; if (rx_len) { masked = true; bt_irq_event++; } }
static uint32_t annibale_bt_uart_poll(void) { assert(receiving); deliver(); return 0; }
static const uint8_t *annibale_bt_uart_rx(uint32_t *n) { *n = rx_len; return rx; }
static void annibale_bt_uart_take(uint32_t n) { assert(n <= rx_len); memmove(rx, rx + n, rx_len -= n); }
static bool annibale_bt_uart_write(const uint8_t *p, uint32_t n)
{
	assert(n == 1 && sents < 256 && receiving);
	sent[sents] = *p; sent_at[sents++] = now;
	if (*p == IBS_WAKE_IND && answers && !(lose && lose--)) chip_says(chip_takes, IBS_WAKE_ACK);
	return true;
}
static uint32_t bt_ring_used(void) { return bt_ring_in - bt_ring_out; }

#include "annibale_bt_sleep.inc"
@FILL@

/* bt_pump_thread(), without its readers */
static void run(uint64_t ms)
{
	for (limit = now + ms * MS; now < limit;) {
		uint32_t seen = bt_irq_event;

		bt_ring_fill();
		uint64_t next = ibs_tend();
		ibs_wait(seen, next, !ibs_resting);
	}
	limit = UINT64_MAX;
}
static void packet(void) { bt_wake_locked(); assert(ibs_host == IBS_AWAKE && receiving && busy); }
static bool both_asleep(void) { return ibs_resting && !busy && !receiving && ibs_host == IBS_ASLEEP && !annibale_bt_chip_sends; }
static void event_from_chip(uint64_t after)
{
	static const uint8_t reset_done[] = { 4, 14, 4, 1, 3, 12, 0 };
	for (unsigned i = 0; i < sizeof(reset_done); i++) chip_says(after, reset_done[i]);
}

int main(void)
{
	uint64_t t;

	/* nobody has set the chip up: it stays awake for a minute, whatever it says itself */
	limit = UINT64_MAX;
	ibs_start();
	annibale_bt_chip_sends = true;
	chip_says(5 * MS, IBS_SLEEP_IND);
	run(59000); assert(!annibale_bt_chip_sends && !sents && busy && receiving);
	/* bluetoothd comes, and is silent for five seconds before the host says that it sleeps */
	packet(); assert(!sents); run(3000); packet(); run(4900); assert(!sents);
	run(200); assert(sents == 1 && sent[0] == IBS_SLEEP_IND && both_asleep());
	/* nothing to look at any more */
	t = bt_irq_event; run(100000); assert(bt_irq_event == t && both_asleep());

	/* the host has a packet: asks, waits for the answer, and is silent for 200 ms before it sleeps again */
	sents = 0; t = now; packet();
	assert(sents == 1 && sent[0] == IBS_WAKE_IND && now - t >= chip_takes && now - t < 6 * MS && !said);
	packet(); assert(sents == 1);
	run(150); packet(); run(150); assert(sents == 1);
	run(100); assert(sents == 2 && sent[1] == IBS_SLEEP_IND && both_asleep());
	assert(ibs_said.host_wakes == 1 && ibs_said.host_sleeps == 2 && ibs_said.slowest_us >= 4000 && !ibs_said.unanswered);

	/* a question that was not heard is repeated; a chip that never answers gets its packet all the same */
	sents = 0; lose = 2; packet(); assert(sents == 3 && sent[2] == IBS_WAKE_IND && sent_at[2] - sent_at[1] >= 100 * MS); run(300);
	sents = 0; answers = false; t = now; packet(); answers = true;
	assert(sents == IBS_ANSWER_TRIES && now - t >= 1000 * MS && now - t < 1100 * MS && ibs_said.unanswered == 1 && said == 1);
	run(300); assert(both_asleep());

	/* the chip has an event: its question is lost, the pin stands in for it, the event is read whole */
	sents = 0; chip_says(1000 * MS, IBS_WAKE_IND); event_from_chip(1010 * MS); chip_says(1200 * MS, IBS_SLEEP_IND);
	lost = pin_falls = 0; run(1100);
	assert(lost == 1 && pin_falls == 1 && sents == 1 && sent[0] == IBS_WAKE_ACK && sent_at[0] - now < 0 - 95 * MS);
	assert(frames == 1 && bt_ring_in - bt_ring_out == 7 && busy && annibale_bt_chip_sends && ibs_host == IBS_ASLEEP);
	run(200); assert(both_asleep() && ibs_said.calls == 1 && !ibs_said.false_calls);
	/* it did not see the answer and asks once more, now heard */
	sents = 0; chip_says(1 * MS, IBS_WAKE_IND); chip_says(30 * MS, IBS_WAKE_IND); run(50);
	assert(sents == 2 && sent[1] == IBS_WAKE_ACK && busy); chip_says(1 * MS, IBS_SLEEP_IND); run(5); assert(both_asleep());
	/* a spike on the pin: nothing follows, and it is over after 100 ms */
	pin->armed = false; pin->fell(); run(90); assert(busy); run(20); assert(both_asleep() && ibs_said.false_calls == 1);

	/* both at once: the host's question goes out while the chip still sends */
	sents = 0; chip_says(1 * MS, IBS_WAKE_IND); run(3); packet(); event_from_chip(1 * MS); run(250);
	assert(frames == 2 && ibs_host == IBS_ASLEEP && busy); chip_says(1 * MS, IBS_SLEEP_IND); run(5); assert(both_asleep());

	/* the indications' values inside a packet are its own */
	const uint8_t inside[] = { 4, 0xff, 3, 0xfe, 0xfd, 0xfc };
	packet(); for (unsigned i = 0; i < sizeof(inside); i++) chip_says(1 * MS, inside[i]);
	sents = 0; run(50); assert(frames == 3 && !sents); run(250); assert(both_asleep());

	/* no sleep during a change of speed, nor while a byte is on its way in */
	packet(); bt_baud_owner = BAUD_WAITING; run(1000); assert(ibs_host == IBS_AWAKE && busy); bt_baud_owner = BAUD_IDLE;
	stuck_byte = true; run(300); assert(ibs_host == IBS_ASLEEP && busy && receiving); stuck_byte = false; run(600); assert(both_asleep());

	/* full-ring IBS wake: bt_ring is 100% full at an H4 boundary, yet IBS_WAKE_ACK is still read in 4 ms */
	assert(both_asleep());
	uint32_t saved_out = bt_ring_out, saved_in = bt_ring_in, saved_staged = bt_ring_staged;
	bt_ring_out = 0; bt_ring_in = bt_ring_staged = BT_RING;
	uint32_t unanswered_before = ibs_said.unanswered;
	sents = 0; t = now; packet();
	assert(sents == 1 && sent[0] == IBS_WAKE_IND && now - t >= chip_takes && now - t < 6 * MS);
	assert(ibs_said.unanswered == unanswered_before);
	bt_ring_out = saved_out; bt_ring_in = saved_in; bt_ring_staged = saved_staged;
	run(300); assert(both_asleep());

	/* simultaneous chip pin-wake and host TX: bt_wake_locked() answers the pin wake first, no spurious false_call */
	uint32_t calls_before = ibs_said.calls, false_before = ibs_said.false_calls;
	sents = 0;
	chip_says(0, IBS_WAKE_IND);
	deliver();
	assert(pin_falls > 0 && ibs_called == 1);
	packet();
	assert(sents == 2 && sent[0] == IBS_WAKE_ACK && sent[1] == IBS_WAKE_IND);
	assert(ibs_said.calls == calls_before + 1 && ibs_called == 0);
	chip_says(1 * MS, IBS_SLEEP_IND);
	run(300);
	assert(both_asleep() && ibs_said.false_calls == false_before);

	/* a pin that cannot wake the phone: the receiver runs on, and the phone does not sleep as a whole */
	packet(); ibs_pin.pin = 0; pin_wakes = false; ibs_start(); run(61000); assert(ibs_host == IBS_ASLEEP && busy && receiving);
	assert(!bt_stat_bad_h4);
	return 0;
}
"""


def main():
    text = (SOURCE / "annibale_bt_ios.c").read_text()
    fill = re.search(r"^static void\nbt_ring_fill\(.*?^}\n", text, re.S | re.M).group(0)
    with tempfile.TemporaryDirectory(prefix="bt-sleep-") as directory:
        source, binary = Path(directory) / "sleep.c", Path(directory) / "sleep"
        source.write_text(FIXTURE.replace("@FILL@", fill))
        if sys.platform != "darwin":
            # Keep the real wake-pin layout; the UART model needs no Mach APIs.
            (Path(directory) / "mach").mkdir()
            (Path(directory) / "mach/mach_types.h").write_text("#include <stdint.h>\ntypedef uintptr_t vm_offset_t;\n")
        subprocess.run(["clang", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function", "-fsanitize=address,undefined",
                        "-I", directory, "-I", str(SOURCE), "-I", str(BSD), str(source), "-o", str(binary)], check=True)
        subprocess.run([str(binary)], check=True, timeout=30)
    print("in-band sleep: the first session, both sides' questions, lost ones, the pin, a spike, a change of speed: PASS")


if __name__ == "__main__":
    main()
