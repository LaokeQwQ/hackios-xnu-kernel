/*
 * "oem push" and the download after it: a file into the running kernel's inbox, where annsh "pull"
 * finds it (kern.annibale.inbox), so a library can be replaced while iOS runs. The download goes
 * straight into the kernel's buffer, which is the kernel's memory and none of the loader's or the
 * payload's; the length and then the sequence number follow it, the order the kernel reads them in.
 * Split out of loader_06_usb_entry.inc to keep every fragment under the 1200-line limit (AGENTS.md 2).
 */
static int download_to_inbox;

static struct kernel_live *
inbox_live(void)
{
	struct kernel_live *live = (struct kernel_live *)(uintptr_t)running_live;

	return live != NULL && live->magic2 == KERNEL_LIVE_MAGIC2 && live->magic3 == KERNEL_LIVE_MAGIC3 &&
	    live->magic4 == KERNEL_LIVE_MAGIC4 ? live : NULL;
}

static void
inbox_download(const char *size)
{
	struct kernel_live *live = inbox_live();
	uint64_t total = parse_number(size, 16), got = 0;
	uint8_t *dest;

	download_to_inbox = 0;
	if (live == NULL || total == 0 || total > live->inbox_size) {
		fb_reply("FAIL", live == NULL ? "this kernel has no inbox" : "bad size");
		return;
	}
	dest = (uint8_t *)(uintptr_t)(live->inbox + running_slide);
	fb_reply_data(total);
	while (got < total) {
		uint64_t want = total - got > USB_CHUNK ? USB_CHUNK : total - got;
		int64_t r = usb_rx(usb_rx_buf, want, 0);
		if (r <= 0) {
			break;
		}
		memcpy(dest + got, usb_rx_buf, (size_t)r);
		got += (uint64_t)r;
	}
	if (got != total) {
		fb_reply("FAIL", "short transfer");
		return;
	}
	*(volatile uint64_t *)&live->inbox_len = total;
	__asm__ volatile ("dmb ish" ::: "memory");
	*(volatile uint64_t *)&live->inbox_seq = live->inbox_seq + 1;
	fb_reply("OKAY", "");
}
