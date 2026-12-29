/* SPDX-License-Identifier: MIT */
/*
 * f2fs-resize: Freestanding arm64 Android F2FS online shrink & verification tool.
 *
 * Modes:
 *   f2fs-resize TARGET status
 *   f2fs-resize TARGET probe
 *   f2fs-resize TARGET shrink REQ_F2FS_BLKS [NEW_PART_BLKS]
 *
 * TARGET must be a block device. Probe and shrink require its device number
 * to match the open /data directory. Keep both fds pinned through the ioctl
 * and re-read both superblocks on the same device fd. Never touches GPT.
 *
 * Built without any C library (raw system calls), for adb's root shell:
 *   tools/android/build.sh
 */
#include <stdint.h>
#include <stdbool.h>

typedef unsigned long u64;
#define ARM64_AT_FDCWD (-100)
#define ARM64_O_DIRECTORY 040000
#define S_TYPE_MASK 0170000
#define S_BLOCK     0060000
#define S_DIR       0040000

/* Linux arm64 UAPI: asm-generic/stat.h, 64-bit struct stat. */
struct arm64_stat {
	uint64_t dev, ino;
	uint32_t mode, nlink, uid, gid;
	uint64_t rdev;
	uint64_t unused[11];
};
_Static_assert(sizeof(struct arm64_stat) == 128, "arm64 stat ABI");

#define F2FS_IOC_RESIZE_FS 0x4008f510UL         /* _IOW(0xf5, 16, __u64) */
#define F2FS_SUPER_MAGIC   0xF2F52010U
#define F2FS_SB0_OFF       1024ULL
#define F2FS_SB1_OFF       5120ULL
#define F2FS_SB_READ_SIZE  8192U
#define F2FS_OFF_MAGIC     0U
#define F2FS_OFF_LOG_BSZ   16U                  /* +12 is log_sectors_per_block */
#define F2FS_OFF_BLK_CNT   36U                  /* __le64 block_count */

struct f2fs_sb_summary {
	uint32_t magic;
	uint32_t log_blocksize;
	uint64_t block_count;
};

static inline uint32_t
f2fs_le32(const uint8_t *p)
{
	return ((uint32_t)p[0]) | ((uint32_t)p[1] << 8) |
	       ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline uint64_t
f2fs_le64(const uint8_t *p)
{
	return ((uint64_t)f2fs_le32(p)) | ((uint64_t)f2fs_le32(p + 4) << 32);
}

static inline bool
f2fs_parse_dual_sb(const uint8_t *buf8k, uint32_t len, struct f2fs_sb_summary *out)
{
	if (buf8k == 0 || out == 0 || len < F2FS_SB_READ_SIZE) {
		return false;
	}
	const uint8_t *sb0 = buf8k + F2FS_SB0_OFF;
	const uint8_t *sb1 = buf8k + F2FS_SB1_OFF;
	uint32_t m0 = f2fs_le32(sb0 + F2FS_OFF_MAGIC);
	uint32_t m1 = f2fs_le32(sb1 + F2FS_OFF_MAGIC);
	uint32_t l0 = f2fs_le32(sb0 + F2FS_OFF_LOG_BSZ);
	uint32_t l1 = f2fs_le32(sb1 + F2FS_OFF_LOG_BSZ);
	uint64_t b0 = f2fs_le64(sb0 + F2FS_OFF_BLK_CNT);
	uint64_t b1 = f2fs_le64(sb1 + F2FS_OFF_BLK_CNT);

	if (m0 != F2FS_SUPER_MAGIC || m1 != F2FS_SUPER_MAGIC ||
	    l0 != 12U || l1 != 12U || b0 == 0 || b0 != b1) {
		return false;
	}
	out->magic = m0;
	out->log_blocksize = l0;
	out->block_count = b0;
	return true;
}

static inline bool
f2fs_shrink_plan_valid(uint64_t old_blocks, uint64_t req_blocks, uint64_t new_part_blocks)
{
	if (req_blocks == 0 || req_blocks >= old_blocks) {
		return false;
	}
	if (new_part_blocks != 0 && req_blocks > new_part_blocks) {
		return false;
	}
	return true;
}

#ifdef F2FS_RESIZE_HOST_TEST
/* Host tests supply an in-memory syscall model, never the native ABI. */
static long sys4(long n, long a, long b, long c, long d);
#else
static long
sys4(long n, long a, long b, long c, long d)
{
	register long x8 __asm__("x8") = n, x0 __asm__("x0") = a, x1 __asm__("x1") = b;
	register long x2 __asm__("x2") = c, x3 __asm__("x3") = d;
	__asm__ volatile ("svc 0" : "+r"(x0) : "r"(x8), "r"(x1), "r"(x2), "r"(x3) : "memory");
	return x0;
}
#endif

static void
say(const char *s)
{
	long n = 0;
	while (s[n]) {
		n++;
	}
	sys4(64, 1, (long)s, n, 0);             /* write */
}

static void
say_num(u64 v)
{
	char b[24];
	int i = 23;
	b[i] = 0;
	do {
		b[--i] = (char)('0' + v % 10);
		v /= 10;
	} while (v);
	say(b + i);
}

static int
equal(const char *a, const char *b)
{
	while (*a && *a == *b) {
		a++;
		b++;
	}
	return *a == *b;
}

static bool
parse_u64(const char *s, uint64_t *out)
{
	uint64_t v = 0;
	if (!s || !*s) {
		return false;
	}
	for (const char *p = s; *p; p++) {
		if (*p < '0' || *p > '9') {
			return false;
		}
		uint64_t digit = (uint64_t)(*p - '0');
		if (v > (UINT64_MAX - digit) / 10ULL) {
			return false;
		}
		v = v * 10ULL + digit;
	}
	*out = v;
	return true;
}

static bool
read_dual_sb_fd(long fd, struct f2fs_sb_summary *out)
{
	uint8_t buf[F2FS_SB_READ_SIZE];
	long got = 0;
	while (got < (long)sizeof(buf)) {
		long r = sys4(67, fd, (long)(buf + got), (long)sizeof(buf) - got, got); /* pread64 */
		if (r <= 0) {
			return false;
		}
		got += r;
	}
	return f2fs_parse_dual_sb(buf, (uint32_t)got, out);
}

static int
run_verified(const char *target, const char *mode, uint64_t req_blocks, uint64_t new_part_blocks)
{
	struct arm64_stat device, mount;
	struct f2fs_sb_summary before, after;
	long dev_fd = sys4(56, ARM64_AT_FDCWD, (long)target, 0, 0); /* openat O_RDONLY */
	long mount_fd = -1;
	int result = 1;

	if (dev_fd < 0 || sys4(80, dev_fd, (long)&device, 0, 0) != 0 ||
	    (device.mode & S_TYPE_MASK) != S_BLOCK || device.rdev == 0) {
		say("f2fs-resize: cannot verify target block device\n");
		goto out;
	}
	if (!equal(mode, "status")) {
		mount_fd = sys4(56, ARM64_AT_FDCWD, (long)"/data", ARM64_O_DIRECTORY, 0);
		if (mount_fd < 0 || sys4(80, mount_fd, (long)&mount, 0, 0) != 0 ||
		    (mount.mode & S_TYPE_MASK) != S_DIR || mount.dev != device.rdev) {
			say("f2fs-resize: target does not match the open /data filesystem\n");
			goto out;
		}
	}
	if (!read_dual_sb_fd(dev_fd, &before)) {
		say("f2fs-resize: dual superblock verification FAILED\n");
		goto out;
	}
	if (equal(mode, "status")) {
		say("F2FS_STATUS_OK blocks=");
		say_num(before.block_count);
		say(" block_bytes=4096\n");
		result = 0;
		goto out;
	}

	bool probe = equal(mode, "probe");
	if (probe) {
		req_blocks = (uint64_t)1 << 40;
		if (req_blocks <= before.block_count) {
			say("f2fs-resize: cannot guarantee out-of-range probe\n");
			goto out;
		}
	} else if (!f2fs_shrink_plan_valid(before.block_count, req_blocks, new_part_blocks)) {
		say("f2fs-resize shrink: pre-flight bounds check FAILED\n");
		goto out;
	}

	uint64_t ioctl_blocks = req_blocks;
	long r = sys4(29, mount_fd, (long)F2FS_IOC_RESIZE_FS, (long)&ioctl_blocks, 0);
	if (probe && r == -22) {
		say("IOCTL_SUPPORTED (-22 EINVAL)\n");
		result = 0;
		goto out;
	}
	if (probe || r != 0) {
		say("f2fs-resize: unexpected F2FS_IOC_RESIZE_FS result, errno ");
		say_num((u64)(r < 0 ? -r : r));
		say("\n");
		goto out;
	}
	/* A section-granular shrink can leave a remainder above the request.
	 * Only accept that when an explicit partition limit covers it. */
	uint64_t limit = new_part_blocks ? new_part_blocks : req_blocks;
	if (!read_dual_sb_fd(dev_fd, &after) ||
	    after.block_count >= before.block_count ||
	    after.block_count < req_blocks || after.block_count > limit) {
		say("f2fs-resize shrink: post-shrink superblock verification FAILED\n");
		goto out;
	}
	say("SHRINK_VERIFIED_OK\n");
	result = 0;
out:
	if (mount_fd >= 0) {
		sys4(57, mount_fd, 0, 0, 0);
	}
	if (dev_fd >= 0) {
		sys4(57, dev_fd, 0, 0, 0);
	}
	return result;
}

#ifdef F2FS_RESIZE_HOST_TEST
static int f2fs_resize_main(int argc, char **argv)
#else
int main(int argc, char **argv)
#endif
{
	if (argc < 3) {
		say("usage: f2fs-resize BLOCK_DEVICE status|probe|shrink REQ_BLKS [NEW_PART_BLKS]\n");
		return 2;
	}
	const char *target = argv[1];
	const char *mode = argv[2];
	if (!(target[0] == '/' && target[1] == 'd' && target[2] == 'e' &&
	      target[3] == 'v' && target[4] == '/' && target[5])) {
		say("f2fs-resize: a block device is required; mountpoint forms are unsupported\n");
		return 2;
	}
	uint64_t req_blocks = 0, new_part_blocks = 0;
	if (equal(mode, "shrink")) {
		if ((argc != 4 && argc != 5) || !parse_u64(argv[3], &req_blocks) || !req_blocks ||
		    (argc == 5 && (!parse_u64(argv[4], &new_part_blocks) || !new_part_blocks))) {
			say("f2fs-resize shrink: invalid block counts\n");
			return 2;
		}
	} else if (argc != 3 || (!equal(mode, "status") && !equal(mode, "probe"))) {
		say("f2fs-resize: unknown mode or unexpected arguments\n");
		return 2;
	}
	return run_verified(target, mode, req_blocks, new_part_blocks);
}

#ifndef F2FS_RESIZE_HOST_TEST
__attribute__((naked, noreturn)) void
_start(void)
{
	__asm__ volatile (
		"ldr x0, [sp]\n"
		"add x1, sp, #8\n"
		"bl main\n"
		"mov x8, #93\n"         /* exit */
		"svc 0\n");
}
#endif /* !F2FS_RESIZE_HOST_TEST */
