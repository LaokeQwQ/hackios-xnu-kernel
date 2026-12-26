/*
 * loader_04b_nvram_bootargs.inc - Freestanding CHRP NVRAM allowlisted boot-arg
 * extractor and merger for xnuloader.
 *
 * Extracts the dedicated `annibale-boot-args` variable from a verified CHRP
 * NVRAM bank's `common` partition, filters every token through a strict
 * compile-time 12-key allowlist with exact integer bounds (mirroring
 * annibale_settings_catalog.inc), and appends valid tokens to the kernel
 * command line.
 *
 * Safety invariants:
 *   - Completely bypassed if the payload command line contains
 *     `boot_defaults=0` or `annibale_nvram_args=0` (diagnostic / recovery
 *     override).
 *   - Bank integrity (CHRP `nvram` header checksum + full-bank Adler-32) is
 *     verified before reading any partition bytes.
 *   - Output is capped at 256 bytes, ASCII `[a-z0-9_= ]` only, deduplicated
 *     per key (last valid occurrence wins), and never splits a token across
 *     the command-line buffer boundary.
 *   - Boot-critical keys (`rd`, `rootdev`, `ufs`, `ufs_native`, `usb_handoff`,
 *     `boot_defaults`, `cpus`, `physbase`, `memsize`, `debug`, `serial`, etc.)
 *     can never pass the allowlist.
 */
#ifndef _LOADER_04B_NVRAM_BOOTARGS_INC
#define _LOADER_04B_NVRAM_BOOTARGS_INC

#include <stddef.h>
#include <stdint.h>

#define NBA_MAX_OUT_LEN 256u

struct nba_rule {
	const char *key;
	uint8_t     key_len;
	uint8_t     zero_allowed;
	int32_t     min_val;
	int32_t     max_val;
};

/* Exact mirror of ANN_DELIV_BOOT_ARG entries in annibale_settings_catalog.inc. */
static const struct nba_rule nba_rules[] = {
	{ "torch_max_s",  11, 0,    0, 3600 },
	{ "cpufreq_mhz",  11, 1, 1200, 4320 },
	{ "nfc",           3, 0,    0,    1 },
	{ "ir",            2, 0,    0,    1 },
	{ "mesa",          4, 0,    0,    1 },
	{ "gpu_log",       7, 0,    0,    1 },
	{ "syssleep",      8, 0,    0,    1 },
	{ "fb_relbuf",     9, 0,    0,    1 },
	{ "ipa_q6_halt",  11, 0,    0,    1 },
	{ "fb_dim_dcs",   10, 0,    0,    1 },
	{ "annibale_usb", 12, 0,    0,    1 },
	{ "pmic_adc5",     9, 0,    0,    2 },
};

#define NBA_RULE_COUNT (sizeof(nba_rules) / sizeof(nba_rules[0]))

static int
nba_is_space(char c)
{
	return c == ' ' || c == '\t' || c == '\r' || c == '\n';
}

static int
nba_mem_eq(const void *a, const void *b, size_t n)
{
	const uint8_t *pa = (const uint8_t *)a;
	const uint8_t *pb = (const uint8_t *)b;

	for (size_t i = 0; i < n; i++) {
		if (pa[i] != pb[i]) {
			return 0;
		}
	}
	return 1;
}

static uint8_t
nba_chrp_sum(const uint8_t *h)
{
	uint16_t sum = h[0];

	for (int i = 2; i < 16; i++) {
		sum = (uint16_t)(sum + h[i]);
	}
	while (sum > 0xffu) {
		sum = (uint16_t)((sum & 0xffu) + (sum >> 8));
	}
	return (uint8_t)sum;
}

static uint32_t
nba_adler32(const uint8_t *image, size_t image_size)
{
	uint32_t lo = 1u, hi = 0u;

	for (size_t i = 20u; i < image_size; i++) {
		lo = (lo + image[i]) % 65521u;
		hi = (hi + lo) % 65521u;
	}
	return (hi << 16) | lo;
}

static uint32_t
nba_rd_le32(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int
nba_parse_nonneg_i32(const char *s, size_t len, int32_t *out)
{
	if (len == 0u || len > 9u) {
		return 0;
	}
	int64_t acc = 0;
	for (size_t i = 0; i < len; i++) {
		if (s[i] < '0' || s[i] > '9') {
			return 0;
		}
		acc = acc * 10 + (s[i] - '0');
	}
	if (acc > 0x7fffffffLL) {
		return 0;
	}
	*out = (int32_t)acc;
	return 1;
}

/* True if cmdline contains exact whitespace-delimited token `tok` (e.g. "boot_defaults=0"). */
static int
nba_cmdline_has_token(const char *cmdline, const char *tok, size_t tok_len)
{
	if (cmdline == NULL || tok == NULL || tok_len == 0u) {
		return 0;
	}
	const char *p = cmdline;
	while (*p != '\0') {
		while (*p != '\0' && nba_is_space(*p)) {
			p++;
		}
		const char *start = p;
		while (*p != '\0' && !nba_is_space(*p)) {
			p++;
		}
		if ((size_t)(p - start) == tok_len && nba_mem_eq(start, tok, tok_len)) {
			return 1;
		}
	}
	return 0;
}

/*
 * Locate `annibale-boot-args=` (or Apple default GUID-prefixed equivalent) inside the
 * verified CHRP NVRAM bank's `common` partition. Returns pointer into `image` and sets
 * `*val_len`, or NULL if absent / invalid bank.
 */
static const char *
nvram_find_annibale_bootargs(const uint8_t *image, size_t image_size, size_t *val_len)
{
	static const char plain_key[] = "annibale-boot-args=";
	static const char guid_key[] = "7C436110-AB2A-4BBB-A880-FE41995C9F82:annibale-boot-args=";

	if (val_len != NULL) {
		*val_len = 0u;
	}
	if (image == NULL || image_size < 0x30u) {
		return NULL;
	}
	if (image[0] != 0x5au || !nba_mem_eq(image + 4, "nvram\0", 6u) ||
	    image[1] != nba_chrp_sum(image)) {
		return NULL;
	}
	uint32_t hdr_blocks = (uint32_t)image[2] | ((uint32_t)image[3] << 8);
	size_t off = (size_t)hdr_blocks * 16u;
	if (off < 0x20u || off >= image_size) {
		return NULL;
	}
	if (nba_rd_le32(image + 16) != nba_adler32(image, image_size)) {
		return NULL;
	}

	while (off + 16u <= image_size) {
		const uint8_t *p = image + off;
		uint32_t blocks = (uint32_t)p[2] | ((uint32_t)p[3] << 8);
		size_t pbytes = (size_t)blocks * 16u;
		if (pbytes < 16u || off + pbytes > image_size) {
			break;
		}
		if (p[1] != nba_chrp_sum(p)) {
			break;
		}
		if (p[0] == 0x70u && nba_mem_eq(p + 4, "common\0", 7u)) {
			size_t cur = off + 16u;
			size_t end = off + pbytes;
			while (cur < end && image[cur] != 0u) {
				size_t nul = cur;
				while (nul < end && image[nul] != 0u) {
					nul++;
				}
				if (nul >= end) {
					break;
				}
				size_t elen = nul - cur;
				const char *entry = (const char *)(image + cur);
				if (elen >= sizeof(plain_key) - 1u &&
				    nba_mem_eq(entry, plain_key, sizeof(plain_key) - 1u)) {
					if (val_len != NULL) {
						*val_len = elen - (sizeof(plain_key) - 1u);
					}
					return entry + (sizeof(plain_key) - 1u);
				}
				if (elen >= sizeof(guid_key) - 1u &&
				    nba_mem_eq(entry, guid_key, sizeof(guid_key) - 1u)) {
					if (val_len != NULL) {
						*val_len = elen - (sizeof(guid_key) - 1u);
					}
					return entry + (sizeof(guid_key) - 1u);
				}
				cur = nul + 1u;
			}
		}
		off += pbytes;
	}
	return NULL;
}

static size_t
nba_fmt_nonneg_i32(int32_t val, char *buf)
{
	char rev[12];
	size_t r = 0u;
	uint32_t u = (uint32_t)val;

	if (u == 0u) {
		buf[0] = '0';
		return 1u;
	}
	while (u > 0u) {
		rev[r++] = (char)('0' + (u % 10u));
		u /= 10u;
	}
	for (size_t i = 0u; i < r; i++) {
		buf[i] = rev[r - 1u - i];
	}
	return r;
}

/*
 * Sanitize raw `annibale-boot-args` value into `out` (NUL-terminated, at most
 * min(out_cap - 1, NBA_MAX_OUT_LEN) bytes). Returns output length in bytes.
 */
static size_t
nvram_sanitize_annibale_bootargs(const char *raw, size_t raw_len, char *out, size_t out_cap)
{
	uint8_t seen[NBA_RULE_COUNT];
	int32_t vals[NBA_RULE_COUNT];

	if (out == NULL || out_cap == 0u) {
		return 0u;
	}
	out[0] = '\0';
	if (raw == NULL || raw_len == 0u) {
		return 0u;
	}
	for (size_t i = 0u; i < NBA_RULE_COUNT; i++) {
		seen[i] = 0u;
		vals[i] = 0;
	}

	size_t pos = 0u;
	while (pos < raw_len) {
		while (pos < raw_len && nba_is_space(raw[pos])) {
			pos++;
		}
		size_t start = pos;
		while (pos < raw_len && !nba_is_space(raw[pos])) {
			pos++;
		}
		size_t tlen = pos - start;
		if (tlen < 3u) {
			continue;
		}
		size_t eq = 0u;
		while (eq < tlen && raw[start + eq] != '=') {
			eq++;
		}
		if (eq == 0u || eq + 1u >= tlen) {
			continue;
		}
		int32_t v = 0;
		if (!nba_parse_nonneg_i32(raw + start + eq + 1u, tlen - eq - 1u, &v)) {
			continue;
		}
		for (size_t r = 0u; r < NBA_RULE_COUNT; r++) {
			if (nba_rules[r].key_len == eq && nba_mem_eq(raw + start, nba_rules[r].key, eq)) {
				int ok = (v >= nba_rules[r].min_val && v <= nba_rules[r].max_val) ||
				    (nba_rules[r].zero_allowed && v == 0);
				if (ok) {
					seen[r] = 1u;
					vals[r] = v;
				}
				break;
			}
		}
	}

	size_t max_len = out_cap - 1u;
	if (max_len > NBA_MAX_OUT_LEN) {
		max_len = NBA_MAX_OUT_LEN;
	}
	size_t out_len = 0u;
	for (size_t r = 0u; r < NBA_RULE_COUNT; r++) {
		char num[12];
		if (!seen[r]) {
			continue;
		}
		size_t nlen = nba_fmt_nonneg_i32(vals[r], num);
		size_t need = (out_len > 0u ? 1u : 0u) + (size_t)nba_rules[r].key_len + 1u + nlen;
		if (out_len + need > max_len) {
			break;
		}
		if (out_len > 0u) {
			out[out_len++] = ' ';
		}
		for (size_t i = 0u; i < nba_rules[r].key_len; i++) {
			out[out_len++] = nba_rules[r].key[i];
		}
		out[out_len++] = '=';
		for (size_t i = 0u; i < nlen; i++) {
			out[out_len++] = num[i];
		}
	}
	out[out_len] = '\0';
	return out_len;
}

/*
 * Append allowlisted NVRAM boot-args to `cmdline` (current length `*cmdline_len`,
 * buffer capacity `cmdline_cap`). Skips completely when `cmdline` already names
 * `boot_defaults=0` or `annibale_nvram_args=0`, or when the bank has no valid tokens.
 * Never truncates mid-token. Returns the number of bytes appended (0 if none).
 */
static size_t
nvram_append_annibale_bootargs(const uint8_t *nvram_image, size_t image_size,
    char *cmdline, size_t *cmdline_len, size_t cmdline_cap)
{
	if (nvram_image == NULL || cmdline == NULL || cmdline_len == NULL || cmdline_cap == 0u) {
		return 0u;
	}
	if (*cmdline_len >= cmdline_cap) {
		return 0u;
	}
	cmdline[*cmdline_len] = '\0';
	if (nba_cmdline_has_token(cmdline, "boot_defaults=0", 15u) ||
	    nba_cmdline_has_token(cmdline, "annibale_nvram_args=0", 21u)) {
		return 0u;
	}
	size_t raw_len = 0u;
	const char *raw = nvram_find_annibale_bootargs(nvram_image, image_size, &raw_len);
	if (raw == NULL || raw_len == 0u) {
		return 0u;
	}
	char clean[NBA_MAX_OUT_LEN + 1u];
	size_t clean_len = nvram_sanitize_annibale_bootargs(raw, raw_len, clean, sizeof(clean));
	if (clean_len == 0u) {
		return 0u;
	}

	size_t appended = 0u;
	size_t cur = *cmdline_len;
	size_t p = 0u;
	while (p < clean_len) {
		while (p < clean_len && clean[p] == ' ') {
			p++;
		}
		size_t tstart = p;
		while (p < clean_len && clean[p] != ' ') {
			p++;
		}
		size_t tlen = p - tstart;
		if (tlen == 0u) {
			continue;
		}
		size_t need = (cur > 0u ? 1u : 0u) + tlen;
		if (cur + need >= cmdline_cap) {
			break;
		}
		if (cur > 0u) {
			cmdline[cur++] = ' ';
			appended++;
		}
		for (size_t i = 0u; i < tlen; i++) {
			cmdline[cur++] = clean[tstart + i];
			appended++;
		}
	}
	cmdline[cur] = '\0';
	*cmdline_len = cur;
	return appended;
}

#endif /* _LOADER_04B_NVRAM_BOOTARGS_INC */
