/*
 * Pure rendering for the performance overlay.  This file has no kernel
 * dependencies so the host test can compile it directly.
 */

#include <stdint.h>
#include <string.h>
#include "MiniFramebufferOverlay.h"

#define FB_OVERLAY_RENDER_WIDTH   FB_OVERLAY_WIDTH
#define FB_OVERLAY_RENDER_HEIGHT  FB_OVERLAY_HEIGHT
#define FB_OVERLAY_RENDER_COMPACT_HEIGHT FB_OVERLAY_COMPACT_HEIGHT
#define FB_OVERLAY_RENDER_FRAMES  FB_OVERLAY_FRAMES

struct fb_overlay_render_input {
	uint32_t items;
	uint32_t fps_x100;
	uint32_t refresh_hz;
	uint32_t p95_us;
	uint32_t p99_us;
	uint32_t jank_1s;
	uint32_t ca_us;
	uint32_t fb_us;
	uint32_t budget_us;
	uint32_t cpu_pct;
	uint32_t gpu_pct;
	uint32_t mem_pct;
	uint32_t cpu0_mhz;
	uint32_t cpu1_mhz;
	uint32_t gpu_mhz;
	uint32_t mem_used_mb;
	uint32_t mem_total_mb;
	int32_t cpu_c;
	int32_t gpu_c;
	int32_t battery_c;
	uint32_t cpu_cap_mask;
	bool cpu1_parked;
	struct fb_overlay_power_view power;
	struct fb_overlay_sleep_view sleep;
	uint32_t chart_fps_x100[FB_OVERLAY_RENDER_FRAMES];
	uint32_t chart_count;
	struct fb_usage_snapshot usage;
};

#include "MiniFramebufferOverlayLayout.inc"

static inline uint32_t
fb_overlay_premultiply(uint32_t rgb, uint32_t alpha)
{
	uint32_t r = ((rgb >> 16) & 0xff) * alpha;
	uint32_t g = ((rgb >> 8) & 0xff) * alpha;
	uint32_t b = (rgb & 0xff) * alpha;

	return (alpha << 24) | (((r + 127) / 255) << 16) |
	    (((g + 127) / 255) << 8) | ((b + 127) / 255);
}

static void
fb_overlay_put(uint32_t *out, uint32_t width, uint32_t height, int32_t x, int32_t y, uint32_t pixel)
{
	if (x >= 0 && y >= 0 && x < (int32_t)width && y < (int32_t)height) {
		uint32_t index = (uint32_t)y * width + (uint32_t)x;
		out[index] = fb_pixel_src_over(out[index], pixel);
	}
}

static void
fb_overlay_fill_rect(uint32_t *out, uint32_t width, uint32_t height,
    int32_t x, int32_t y, int32_t w, int32_t h, uint32_t pixel)
{
	int32_t xx, yy;

	for (yy = y; yy < y + h; yy++) {
		for (xx = x; xx < x + w; xx++) {
			fb_overlay_put(out, width, height, xx, yy, pixel);
		}
	}
}

static bool
fb_overlay_inside_round(int32_t x, int32_t y, int32_t w, int32_t h, int32_t radius)
{
	int32_t cx, cy, dx, dy;

	if (x < 0 || y < 0 || x >= w || y >= h) {
		return false;
	}
	if ((x >= radius && x < w - radius) || (y >= radius && y < h - radius)) {
		return true;
	}
	cx = x < radius ? radius - 1 : w - radius;
	cy = y < radius ? radius - 1 : h - radius;
	dx = x - cx;
	dy = y - cy;
	return dx * dx + dy * dy <= radius * radius;
}

static void
fb_overlay_fill_round(uint32_t *out, uint32_t width, uint32_t height,
    int32_t x0, int32_t y0, int32_t w, int32_t h, int32_t radius, uint32_t pixel)
{
	int32_t x, y;

	for (y = 0; y < h; y++) {
		for (x = 0; x < w; x++) {
			if (fb_overlay_inside_round(x, y, w, h, radius)) {
				fb_overlay_put(out, width, height, x0 + x, y0 + y, pixel);
			}
		}
	}
}

/* A compact five-by-seven font; lowercase input is folded to uppercase. */
static const char *fb_overlay_glyph_0[] = { "01110", "10001", "10011", "10101", "11001", "10001", "01110" };
static const char *fb_overlay_glyph_1[] = { "00100", "01100", "00100", "00100", "00100", "00100", "01110" };
static const char *fb_overlay_glyph_2[] = { "01110", "10001", "00001", "00010", "00100", "01000", "11111" };
static const char *fb_overlay_glyph_3[] = { "11110", "00001", "00001", "01110", "00001", "00001", "11110" };
static const char *fb_overlay_glyph_4[] = { "00010", "00110", "01010", "10010", "11111", "00010", "00010" };
static const char *fb_overlay_glyph_5[] = { "11111", "10000", "10000", "11110", "00001", "00001", "11110" };
static const char *fb_overlay_glyph_6[] = { "01110", "10000", "10000", "11110", "10001", "10001", "01110" };
static const char *fb_overlay_glyph_7[] = { "11111", "00001", "00010", "00100", "01000", "01000", "01000" };
static const char *fb_overlay_glyph_8[] = { "01110", "10001", "10001", "01110", "10001", "10001", "01110" };
static const char *fb_overlay_glyph_9[] = { "01110", "10001", "10001", "01111", "00001", "00001", "01110" };
static const char *fb_overlay_glyph_A[] = { "01110", "10001", "10001", "11111", "10001", "10001", "10001" };
static const char *fb_overlay_glyph_B[] = { "11110", "10001", "10001", "11110", "10001", "10001", "11110" };
static const char *fb_overlay_glyph_C[] = { "01110", "10001", "10000", "10000", "10000", "10001", "01110" };
static const char *fb_overlay_glyph_D[] = { "11110", "10001", "10001", "10001", "10001", "10001", "11110" };
static const char *fb_overlay_glyph_E[] = { "11111", "10000", "10000", "11110", "10000", "10000", "11111" };
static const char *fb_overlay_glyph_F[] = { "11111", "10000", "10000", "11110", "10000", "10000", "10000" };
static const char *fb_overlay_glyph_G[] = { "01110", "10001", "10000", "10111", "10001", "10001", "01111" };
static const char *fb_overlay_glyph_H[] = { "10001", "10001", "10001", "11111", "10001", "10001", "10001" };
static const char *fb_overlay_glyph_I[] = { "01110", "00100", "00100", "00100", "00100", "00100", "01110" };
static const char *fb_overlay_glyph_J[] = { "00111", "00010", "00010", "00010", "10010", "10010", "01100" };
static const char *fb_overlay_glyph_K[] = { "10001", "10010", "10100", "11000", "10100", "10010", "10001" };
static const char *fb_overlay_glyph_L[] = { "10000", "10000", "10000", "10000", "10000", "10000", "11111" };
static const char *fb_overlay_glyph_M[] = { "10001", "11011", "10101", "10101", "10001", "10001", "10001" };
static const char *fb_overlay_glyph_N[] = { "10001", "11001", "10101", "10011", "10001", "10001", "10001" };
static const char *fb_overlay_glyph_O[] = { "01110", "10001", "10001", "10001", "10001", "10001", "01110" };
static const char *fb_overlay_glyph_P[] = { "11110", "10001", "10001", "11110", "10000", "10000", "10000" };
static const char *fb_overlay_glyph_Q[] = { "01110", "10001", "10001", "10001", "10101", "10010", "01101" };
static const char *fb_overlay_glyph_R[] = { "11110", "10001", "10001", "11110", "10100", "10010", "10001" };
static const char *fb_overlay_glyph_S[] = { "01111", "10000", "10000", "01110", "00001", "00001", "11110" };
static const char *fb_overlay_glyph_T[] = { "11111", "00100", "00100", "00100", "00100", "00100", "00100" };
static const char *fb_overlay_glyph_U[] = { "10001", "10001", "10001", "10001", "10001", "10001", "01110" };
static const char *fb_overlay_glyph_V[] = { "10001", "10001", "10001", "10001", "01010", "01010", "00100" };
static const char *fb_overlay_glyph_W[] = { "10001", "10001", "10001", "10101", "10101", "11011", "10001" };
static const char *fb_overlay_glyph_X[] = { "10001", "10001", "01010", "00100", "01010", "10001", "10001" };
static const char *fb_overlay_glyph_Y[] = { "10001", "10001", "01010", "00100", "00100", "00100", "00100" };
static const char *fb_overlay_glyph_percent[] = { "11001", "11010", "00010", "00100", "01000", "01011", "10011" };
static const char *fb_overlay_glyph_dot[] = { "00000", "00000", "00000", "00000", "00000", "01100", "01100" };
static const char *fb_overlay_glyph_plus[] = { "00000", "00100", "00100", "11111", "00100", "00100", "00000" };
static const char *fb_overlay_glyph_minus[] = { "00000", "00000", "00000", "11111", "00000", "00000", "00000" };
static const char *fb_overlay_glyph_slash[] = { "00001", "00010", "00010", "00100", "01000", "01000", "10000" };
static const char *fb_overlay_glyph_colon[] = { "00000", "00100", "00100", "00000", "00100", "00100", "00000" };

struct fb_overlay_glyph_entry {
	char character;
	const char **rows;
};

static const struct fb_overlay_glyph_entry fb_overlay_glyphs[] = {
	{ '0', fb_overlay_glyph_0 }, { '1', fb_overlay_glyph_1 },
	{ '2', fb_overlay_glyph_2 }, { '3', fb_overlay_glyph_3 },
	{ '4', fb_overlay_glyph_4 }, { '5', fb_overlay_glyph_5 },
	{ '6', fb_overlay_glyph_6 }, { '7', fb_overlay_glyph_7 },
	{ '8', fb_overlay_glyph_8 }, { '9', fb_overlay_glyph_9 },
	{ 'A', fb_overlay_glyph_A }, { 'B', fb_overlay_glyph_B },
	{ 'C', fb_overlay_glyph_C }, { 'D', fb_overlay_glyph_D },
	{ 'E', fb_overlay_glyph_E }, { 'F', fb_overlay_glyph_F },
	{ 'G', fb_overlay_glyph_G }, { 'H', fb_overlay_glyph_H },
	{ 'I', fb_overlay_glyph_I }, { 'J', fb_overlay_glyph_J },
	{ 'K', fb_overlay_glyph_K },
	{ 'L', fb_overlay_glyph_L }, { 'M', fb_overlay_glyph_M },
	{ 'N', fb_overlay_glyph_N }, { 'O', fb_overlay_glyph_O },
	{ 'P', fb_overlay_glyph_P }, { 'Q', fb_overlay_glyph_Q },
	{ 'R', fb_overlay_glyph_R }, { 'S', fb_overlay_glyph_S },
	{ 'T', fb_overlay_glyph_T }, { 'U', fb_overlay_glyph_U },
	{ 'V', fb_overlay_glyph_V }, { 'W', fb_overlay_glyph_W },
	{ 'X', fb_overlay_glyph_X }, { '%', fb_overlay_glyph_percent },
	{ '.', fb_overlay_glyph_dot }, { '+', fb_overlay_glyph_plus },
	{ '-', fb_overlay_glyph_minus }, { '/', fb_overlay_glyph_slash },
	{ ':', fb_overlay_glyph_colon }, { 'Y', fb_overlay_glyph_Y },
};

static const char **
fb_overlay_glyph(char character)
{
	uint32_t index;

	if (character >= 'a' && character <= 'z') {
		character = (char)(character - 'a' + 'A');
	}
	for (index = 0; index < sizeof(fb_overlay_glyphs) / sizeof(fb_overlay_glyphs[0]); index++) {
		if (fb_overlay_glyphs[index].character == character) {
			return fb_overlay_glyphs[index].rows;
		}
	}
	return NULL;
}

static void
fb_overlay_text(uint32_t *out, uint32_t width, uint32_t height,
    int32_t x, int32_t y, uint32_t scale, const char *text, uint32_t rgb, uint32_t alpha)
{
	uint32_t pixel = fb_overlay_premultiply(rgb, alpha);
	int32_t cursor = x;

	while (*text != '\0') {
		const char **rows = fb_overlay_glyph(*text);
		uint32_t row, column;

		if (rows != NULL) {
			for (row = 0; row < 7; row++) {
				for (column = 0; column < 5; column++) {
					if (rows[row][column] == '1') {
						fb_overlay_fill_rect(out, width, height,
						    cursor + (int32_t)(column * scale), y + (int32_t)(row * scale),
						    (int32_t)scale, (int32_t)scale, pixel);
					}
				}
			}
		}
		cursor += (int32_t)(6 * scale);
		text++;
	}
}

static uint32_t
fb_overlay_load_rgb(uint32_t percent)
{
	if (percent >= 90) {
		return 0xff6b5f;
	}
	if (percent >= 70) {
		return 0xffb84d;
	}
	return 0x76e39b;
}

static uint32_t
fb_overlay_fps_rgb(uint32_t fps_x100)
{
	if (fps_x100 < 4500) {
		return 0xff6b5f;
	}
	if (fps_x100 < 8500) {
		return 0xffc95c;
	}
	return 0x76e39b;
}

static uint32_t
fb_overlay_time_rgb(uint32_t microseconds, uint32_t budget_us)
{
	if (budget_us == 0) {
		budget_us = FB_OVERLAY_DEFAULT_BUDGET_US;
	}
	if (microseconds > budget_us * 2) {
		return 0xff6b5f;
	}
	if (microseconds > budget_us) {
		return 0xffc95c;
	}
	return 0x76e39b;
}

static void
fb_overlay_format_ms(char *text, size_t size, uint32_t microseconds)
{
	if (microseconds == 0) {
		snprintf(text, size, "--");
		return;
	}
	uint32_t tenths = (microseconds + 50u) / 100u;
	if (tenths < 1000u) {
		snprintf(text, size, "%u.%u", tenths / 10u, tenths % 10u);
	} else {
		uint32_t ms = (microseconds + 500u) / 1000u;
		if (ms > 999u) {
			ms = 999u;
		}
		snprintf(text, size, "%u", ms);
	}
}

static void
fb_overlay_format_freq(char *text, size_t size, uint32_t mhz)
{
	if (mhz == 0) {
		snprintf(text, size, "--");
	} else if (mhz >= 1000) {
		snprintf(text, size, "%u.%uG", mhz / 1000, (mhz % 1000) / 100);
	} else {
		snprintf(text, size, "%uM", mhz);
	}
}

static void
fb_overlay_format_temp(char *text, size_t size, int32_t celsius, bool with_unit)
{
	if (celsius <= -1000) {
		snprintf(text, size, with_unit ? "--C" : "--");
	} else {
		snprintf(text, size, with_unit ? "%dC" : "%d", celsius);
	}
}

static uint32_t
fb_overlay_temp_rgb(int32_t celsius, int32_t warn_c, int32_t hot_c)
{
	if (celsius <= -1000) {
		return 0x8da0b5;
	}
	if (celsius >= hot_c) {
		return 0xff6b5f;
	}
	if (celsius >= warn_c) {
		return 0xffc95c;
	}
	return 0xaebdcd;
}

static uint32_t
fb_overlay_discharge_rgb(int32_t batt_mw)
{
	int64_t draw = batt_mw < 0 ? -(int64_t)batt_mw : 0;

	if (draw > 5500) {
		return 0xff6b5f;
	}
	if (draw > 2500) {
		return 0xffc95c;
	}
	return 0x76e39b;
}

static void
fb_overlay_format_watts(char *text, size_t size, int32_t mw, bool force_plus)
{
	int64_t abs_mw = mw < 0 ? -(int64_t)mw : (int64_t)mw;
	uint32_t tenths = (uint32_t)((abs_mw + 50LL) / 100LL);

	if (tenths == 0u) {
		snprintf(text, size, "0.0W");
		return;
	}
	const char *sign = mw < 0 ? "-" : (force_plus ? "+" : "");
	if (tenths >= 1000u) {
		uint32_t whole = (uint32_t)((abs_mw + 500LL) / 1000LL);
		if (whole > 999u) {
			whole = 999u;
		}
		snprintf(text, size, "%s%uW", sign, whole);
	} else {
		snprintf(text, size, "%s%u.%uW", sign, tenths / 10u, tenths % 10u);
	}
}

static const char *
fb_overlay_xm_type_name(int8_t xm_type)
{
	switch (xm_type) {
	case 1:  return "SDP";
	case 2:  return "CDP";
	case 3:  return "DCP";
	case 5:  return "QC2";
	case 6:
	case 7:  return "QC3";
	case 8:  return "Q3P";
	case 9:  return "TPC";
	case 10: return "PD";
	case 11: return "PDV";
	case 12: return "PPS";
	case 14: return "ACA";
	case 15: return "OCP";
	default: return "USB";
	}
}

static void
fb_overlay_format_ext_right(const struct fb_overlay_power_view *p, char *right, size_t rsz)
{
	const char *tname = fb_overlay_xm_type_name(p->xm_type);
	char wbuf[12];

	if (p->in_valid) {
		fb_overlay_format_watts(wbuf, sizeof(wbuf), (int32_t)p->in_mw, false);
		if (p->vbus_valid && p->vbus_mv > 0) {
			uint32_t volts = (uint32_t)((p->vbus_mv + 500) / 1000);
			if (volts < 1u) {
				volts = 1u;
			} else if (volts > 99u) {
				volts = 99u;
			}
			snprintf(right, rsz, "IN%s %s %uV", wbuf, tname, volts);
		} else {
			snprintf(right, rsz, "IN%s %s", wbuf, tname);
		}
	} else if (p->vbus_valid && p->vbus_mv > 0) {
		uint32_t vt = (uint32_t)((p->vbus_mv + 50) / 100);
		snprintf(right, rsz, "%s %u.%uV", tname, vt / 10u, vt % 10u);
	} else {
		snprintf(right, rsz, "%s", tname);
	}
}

static void
fb_overlay_format_bat_right(const struct fb_overlay_power_view *p, char *right, size_t rsz)
{
	if (p->vbat_mv <= 0) {
		snprintf(right, rsz, "--");
		return;
	}
	uint32_t vh = (uint32_t)((p->vbat_mv + 5) / 10);
	int32_t ma = p->ibat_ma <= 0 ? p->ibat_ma : 0;

	if (ma < -9999) {
		ma = -9999;
	}
	snprintf(right, rsz, "%dMA %u.%02uV", ma, vh / 100u, vh % 100u);
}

static void
fb_overlay_format_power_strip(const struct fb_overlay_power_view *p,
    char *left, size_t lsz, uint32_t *left_rgb,
    char *mid, size_t msz, uint32_t *mid_rgb,
    char *right, size_t rsz, uint32_t *right_rgb)
{
	char soc[8];

	if (p->soc_pct >= 0 && p->soc_pct <= 100) {
		snprintf(soc, sizeof(soc), "%d%%", p->soc_pct);
	} else {
		snprintf(soc, sizeof(soc), "--");
	}
	snprintf(mid, msz, "--");
	*mid_rgb = 0x8da0b5;
	snprintf(right, rsz, "--");
	*right_rgb = 0x8da0b5;

	switch (p->mode) {
	case FB_OVERLAY_PWR_BAT:
		snprintf(left, lsz, "BAT %s", soc);
		*left_rgb = 0xdce6f2;
		if (p->show_batt_w) {
			fb_overlay_format_watts(mid, msz, p->batt_mw, false);
			*mid_rgb = fb_overlay_discharge_rgb(p->batt_mw);
		}
		fb_overlay_format_bat_right(p, right, rsz);
		*right_rgb = 0xaebdcd;
		break;
	case FB_OVERLAY_PWR_NOCHG:
		snprintf(left, lsz, "NOCG %s", soc);
		*left_rgb = 0x6fd3ff;
		if (p->show_batt_w) {
			fb_overlay_format_watts(mid, msz, p->batt_mw, false);
			*mid_rgb = fb_overlay_discharge_rgb(p->batt_mw);
		}
		fb_overlay_format_bat_right(p, right, rsz);
		*right_rgb = 0xaebdcd;
		break;
	case FB_OVERLAY_PWR_NOCHG_WAIT:
		snprintf(left, lsz, "NOCG %s", soc);
		*left_rgb = 0xffc95c;
		snprintf(right, rsz, "WAIT SUSP");
		*right_rgb = 0xffc95c;
		break;
	case FB_OVERLAY_PWR_CHG:
		snprintf(left, lsz, "%s %s", p->cp_active ? "CP" : "CHG", soc);
		*left_rgb = p->cp_active ? 0x6fd3ff : 0x76e39b;
		if (p->show_batt_w) {
			fb_overlay_format_watts(mid, msz, p->batt_mw, true);
			*mid_rgb = 0x76e39b;
		}
		fb_overlay_format_ext_right(p, right, rsz);
		*right_rgb = p->in_valid ? 0xdce6f2 : 0xaebdcd;
		break;
	case FB_OVERLAY_PWR_LOW:
		snprintf(left, lsz, "LOW %s", soc);
		*left_rgb = 0xffc95c;
		fb_overlay_format_ext_right(p, right, rsz);
		*right_rgb = 0xffc95c;
		break;
	case FB_OVERLAY_PWR_FULL:
		snprintf(left, lsz, "FULL %s", soc);
		*left_rgb = 0x76e39b;
		fb_overlay_format_ext_right(p, right, rsz);
		*right_rgb = 0xaebdcd;
		break;
	case FB_OVERLAY_PWR_HOLD:
		snprintf(left, lsz, "HOLD %s", soc);
		*left_rgb = 0xffc95c;
		fb_overlay_format_ext_right(p, right, rsz);
		*right_rgb = 0xaebdcd;
		break;
	case FB_OVERLAY_PWR_FAULT_ISOL:
		snprintf(left, lsz, "FLT %s", soc);
		*left_rgb = 0xff6b5f;
		if (p->show_batt_w) {
			fb_overlay_format_watts(mid, msz, p->batt_mw, false);
			*mid_rgb = fb_overlay_discharge_rgb(p->batt_mw);
		}
		if (p->vbat_mv > 0) {
			uint32_t vh = (uint32_t)((p->vbat_mv + 5) / 10);
			snprintf(right, rsz, "ISOL %u.%02uV", vh / 100u, vh % 100u);
		} else {
			snprintf(right, rsz, "ISOLATED");
		}
		*right_rgb = 0xff6b5f;
		break;
	case FB_OVERLAY_PWR_FAULT:
		snprintf(left, lsz, "FLT %s", soc);
		*left_rgb = 0xff6b5f;
		*mid_rgb = 0xff6b5f;
		snprintf(right, rsz, "CHG FAULT");
		*right_rgb = 0xff6b5f;
		break;
	default:
		snprintf(left, lsz, "PWR --");
		*left_rgb = 0x8da0b5;
		break;
	}
}

static void
fb_overlay_format_mem(char *text, size_t size, uint32_t used_mb, uint32_t total_mb)
{
	uint32_t used_d10 = (used_mb * 10u + 512u) / 1024u;

	if (total_mb == 0u) {
		snprintf(text, size, "%u.%uG", used_d10 / 10u, used_d10 % 10u);
		return;
	}
	uint32_t total_d10 = (total_mb * 10u + 512u) / 1024u;
	if (used_d10 < 100u) {
		snprintf(text, size, "%u.%u/%u.%uG",
		    used_d10 / 10u, used_d10 % 10u, total_d10 / 10u, total_d10 % 10u);
	} else {
		uint32_t total_g = (total_mb + 512u) / 1024u;
		snprintf(text, size, "%u.%u/%uG", used_d10 / 10u, used_d10 % 10u, total_g);
	}
}

static void
fb_overlay_bar(uint32_t *out, uint32_t width, uint32_t height,
    int32_t x, int32_t y, int32_t w, uint32_t percent)
{
	uint32_t fill;

	if (percent > 100) {
		percent = 100;
	}
	fb_overlay_fill_round(out, width, height, x, y, w, 8, 4,
	    fb_overlay_premultiply(0x526070, 105));
	fill = (uint32_t)((w * (int32_t)percent) / 100);
	if (fill != 0) {
		fb_overlay_fill_round(out, width, height, x, y, (int32_t)fill, 8, 4,
		    fb_overlay_premultiply(fb_overlay_load_rgb(percent), 235));
	}
}

static void
fb_overlay_render_chart(uint32_t *out, uint32_t width, uint32_t height,
    const struct fb_overlay_render_input *input, int32_t x, int32_t y, int32_t w, int32_t h)
{
	uint32_t count = input->chart_count;
	uint32_t max_fps = (input->refresh_hz != 0 ? input->refresh_hz : FB_OVERLAY_DEFAULT_HZ) * 100u;
	uint32_t index;

	fb_overlay_fill_round(out, width, height, x, y, w, h, 6,
	    fb_overlay_premultiply(0x26313f, 125));
	/* Reference lines at 30, 60 and 90 fps across the 0..refresh_hz range. */
	for (index = 0; index < 3; index++) {
		uint32_t ref_fps = (index + 1u) * 3000u;
		if (ref_fps >= max_fps) {
			continue;
		}
		int32_t gy = y + h - 3 - (int32_t)((ref_fps * (uint32_t)(h - 5)) / max_fps);
		int32_t dot;

		for (dot = x + 5; dot < x + w - 5; dot += 5) {
			fb_overlay_put(out, width, height, dot, gy,
			    fb_overlay_premultiply(0x9ba8ba, 70));
		}
	}
	if (count > FB_OVERLAY_RENDER_FRAMES) {
		count = FB_OVERLAY_RENDER_FRAMES;
	}
	if (count == 0) {
		return;
	}
	for (index = 0; index < count; index++) {
		uint32_t fps = input->chart_fps_x100[index];
		uint32_t inner_w = w - 12;
		uint32_t slot = index + FB_OVERLAY_RENDER_FRAMES - count;
		int32_t bx = x + 6 + (int32_t)(slot * inner_w / FB_OVERLAY_RENDER_FRAMES);
		int32_t step = (int32_t)(inner_w / FB_OVERLAY_RENDER_FRAMES);
		int32_t bar_w = step > 4 ? step - 3 : step - 1;
		uint32_t clamped = fps > max_fps ? max_fps : fps;
		int32_t bar_h = fps == 0 ? 1 : 2 + (int32_t)((clamped * (uint32_t)(h - 5)) / max_fps);

		if (bar_w < 1) {
			bar_w = 1;
		}
		fb_overlay_fill_rect(out, width, height,
		    bx, y + h - 2 - bar_h, bar_w, bar_h,
		    fb_overlay_premultiply(fps == 0 ? 0x526070 : fb_overlay_fps_rgb(fps), fps == 0 ? 140 : 245));
	}
}

static void
fb_overlay_format_duration(char *text, size_t size, uint32_t ms)
{
	uint32_t sec = (ms + 500u) / 1000u;

	if (sec < 60u) {
		snprintf(text, size, "%uS", sec);
	} else if (sec < 3600u) {
		snprintf(text, size, "%uM", (sec + 30u) / 60u);
	} else {
		uint32_t hr = (sec + 1800u) / 3600u;
		if (hr > 99u) {
			hr = 99u;
		}
		snprintf(text, size, "%uH", hr);
	}
}

static void
fb_overlay_format_sleep_tag(const struct fb_overlay_sleep_view *s, char *buf, size_t sz, uint32_t *rgb)
{
	char dur[8];

	if (!s->supported || !s->valid) {
		snprintf(buf, sz, "SLP --");
		*rgb = 0x8da0b5;
		return;
	}
	fb_overlay_format_duration(dur, sizeof(dur), s->last_dark_ms);
	const char *prefix = s->source == FB_OVERLAY_SLP_SRC_AOSD ? "AOSD" :
	    (s->source == FB_OVERLAY_SLP_SRC_SS3 ? "SS3" : "SLP");
	snprintf(buf, sz, "%s %u%% %s", prefix, (unsigned)s->pct, dur);
	if (s->pct >= 75u) {
		*rgb = 0x76e39b;
	} else if (s->pct >= 30u) {
		*rgb = 0xffc95c;
	} else {
		*rgb = 0xff6b5f;
	}
}

static void
fb_overlay_format_watts_plain(char *text, size_t size, int32_t mw, bool force_plus)
{
	int64_t abs_mw = mw < 0 ? -(int64_t)mw : (int64_t)mw;
	uint32_t tenths = (uint32_t)((abs_mw + 50LL) / 100LL);

	if (tenths == 0u) {
		snprintf(text, size, "0.0");
		return;
	}
	const char *sign = mw < 0 ? "-" : (force_plus ? "+" : "");
	if (tenths >= 1000u) {
		uint32_t whole = (uint32_t)((abs_mw + 500LL) / 1000LL);
		if (whole > 999u) {
			whole = 999u;
		}
		snprintf(text, size, "%s%u", sign, whole);
	} else {
		snprintf(text, size, "%s%u.%u", sign, tenths / 10u, tenths % 10u);
	}
}

static void
fb_overlay_format_compact_power(const struct fb_overlay_power_view *p, char *mid, size_t msz, uint32_t *mid_rgb)
{
	char soc[8], wb[12], wi[12];

	if (p->soc_pct >= 0 && p->soc_pct <= 100) {
		snprintf(soc, sizeof(soc), "%d%%", p->soc_pct);
	} else {
		snprintf(soc, sizeof(soc), "--");
	}
	*mid_rgb = 0x8da0b5;

	switch (p->mode) {
	case FB_OVERLAY_PWR_BAT:
		if (p->show_batt_w) {
			fb_overlay_format_watts(wb, sizeof(wb), p->batt_mw, false);
			snprintf(mid, msz, "%s %s", wb, soc);
			*mid_rgb = fb_overlay_discharge_rgb(p->batt_mw);
		} else {
			snprintf(mid, msz, "BAT %s", soc);
			*mid_rgb = 0xdce6f2;
		}
		break;
	case FB_OVERLAY_PWR_NOCHG:
		if (p->show_batt_w) {
			fb_overlay_format_watts(wb, sizeof(wb), p->batt_mw, false);
			snprintf(mid, msz, "NC %s %s", wb, soc);
			*mid_rgb = 0x6fd3ff;
		} else {
			snprintf(mid, msz, "NC %s", soc);
			*mid_rgb = 0x6fd3ff;
		}
		break;
	case FB_OVERLAY_PWR_NOCHG_WAIT:
		snprintf(mid, msz, "NC WAIT %s", soc);
		*mid_rgb = 0xffc95c;
		break;
	case FB_OVERLAY_PWR_CHG:
		if (p->cp_active) {
			*mid_rgb = 0x6fd3ff;
			if (p->show_batt_w && p->in_valid) {
				uint32_t bw = p->batt_mw > 0 ? (uint32_t)(((int64_t)p->batt_mw + 500LL) / 1000LL) : 0u;
				uint32_t iw = (p->in_mw + 500u) / 1000u;
				if (bw > 999u) {
					bw = 999u;
				}
				if (iw > 999u) {
					iw = 999u;
				}
				snprintf(mid, msz, "CP +%u/%uW %s", bw, iw, soc);
			} else if (p->show_batt_w) {
				fb_overlay_format_watts(wb, sizeof(wb), p->batt_mw, true);
				snprintf(mid, msz, "CP %s %s", wb, soc);
			} else {
				snprintf(mid, msz, "CP %s", soc);
			}
		} else {
			*mid_rgb = 0x76e39b;
			if (p->show_batt_w && p->in_valid) {
				fb_overlay_format_watts_plain(wb, sizeof(wb), p->batt_mw, true);
				fb_overlay_format_watts(wi, sizeof(wi), (int32_t)p->in_mw, false);
				snprintf(mid, msz, "%s/%s %s", wb, wi, soc);
			} else if (p->show_batt_w) {
				fb_overlay_format_watts(wb, sizeof(wb), p->batt_mw, true);
				snprintf(mid, msz, "%s %s", wb, soc);
			} else if (p->in_valid) {
				fb_overlay_format_watts(wi, sizeof(wi), (int32_t)p->in_mw, false);
				snprintf(mid, msz, "IN%s %s", wi, soc);
			} else {
				snprintf(mid, msz, "CHG %s", soc);
			}
		}
		break;
	case FB_OVERLAY_PWR_LOW:
		*mid_rgb = 0xffc95c;
		if (p->in_valid) {
			fb_overlay_format_watts(wi, sizeof(wi), (int32_t)p->in_mw, false);
			snprintf(mid, msz, "LOW IN%s %s", wi, soc);
		} else {
			snprintf(mid, msz, "LOW %s", soc);
		}
		break;
	case FB_OVERLAY_PWR_FULL:
		*mid_rgb = 0x76e39b;
		if (p->in_valid) {
			fb_overlay_format_watts(wi, sizeof(wi), (int32_t)p->in_mw, false);
			snprintf(mid, msz, "FULL IN%s %s", wi, soc);
		} else {
			snprintf(mid, msz, "FULL %s", soc);
		}
		break;
	case FB_OVERLAY_PWR_HOLD:
		*mid_rgb = 0xffc95c;
		if (p->in_valid) {
			fb_overlay_format_watts(wi, sizeof(wi), (int32_t)p->in_mw, false);
			snprintf(mid, msz, "HOLD IN%s %s", wi, soc);
		} else {
			snprintf(mid, msz, "HOLD %s", soc);
		}
		break;
	case FB_OVERLAY_PWR_FAULT_ISOL:
		*mid_rgb = 0xff6b5f;
		if (p->show_batt_w) {
			fb_overlay_format_watts(wb, sizeof(wb), p->batt_mw, false);
			snprintf(mid, msz, "FLT %s %s", wb, soc);
		} else {
			snprintf(mid, msz, "FLT %s", soc);
		}
		break;
	case FB_OVERLAY_PWR_FAULT:
		*mid_rgb = 0xff6b5f;
		snprintf(mid, msz, "FLT CHG %s", soc);
		break;
	default:
		snprintf(mid, msz, "PWR --");
		break;
	}
}

static void
fb_overlay_render_card_bg(uint32_t *out, uint32_t width, uint32_t height, int32_t radius)
{
	const int32_t w = (int32_t)width, h = (int32_t)height, r = radius;
	const uint32_t base_px = fb_overlay_premultiply(0x060a12, 176);
	const uint32_t top_px = fb_pixel_src_over(base_px, fb_overlay_premultiply(0xffffff, 8));
	const uint32_t border_px = fb_overlay_premultiply(0x91a8bf, 105);

	memset(out, 0, width * height * sizeof(*out));
	for (int32_t y = 0; y < h; y++) {
		uint32_t *row = out + (uint32_t)y * width;
		uint32_t fill = y < h / 2 ? top_px : base_px;

		if (y >= r && y < h - r) {
			row[0] = border_px;
			for (int32_t x = 1; x < w - 1; x++) {
				row[x] = fill;
			}
			row[w - 1] = border_px;
			continue;
		}
		for (int32_t x = 0; x < w; x++) {
			if (x >= r && x < w - r) {
				row[x] = (y == 0 || y == h - 1) ? border_px : fill;
				continue;
			}
			if (!fb_overlay_inside_round(x, y, w, h, r)) {
				continue;
			}
			bool inner = x >= 1 && y >= 1 &&
			    fb_overlay_inside_round(x - 1, y - 1, w - 2, h - 2, r - 1);
			row[x] = inner ? fill : border_px;
		}
	}
}

static void
fb_overlay_render_temps(uint32_t *out, uint32_t width, uint32_t height,
    const struct fb_overlay_render_input *input, int32_t x, int32_t y)
{
	char cpu_t[8], gpu_t[8], bat_t[8];
	const char *prefix = input->cpu_cap_mask != 0u ? "CAP " : "TEMP ";
	uint32_t prefix_rgb = input->cpu_cap_mask != 0u ? 0xff6b5f : 0x8da0b5;
	int32_t cx = x;

	fb_overlay_format_temp(cpu_t, sizeof(cpu_t), input->cpu_c, false);
	fb_overlay_format_temp(gpu_t, sizeof(gpu_t), input->gpu_c, false);
	fb_overlay_format_temp(bat_t, sizeof(bat_t), input->battery_c, true);

	fb_overlay_text(out, width, height, cx, y, 2, prefix, prefix_rgb, 235);
	cx += (int32_t)(strlen(prefix) * 12u);
	fb_overlay_text(out, width, height, cx, y, 2, cpu_t,
	    fb_overlay_temp_rgb(input->cpu_c, 75, 90), 235);
	cx += (int32_t)(strlen(cpu_t) * 12u);
	fb_overlay_text(out, width, height, cx, y, 2, "/", 0x6f8296, 220);
	cx += 12;
	fb_overlay_text(out, width, height, cx, y, 2, gpu_t,
	    fb_overlay_temp_rgb(input->gpu_c, 70, 85), 235);
	cx += (int32_t)(strlen(gpu_t) * 12u);
	fb_overlay_text(out, width, height, cx, y, 2, "/", 0x6f8296, 220);
	cx += 12;
	fb_overlay_text(out, width, height, cx, y, 2, bat_t,
	    fb_overlay_temp_rgb(input->battery_c, 38, 42), 235);
}

static void
fb_overlay_render_compact_temps(uint32_t *out, uint32_t width, uint32_t height,
    const struct fb_overlay_render_input *input, int32_t right_edge, int32_t y)
{
	char cpu_t[8], gpu_t[8], bat_t[8];

	fb_overlay_format_temp(cpu_t, sizeof(cpu_t), input->cpu_c, false);
	fb_overlay_format_temp(bat_t, sizeof(bat_t), input->battery_c, true);
	if (input->cpu_cap_mask != 0u) {
		size_t chars = 4u + strlen(cpu_t) + 1u + strlen(bat_t);
		int32_t cx = right_edge - (int32_t)(chars * 12u);

		fb_overlay_text(out, width, height, cx, y, 2, "CAP ", 0xff6b5f, 240);
		cx += 48;
		fb_overlay_text(out, width, height, cx, y, 2, cpu_t,
		    fb_overlay_temp_rgb(input->cpu_c, 75, 90), 235);
		cx += (int32_t)(strlen(cpu_t) * 12u);
		fb_overlay_text(out, width, height, cx, y, 2, "/", 0x6f8296, 220);
		cx += 12;
		fb_overlay_text(out, width, height, cx, y, 2, bat_t,
		    fb_overlay_temp_rgb(input->battery_c, 38, 42), 235);
		return;
	}
	fb_overlay_format_temp(gpu_t, sizeof(gpu_t), input->gpu_c, false);
	size_t chars = strlen(cpu_t) + 1u + strlen(gpu_t) + 1u + strlen(bat_t);
	int32_t cx = right_edge - (int32_t)(chars * 12u);

	fb_overlay_text(out, width, height, cx, y, 2, cpu_t,
	    fb_overlay_temp_rgb(input->cpu_c, 75, 90), 235);
	cx += (int32_t)(strlen(cpu_t) * 12u);
	fb_overlay_text(out, width, height, cx, y, 2, "/", 0x6f8296, 220);
	cx += 12;
	fb_overlay_text(out, width, height, cx, y, 2, gpu_t,
	    fb_overlay_temp_rgb(input->gpu_c, 70, 85), 235);
	cx += (int32_t)(strlen(gpu_t) * 12u);
	fb_overlay_text(out, width, height, cx, y, 2, "/", 0x6f8296, 220);
	cx += 12;
	fb_overlay_text(out, width, height, cx, y, 2, bat_t,
	    fb_overlay_temp_rgb(input->battery_c, 38, 42), 235);
}

static void
fb_overlay_battery_watts(const struct fb_overlay_power_view *power, char *text, size_t size, uint32_t *rgb)
{
	char watts[12];
	if (!power->show_batt_w) {
		snprintf(text, size, "PWR --");
		*rgb = 0x8da0b5;
		return;
	}
	fb_overlay_format_watts(watts, sizeof(watts), power->batt_mw, true);
	snprintf(text, size, "PWR %s", watts);
	*rgb = fb_overlay_discharge_rgb(power->batt_mw);
}

static void
fb_overlay_render_compact(uint32_t *out, uint32_t width, uint32_t height,
    const struct fb_overlay_render_input *input)
{
	struct fb_overlay_strip strip = fb_overlay_strip_for(input->items);
	if (width != strip.width || height != strip.height) {
		return;
	}
	fb_overlay_render_card_bg(out, width, height, 12);
	for (uint32_t i = 0; i < strip.count; i++) {
		const struct fb_overlay_cell *cell = &strip.cells[i];
		char text[24];
		uint32_t rgb = 0x8da0b5;
		switch (cell->item) {
		case FB_OVERLAY_FPS:
			if (input->fps_x100 == 0u) {
				snprintf(text, sizeof(text), "--F");
			} else {
				snprintf(text, sizeof(text), "%uF", (input->fps_x100 + 50u) / 100u);
				rgb = fb_overlay_fps_rgb(input->fps_x100);
				if (!input->items && input->jank_1s) {
					rgb = input->jank_1s >= 3u ? 0xff6b5f : 0xffc95c;
				}
			}
			break;
		case FB_OVERLAY_TIMING: {
			char ms[12];
			uint32_t tail = input->p99_us ? input->p99_us : input->p95_us;
			fb_overlay_format_ms(ms, sizeof(ms), tail);
			snprintf(text, sizeof(text), "P99 %sMS J%u", ms, input->jank_1s > 99u ? 99u : input->jank_1s);
			rgb = fb_overlay_time_rgb(tail, input->budget_us);
			break;
		}
		case FB_OVERLAY_TEMP:
			fb_overlay_render_compact_temps(out, width, height, input, cell->x + cell->width, cell->y);
			continue;
		case FB_OVERLAY_CPU:
		case FB_OVERLAY_GPU:
		case FB_OVERLAY_MEMORY: {
			bool cpu = cell->item == FB_OVERLAY_CPU;
			bool gpu = cell->item == FB_OVERLAY_GPU;
			uint32_t pct = cpu ? input->cpu_pct : gpu ? input->gpu_pct : input->mem_pct;
			snprintf(text, sizeof(text), "%s %u%%", cpu ? "CPU" : gpu ? "GPU" : "MEM", pct);
			rgb = fb_overlay_load_rgb(pct);
			break;
		}
		case FB_OVERLAY_POWER:
			fb_overlay_battery_watts(&input->power, text, sizeof(text), &rgb);
			break;
		case FB_OVERLAY_CHARGE: {
			struct fb_overlay_power_view charge = input->power;
			charge.show_batt_w = false;
			charge.in_valid = false;
			fb_overlay_format_compact_power(&charge, text, sizeof(text), &rgb);
			if (charge.mode == FB_OVERLAY_PWR_UNAVAIL) {
				snprintf(text, sizeof(text), "BAT --");
			}
			break;
		}
		default:
			fb_overlay_format_compact_power(&input->power, text, sizeof(text), &rgb);
			break;
		}
		fb_overlay_text(out, width, height, cell->x, cell->y, 2, text, rgb, 245);
	}
}

static void
fb_overlay_render_loads(uint32_t *out, uint32_t width, uint32_t height,
    const struct fb_overlay_render_input *input, const struct fb_overlay_card *card, uint32_t items)
{
	static const char *const labels[] = { "CPU", "GPU", "MEM" };
	const uint32_t loads[] = { input->cpu_pct, input->gpu_pct, input->mem_pct };
	int32_t x = 18, y = card->load_y;
	int32_t step = ((int32_t)width - 14) / card->columns;
	for (unsigned i = 0; i < 3; i++) {
		if (!(items & (FB_OVERLAY_CPU << i))) {
			continue;
		}
		char line[16], detail[16];
		bool parked = false;
		snprintf(line, sizeof(line), "%s %u%%", labels[i], loads[i]);
		fb_overlay_text(out, width, height, x, y, 2, line, 0xdce6f2, 240);
		fb_overlay_bar(out, width, height, x, y + 20, step - 30, loads[i]);
		if (i == 0) {
			if (input->cpu0_mhz && input->cpu1_mhz && !input->cpu1_parked) {
				uint32_t c0 = (input->cpu0_mhz + 50u) / 100u;
				uint32_t c1 = (input->cpu1_mhz + 50u) / 100u;
				snprintf(detail, sizeof(detail), "%u.%u/%u.%uG", c0 / 10u, c0 % 10u, c1 / 10u, c1 % 10u);
			} else {
				parked = input->cpu0_mhz && input->cpu1_mhz && input->cpu1_parked;
				fb_overlay_format_freq(detail, sizeof(detail), parked || input->cpu0_mhz > input->cpu1_mhz ?
				    input->cpu0_mhz : input->cpu1_mhz);
			}
		} else if (i == 1) {
			fb_overlay_format_freq(detail, sizeof(detail), input->gpu_mhz);
		} else {
			fb_overlay_format_mem(detail, sizeof(detail), input->mem_used_mb, input->mem_total_mb);
		}
		fb_overlay_text(out, width, height, x, y + 34, 2, detail, 0xaebdcd, 225);
		if (parked) {
			fb_overlay_text(out, width, height, x + (int32_t)(strlen(detail) * 12u), y + 34, 2, "/P", 0x7c8fa3, 215);
		}
		x += step;
	}
}

static void
fb_overlay_render(uint32_t *out, uint32_t width, uint32_t height,
    const struct fb_overlay_render_input *input)
{
	uint32_t items = input->items ? input->items : FB_OVERLAY_ALL;
	struct fb_overlay_card card = fb_overlay_card_for(items);
	bool fps = (items & FB_OVERLAY_FPS) != 0;
	bool power = (items & FB_OVERLAY_POWER) != 0;
	bool charge = (items & FB_OVERLAY_CHARGE) != 0;
	if (width != card.width || height != card.height) {
		return;
	}
	fb_overlay_render_card_bg(out, width, height, 16);
	if (fps) {
		char fps_text[12], hz_text[12];
		uint32_t hz = input->refresh_hz ? input->refresh_hz : FB_OVERLAY_DEFAULT_HZ;
		if (!input->fps_x100) {
			snprintf(fps_text, sizeof(fps_text), "--");
		} else {
			snprintf(fps_text, sizeof(fps_text), "%u", (input->fps_x100 + 50u) / 100u);
		}
		fb_overlay_text(out, width, height, 18, 9, 2, "FPS", 0x8da0b5, 235);
		fb_overlay_text(out, width, height, 18, 27, 5, fps_text, 0xf4f8fc, 255);
		snprintf(hz_text, sizeof(hz_text), "/%u", hz);
		int32_t hz_x = 24 + (int32_t)(strlen(fps_text) * 30u);
		fb_overlay_text(out, width, height, hz_x > 118 ? 118 : hz_x, 41, 3, hz_text, 0x8da0b5, 225);
		fb_overlay_render_chart(out, width, height, input, 238, power ? 26 : 9, 184, power ? 33 : 50);
	}
	if (items & FB_OVERLAY_TIMING) {
		char p99[12], ca[12], fb[12], text[24];
		uint32_t budget = input->budget_us ? input->budget_us : FB_OVERLAY_DEFAULT_BUDGET_US;
		uint32_t tail = input->p99_us ? input->p99_us : input->p95_us;
		fb_overlay_format_ms(p99, sizeof(p99), tail);
		snprintf(text, sizeof(text), "P99 %sMS", p99);
		fb_overlay_text(out, width, height, fps ? 64 : 18, 9, 2, text,
		    tail > budget ? fb_overlay_time_rgb(tail, budget) : 0xaebdcd, 230);
		if (input->jank_1s) {
			uint32_t j = input->jank_1s > 99u ? 99u : input->jank_1s;
			snprintf(text, sizeof(text), "J%u", j);
			fb_overlay_text(out, width, height, fps ? 192 : 146, 9, 2, text,
			    j >= 3u ? 0xff6b5f : 0xffc95c, 240);
		}
		fb_overlay_format_ms(ca, sizeof(ca), input->ca_us);
		fb_overlay_format_ms(fb, sizeof(fb), input->fb_us);
		snprintf(text, sizeof(text), "CA%s FB%s", ca, fb);
		fb_overlay_text(out, width, height, fps ? 18 : 224, card.split_y, 2, text, 0xaebdcd, 225);
	}
	if (items & FB_OVERLAY_TEMP) {
		int32_t x = (fps && (items & FB_OVERLAY_TIMING)) || (!fps && power) ? 238 : 18;
		fb_overlay_render_temps(out, width, height, input, x, card.temp_y);
	}
	if (card.columns) {
		fb_overlay_render_loads(out, width, height, input, &card, items);
	}
	if (!power && !charge) {
		return;
	}
	int32_t y = card.power_y;
	if (y != 11) {
		fb_overlay_fill_rect(out, width, height, 18, y - 11, (int32_t)width - 36, 1, fb_overlay_premultiply(0x91a8bf, 55));
	}
	if (power) {
		char sleep[20];
		uint32_t rgb;
		fb_overlay_format_sleep_tag(&input->sleep, sleep, sizeof(sleep), &rgb);
		fb_overlay_text(out, width, height, fps ? 238 : card.sleep_y ? 18 : 166,
		    card.sleep_y ? card.sleep_y : y, 2, sleep, rgb, 235);
	}
	if (!charge) {
		char watts[16];
		uint32_t rgb;
		fb_overlay_battery_watts(&input->power, watts, sizeof(watts), &rgb);
		fb_overlay_text(out, width, height, 18, y, 2, watts, rgb, 250);
		return;
	}
	char left[16], mid[16], right[24];
	uint32_t lrgb, mrgb, rrgb;
	struct fb_overlay_power_view p = input->power;
	if (!power) {
		p.in_valid = false;
	}
	fb_overlay_format_power_strip(&p, left, sizeof(left), &lrgb, mid, sizeof(mid), &mrgb, right, sizeof(right), &rrgb);
	if (!power && p.mode == FB_OVERLAY_PWR_UNAVAIL) {
		snprintf(left, sizeof(left), "BAT --");
	}
	fb_overlay_text(out, width, height, 18, y, 2, left, lrgb, 240);
	if (power) {
		fb_overlay_text(out, width, height, 136, y, 2, mid, mrgb, 250);
	}
	fb_overlay_text(out, width, height, power ? 238 : 152, y, 2, right, rrgb, 230);
}

static void
fb_usage_time(char *text, size_t size, uint32_t ms, uint32_t coverage)
{
	if (!coverage || ms > coverage || coverage > 86400000u) {
		snprintf(text, size, "--");
		return;
	}
	uint32_t seconds = ms / 1000;
	snprintf(text, size, "%02u:%02u:%02u", seconds / 3600, (seconds / 60) % 60, seconds % 60);
}

struct fb_usage_text {
	char soh[16], cycles[16], on[16], known[16], sampled[16], mah[16], mwh[16];
};

static void
fb_usage_format(struct fb_usage_text *text, const struct fb_usage_snapshot *u)
{
	if (u->soh >= 0 && u->soh <= 100) {
		snprintf(text->soh, sizeof(text->soh), "%d%%", u->soh);
	} else {
		snprintf(text->soh, sizeof(text->soh), "--");
	}
	if (u->cycles >= 0 && u->cycles <= 65535) {
		snprintf(text->cycles, sizeof(text->cycles), "%d", u->cycles);
	} else {
		snprintf(text->cycles, sizeof(text->cycles), "--");
	}
	fb_usage_time(text->on, sizeof(text->on), u->on_ms, u->known_ms);
	fb_usage_time(text->known, sizeof(text->known), u->known_ms, u->known_ms);
	fb_usage_time(text->sampled, sizeof(text->sampled), u->covered_ms, u->covered_ms);
	if (u->covered_ms && u->covered_ms <= 86400000u) {
		snprintf(text->mah, sizeof(text->mah), "%u", (unsigned)((u->uah + 500ull) / 1000));
		snprintf(text->mwh, sizeof(text->mwh), "%u", (unsigned)((u->uwh + 500ull) / 1000));
	} else {
		snprintf(text->mah, sizeof(text->mah), "--");
		snprintf(text->mwh, sizeof(text->mwh), "--");
	}
}

/* Same 440 x 180 card and both scanout shadows as the FPS page. Display
 * requests and measured discharge can have different observation windows. */
static void
fb_overlay_render_usage(uint32_t *out, uint32_t width, uint32_t height, const struct fb_usage_snapshot *u)
{
	if (width != FB_OVERLAY_WIDTH || height != FB_OVERLAY_HEIGHT) {
		return;
	}
	fb_overlay_render_card_bg(out, width, height, 16);
	struct fb_usage_text value;
	fb_usage_format(&value, u);
	const uint32_t muted = 0xabbdd0, primary = 0xf3f7ff, teal = 0x70e6c6;
	fb_overlay_text(out, width, height, 18, 13, 2, "SOH", muted, 245);
	fb_overlay_text(out, width, height, 18, 38, 4, value.soh, teal, 255);
	fb_overlay_text(out, width, height, 137, 13, 2, "CYCLES", muted, 245);
	fb_overlay_text(out, width, height, 137, 38, 4, value.cycles, primary, 255);
	fb_overlay_text(out, width, height, 276, 13, 2, "ON REQUEST", muted, 245);
	fb_overlay_text(out, width, height, 276, 35, 3, value.on, primary, 255);
	fb_overlay_text(out, width, height, 276, 62, 2, "OF", muted, 225);
	fb_overlay_text(out, width, height, 312, 62, 2, value.known, muted, 225);
	fb_overlay_fill_rect(out, width, height, 18, 83, 404, 1, fb_overlay_premultiply(muted, 85));
	fb_overlay_text(out, width, height, 18, 93, 2, "MAH OUT", muted, 245);
	fb_overlay_text(out, width, height, 18, 116, 3, value.mah, teal, 255);
	fb_overlay_text(out, width, height, 137, 93, 2, "MWH OUT", muted, 245);
	fb_overlay_text(out, width, height, 137, 116, 3, value.mwh, primary, 255);
	fb_overlay_text(out, width, height, 276, 93, 2, "SAMPLED", muted, 245);
	fb_overlay_text(out, width, height, 276, 116, 3, value.sampled, primary, 255);
}

static void
fb_overlay_render_mode(uint32_t *out, uint32_t width, uint32_t height, uint32_t mode,
    const struct fb_overlay_render_input *input)
{
	if (mode == FB_OVERLAY_MODE_COMPACT) {
		fb_overlay_render_compact(out, width, height, input);
	} else if (mode == FB_OVERLAY_MODE_USAGE) {
		fb_overlay_render_usage(out, width, height, &input->usage);
	} else {
		fb_overlay_render(out, width, height, input);
	}
}
