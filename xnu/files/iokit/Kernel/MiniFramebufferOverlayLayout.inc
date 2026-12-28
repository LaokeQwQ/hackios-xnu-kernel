/* Widths reserve the longest value in each slot so an 8 Hz sample never moves the HUD. */
struct fb_overlay_card {
	uint32_t width, height;
	int32_t split_y, temp_y, sleep_y, load_y, power_y;
	int32_t columns;
};

static struct fb_overlay_card
fb_overlay_card_for(uint32_t items)
{
	struct fb_overlay_card card = {};
	bool fps = (items & FB_OVERLAY_FPS) != 0;
	bool timing = (items & FB_OVERLAY_TIMING) != 0;
	bool temp = (items & FB_OVERLAY_TEMP) != 0;
	bool power = (items & FB_OVERLAY_POWER) != 0;
	bool charge = (items & FB_OVERLAY_CHARGE) != 0;
	int32_t y = 9;

	card.columns = ((items & FB_OVERLAY_CPU) != 0) + ((items & FB_OVERLAY_GPU) != 0) +
	    ((items & FB_OVERLAY_MEMORY) != 0);
	card.width = card.columns == 3 ? FB_OVERLAY_WIDTH : card.columns == 2 ? 296u : 152u;
	if (fps || timing || (power && (temp || charge))) {
		card.width = FB_OVERLAY_WIDTH;
	} else if (charge && card.width < 352u) {
		card.width = 352u;
	} else if (power && card.width < 344u) {
		card.width = 344u;
	} else if (temp && card.width < 248u) {
		card.width = 248u;
	}
	if (fps) {
		card.sleep_y = y;
		y += 56;
	}
	if (timing) {
		card.split_y = y;
		y += 20;
	}
	if (fps && timing) {
		card.temp_y = card.split_y;
	} else if (temp || (!fps && power && charge)) {
		card.temp_y = y;
		if (!fps) {
			card.sleep_y = y;
		}
		y += 20;
	}
	if (card.columns != 0) {
		card.load_y = y;
		y += 56;
	}
	if (power || charge) {
		card.power_y = y == 9 ? 11 : y + 11;
		card.height = card.power_y + (y == 9 ? 25 : 28);
	} else {
		card.height = y + 5;
	}
	return card;
}

struct fb_overlay_cell {
	uint32_t item;
	int32_t x, y, width;
};

struct fb_overlay_strip {
	uint32_t width, height, count;
	struct fb_overlay_cell cells[7];
};

static struct fb_overlay_strip
fb_overlay_strip_for(uint32_t items)
{
	struct fb_overlay_strip strip = {};
	/* The original single-line strip has fixed anchors for FPS, power and temperatures. */
	if (items == 0 || items == FB_OVERLAY_STRIP) {
		strip.width = FB_OVERLAY_WIDTH;
		strip.height = FB_OVERLAY_COMPACT_HEIGHT;
		strip.cells[0] = (struct fb_overlay_cell){ FB_OVERLAY_FPS, 14, 11, 48 };
		strip.cells[1] = (struct fb_overlay_cell){ FB_OVERLAY_POWER | FB_OVERLAY_CHARGE, 72, 11, 204 };
		strip.cells[2] = (struct fb_overlay_cell){ FB_OVERLAY_TEMP, 282, 11, 144 };
		strip.count = 3;
		return strip;
	}
	static const uint32_t groups[] = {
		FB_OVERLAY_FPS, FB_OVERLAY_TIMING, FB_OVERLAY_TEMP, FB_OVERLAY_CPU,
		FB_OVERLAY_GPU, FB_OVERLAY_MEMORY, FB_OVERLAY_POWER | FB_OVERLAY_CHARGE,
	};
	const int32_t chars[] = { 4, 14, 12, 8, 8, 8, (items & FB_OVERLAY_POWER) ?
	    ((items & FB_OVERLAY_CHARGE) ? 17 : 10) : 12 };
	int32_t x = 14, y = 11;
	for (unsigned i = 0; i < sizeof(groups) / sizeof(groups[0]); i++) {
		if (!(items & groups[i])) {
			continue;
		}
		int32_t width = chars[i] * 12;
		if (x + width > (int32_t)FB_OVERLAY_WIDTH - 14) {
			x = 14;
			y += 22;
		}
		strip.cells[strip.count++] = (struct fb_overlay_cell){ items & groups[i], x, y, width };
		if ((uint32_t)(x + width + 14) > strip.width) {
			strip.width = (uint32_t)(x + width + 14);
		}
		x += width + 12;
	}
	strip.height = (uint32_t)y + 25;
	return strip;
}

/* Positions are in the panel-native scanout. landscapeRight content reaches that scanout turned
 * clockwise; its visual top-right corner is the scanout's lower-right. landscapeLeft is the
 * mirror case in the upper-left. */
static inline struct fb_overlay_layout
fb_overlay_layout_for(uint32_t panel_width, uint32_t panel_height, uint32_t island_bottom,
    uint32_t orientation, uint32_t mode, uint32_t items = 0)
{
	uint32_t src_w, src_h;
	if (mode == FB_OVERLAY_MODE_COMPACT) {
		struct fb_overlay_strip strip = fb_overlay_strip_for(items);
		src_w = strip.width;
		src_h = strip.height;
	} else if (mode == FB_OVERLAY_MODE_USAGE) {
		/* The usage page has a fixed layout; preserve but ignore the item mask. */
		src_w = FB_OVERLAY_WIDTH;
		src_h = FB_OVERLAY_HEIGHT;
	} else {
		struct fb_overlay_card card = fb_overlay_card_for(items ? items : FB_OVERLAY_ALL);
		src_w = card.width;
		src_h = card.height;
	}
	struct fb_overlay_layout layout = { 0, 0, src_w, src_h, FB_OVERLAY_ROTATE_NONE };
	const uint32_t margin = 24;

	if (orientation == FB_OVERLAY_ORIENTATION_LANDSCAPE_RIGHT) {
		layout.width = src_h;
		layout.height = src_w;
		layout.rotation = FB_OVERLAY_ROTATE_CW;
		layout.x0 = panel_width > margin + layout.width ? panel_width - margin - layout.width : 0;
		layout.y0 = panel_height > margin + layout.height ? panel_height - margin - layout.height : 0;
		return layout;
	}
	if (orientation == FB_OVERLAY_ORIENTATION_LANDSCAPE_LEFT) {
		layout.width = src_h;
		layout.height = src_w;
		layout.rotation = FB_OVERLAY_ROTATE_CCW;
		layout.x0 = margin;
		layout.y0 = margin;
		return layout;
	}

	layout.x0 = panel_width > margin + layout.width ? panel_width - margin - layout.width : 0;
	layout.y0 = island_bottom != 0 ? island_bottom + 14 : 112;
	if (layout.y0 < 96) {
		layout.y0 = 96;
	}
	if (panel_height > margin + layout.height && layout.y0 + layout.height > panel_height - margin) {
		layout.y0 = panel_height - margin - layout.height;
	}
	return layout;
}

static inline void
fb_overlay_source_coords(uint32_t rotation, uint32_t src_w, uint32_t src_h,
    uint32_t x, uint32_t y, uint32_t *sx, uint32_t *sy)
{
	if (rotation == FB_OVERLAY_ROTATE_CCW) {
		*sx = src_w - 1 - y;
		*sy = x;
	} else if (rotation == FB_OVERLAY_ROTATE_CW) {
		*sx = y;
		*sy = src_h - 1 - x;
	} else {
		*sx = x;
		*sy = y;
	}
}
