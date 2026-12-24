/* TLMM secondary MI2S Pin Configuration (i2s1: GPIO121 SCK, GPIO122 DATA0, GPIO123 WS, GPIO124 DATA1) */
static void
configure_i2s_pins(void)
{
	vm_offset_t tlmm = ml_io_map(TLMM_PHYS, TLMM_SIZE);
	if (tlmm == 0) {
		return;
	}
	static const struct {
		unsigned pin;
		uint32_t cfg;
	} i2s_pins[] = {
		{ 121, (1u << 2) | (3u << 6) | 0u }, /* SCK: func 1, 8 mA, no-pull */
		{ 122, (1u << 2) | (3u << 6) | 0u }, /* DATA0: func 1, 8 mA, no-pull */
		{ 123, (1u << 2) | (2u << 6) | 0u }, /* WS: func 1, 6 mA, no-pull */
		{ 124, (1u << 2) | (3u << 6) | 1u }, /* DATA1: func 1, 8 mA, pull-down */
	};
	for (unsigned i = 0; i < sizeof(i2s_pins) / sizeof(i2s_pins[0]); i++) {
		vm_offset_t reg = tlmm + 0x1000UL * i2s_pins[i].pin;
		uint32_t val = *(volatile uint32_t *)reg;
		val = (val & ~(0x3ffu)) | i2s_pins[i].cfg;
		if (val & (1u << 11)) {
			val |= (1u << 12); /* Hand to AP */
		}
		*(volatile uint32_t *)reg = val;
		__builtin_arm_dsb(0xf);
	}
	say("I2S1 TLMM pins GPIO121-124 configured for secondary MI2S (func 1)\n");
}
