/*
 * Backlight thermal safety cap, native brightness-nits-cap / BLNitsCap parsing,
 * and 16.16 fixed-point OSData publication helper. Included by MiniAppleARMBacklight.cpp.
 */

/* 4-byte LE signed 16.16 fixed-point OSData, matching BrightnessControl and CoreBrightness (23G90). */
static void
publish_fixed16_raw(IOService * service, const char * key, int32_t fixed)
{
	OSData * data = OSData::withBytes(&fixed, sizeof(fixed));

	if (data != NULL) {
		service->setProperty(key, data);
		data->release();
	}
}

static void
publish_fixed16(IOService * service, const char * key, uint64_t millinits)
{
	publish_fixed16_raw(service, key, (int32_t) fixed_nits(millinits));
}

/*
 * K90 stock thermal brightness tiers (common_multi_factor_thermal_brightness_control.xml, ALS < 5500 lux):
 * 36/38/40/42/45 C -> 600/500/400/250/160 nits, with 2 C falling hysteresis and 1000 ms debounce.
 */
static const struct {
	int             trip_c;
	uint32_t        cap_mn;
} kBLThermalTiers[] = {
	{ 36, 600000u }, { 38, 500000u }, { 40, 400000u }, { 42, 250000u }, { 45, 160000u },
};
#define kBLThermalTierCount     (sizeof(kBLThermalTiers) / sizeof(kBLThermalTiers[0]))

static uint8_t
bl_thermal_next_tier(uint8_t current, int temp_c)
{
	if (temp_c <= -200) {
		return 0;
	}
	while (current < kBLThermalTierCount && temp_c >= kBLThermalTiers[current].trip_c) {
		current++;
	}
	while (current > 0 && temp_c <= kBLThermalTiers[current - 1].trip_c - kBLThermalHystC) {
		current--;
	}
	return current;
}

static uint64_t
bl_thermal_cap_for_tier(uint8_t tier)
{
	return tier > 0 && tier <= kBLThermalTierCount ? kBLThermalTiers[tier - 1].cap_mn : 0;
}

static uint64_t
bl_apply_cap(uint64_t target_mn)
{
	uint64_t mn = target_mn;
	uint64_t max_mn = bl_active_max_mn();

	/* Outdoor boost is a request, never a second override in the DCS writer.
	 * Re-evaluate under bl.lock on brightness, ALS and thermal timer changes. */
	if (bl.outdoor.mode != 0 && bl_hbm_enabled()) {
		int temp = bl.thermal_last_temp_c;
		bool known = temp >= -40 && temp <= 125;
		uint32_t boost = fb_w65_hbm_eval(&bl.outdoor.policy, bl.outdoor.mode, bl.outdoor.lux_milli,
		    (uint32_t) panel_value(target_mn), known ? temp * 10 : -2000, -2000,
		    !known || target_mn == 0, bl_micros(mach_absolute_time()) / 1000u);
		if (boost != 0 && panel_millinits(boost) > mn) {
			mn = panel_millinits(boost);
		}
	}
	if (bl.user_cap_mn != 0 && mn > bl.user_cap_mn) {
		mn = bl.user_cap_mn;
	}
	if (bl.thermal_cap_mn != 0 && mn > bl.thermal_cap_mn) {
		mn = bl.thermal_cap_mn;
	}
	/* Fail-safe: never drive HBM (> 776.64 nits) without a live display/battery thermal reading. */
	if (bl_hbm_enabled() && bl.thermal_last_temp_c <= -200 && mn > kBLMilliNitsMax) {
		mn = kBLMilliNitsMax;
	}
	if (mn < kBLMilliNitsMin) {
		mn = kBLMilliNitsMin;
	} else if (mn > max_mn) {
		mn = max_mn;
	}
	return mn;
}

/* Parse CoreBrightness brightness-nits-cap / BLNitsCap (CFNumber SInt32 16.16 nits, or 4-byte LE OSData). */
static bool
bl_parse_cap_object(OSObject * obj, uint64_t * cap_mn_out)
{
	int64_t s16 = 0;

	if (OSNumber * num = OSDynamicCast(OSNumber, obj)) {
		uint64_t u = num->unsigned64BitValue();

		s16 = (u > 0x7fffffffULL && u <= 0xffffffffULL) ? (int64_t) (int32_t) u : (int64_t) u;
	} else if (OSData * data = OSDynamicCast(OSData, obj)) {
		int32_t raw = 0;

		if (data->getLength() != sizeof(raw) || data->getBytesNoCopy() == NULL) {
			return false;
		}
		memcpy(&raw, data->getBytesNoCopy(), sizeof(raw));
		s16 = raw;
	} else {
		return false;
	}
	*cap_mn_out = s16 <= 0 ? 0 : clamped_millinits((uint64_t) s16);
	return true;
}

static void
bl_thermal_arm_locked(uint64_t now)
{
	uint64_t interval;

	if (gBLThermalCap == 0 || bl.thermal_call == NULL || bl.service_off || bl.panel_off) {
		return;
	}
	nanoseconds_to_absolutetime((uint64_t) (bl.thermal_pending ? kBLThermalDebounceMS : kBLThermalPollMS) * NSEC_PER_MSEC,
	    &interval);
	bl.thermal_armed = true;
	thread_call_enter_delayed(bl.thermal_call, now + interval);
}

static void
bl_thermal_disarm_locked(void)
{
	bl.outdoor.policy = {};
	bl.thermal_armed = false;
	if (bl.thermal_call != NULL) {
		(void) thread_call_cancel(bl.thermal_call);
	}
}

/* Recompute effective panel brightness from user_target_mn when a cap tightens or releases; bl.lock held. */
static void
bl_reapply_locked(const char * why)
{
	if (!bl.initialized || bl.service == NULL || bl.service_off || bl.panel_off || bl.user_target_mn == 0) {
		return;
	}
	uint64_t eff_mn = bl_apply_cap(bl.user_target_mn);
	uint64_t eff_v = panel_value(eff_mn);
	if (eff_mn == bl.last_millinits && eff_v == bl.last_v) {
		return;
	}
	uint32_t level = (uint32_t) (eff_mn * kBLLevelFull / bl_active_max_mn());
	uint32_t want_before = MiniIOMobileFramebufferDCSWanted();
	uint32_t mixed = MiniIOMobileFramebufferDCS((uint32_t) eff_v) ? kBLLevelFull : level;

	bl.last_v = eff_v;
	bl.last_millinits = eff_mn;
	if (mixed != annibale_backlight_level) {
		annibale_backlight_level = mixed;
		MiniIOMobileFramebufferDim(mixed);
	}
	bl.service->publish(eff_v, eff_mn);
	if (annibale_bl_trace != 0) {
		annibale_tl("tl: B cap %s mn %llu->%llu dbv %llu want %u>%u at %llu\n", why, bl.user_target_mn, eff_mn,
		    eff_v, want_before, MiniIOMobileFramebufferDCSWanted(), bl_micros(mach_absolute_time()));
	}
	snprintf(bl.line, sizeof(bl.line), "cap(%s): target %llu.%03llu -> %llu.%03llu nits (dbv %llu, ucap %llu, tcap %llu)",
	    why, bl.user_target_mn / 1000, bl.user_target_mn % 1000, eff_mn / 1000, eff_mn % 1000, eff_v,
	    bl.user_cap_mn, bl.thermal_cap_mn);
	bl_log();
}

extern "C" int
annibale_backlight_outdoor(int mode, int lux_milli, struct fb_w65_outdoor *snapshot)
{
	if (mode < -1 || mode > 2 || lux_milli < -1) {
		return EINVAL;
	}
	if (bl.lock == NULL) {
		return ENOTSUP;
	}
	IOLockLock(bl.lock);
	if (mode >= 0 && (uint32_t) mode != bl.outdoor.mode) {
		bl.outdoor.mode = (uint32_t) mode;
		bl.outdoor.policy = {};
	}
	if (lux_milli >= 0) {
		bl.outdoor.lux_milli = (uint32_t) lux_milli;
	}
	if (mode >= 0 || (lux_milli >= 0 && bl.outdoor.mode != 0)) {
		bl_reapply_locked("outdoor");
	}
	if (snapshot != NULL) {
		*snapshot = bl.outdoor;
	}
	IOLockUnlock(bl.lock);
	return 0;
}

/*
 * Sample effective display/board temperature outside bl.lock so sleepable SPMI ADC5
 * conversions never nest with bl.lock. Prefers max(pm8550_display_therm, battery) when
 * pmic_adc5=2 is active and falls back to battery temperature when ADC5 is disabled/unavailable.
 */
static int
bl_thermal_read_temp_unlocked(int * disp_c_out)
{
	int disp_c = kBLThermalUnknownC;
	int test_c = __atomic_load_n(&gBLThermalTestC, __ATOMIC_RELAXED);

	if (test_c != kBLThermalUnknownC) {
		if (disp_c_out != NULL) {
			*disp_c_out = kBLThermalUnknownC;
		}
		return test_c;
	}
	int batt_c = annibale_battery_temperature();
	struct annibale_adc5_reading r;

	if (annibale_adc5_read(ANN_ADC5_DISPLAY_THERM, &r) == ANN_ADC5_OK && r.valid) {
		int c = r.temp_mc / 1000;
		if (c >= -40 && c <= 125) {
			disp_c = c;
		}
	}
	if (disp_c_out != NULL) {
		*disp_c_out = disp_c;
	}
	if (disp_c != kBLThermalUnknownC && (batt_c <= -200 || disp_c > batt_c)) {
		return disp_c;
	}
	return batt_c;
}

static void
bl_thermal_apply_temp_locked(uint64_t now, int temp_c, bool immediate)
{
	bool was_unknown = bl.thermal_last_temp_c <= -200;
	bool is_unknown = temp_c <= -200;
	uint8_t desired = gBLThermalCap != 0 ? bl_thermal_next_tier(bl.thermal_tier, temp_c) : 0;

	bl.thermal_last_temp_c = temp_c;
	if (desired == bl.thermal_tier) {
		bl.thermal_pending = false;
		if (bl_hbm_enabled() && was_unknown != is_unknown) {
			bl_reapply_locked("thermal");
		}
		return;
	}
	if (!immediate) {
		uint64_t debounce;

		nanoseconds_to_absolutetime((uint64_t) kBLThermalDebounceMS * NSEC_PER_MSEC, &debounce);
		if (!bl.thermal_pending || bl.thermal_pending_tier != desired) {
			bl.thermal_pending = true;
			bl.thermal_pending_tier = desired;
			bl.thermal_pending_since = now;
			return;
		}
		if (now < bl.thermal_pending_since || now - bl.thermal_pending_since < debounce) {
			return;
		}
	}
	bl.thermal_tier = desired;
	bl.thermal_pending = false;
	bl.thermal_cap_mn = bl_thermal_cap_for_tier(desired);
	bl_reapply_locked("thermal");
}

static void
bl_thermal_tick(thread_call_param_t, thread_call_param_t)
{
	IOLockLock(bl.lock);
	bl.thermal_armed = false;
	bool active = !bl.service_off && !bl.panel_off;
	IOLockUnlock(bl.lock);
	if (!active) {
		return;
	}
	int disp_c = kBLThermalUnknownC;
	int temp_c = bl_thermal_read_temp_unlocked(&disp_c);

	IOLockLock(bl.lock);
	if (!bl.service_off && !bl.panel_off) {
		uint64_t now = mach_absolute_time();

		bl.thermal_last_disp_c = disp_c;
		bl_thermal_apply_temp_locked(now, temp_c, false);
		if (bl.outdoor.mode != 0 && bl_hbm_enabled()) {
			/* ALS may be constant across the dwell and maximum exposure windows. */
			bl_reapply_locked("outdoor");
		}
		bl_thermal_arm_locked(now);
	}
	IOLockUnlock(bl.lock);
}

extern "C" {
int annibale_backlight_format_cap(char * buf, size_t size);
int annibale_backlight_thermal_test_get(void);
int annibale_backlight_thermal_test_set(int temp_c);
}

extern "C" int
annibale_backlight_format_cap(char * buf, size_t size)
{
	int temp_c = kBLThermalUnknownC, disp_c = kBLThermalUnknownC;
	uint8_t tier = 0;
	uint64_t tcap = 0, ucap = 0, target = 0, eff = 0;

	if (bl.lock != NULL) {
		IOLockLock(bl.lock);
		temp_c = bl.thermal_last_temp_c;
		disp_c = bl.thermal_last_disp_c;
		tier = bl.thermal_tier;
		tcap = bl.thermal_cap_mn;
		ucap = bl.user_cap_mn;
		target = bl.user_target_mn;
		eff = bl.last_millinits;
		IOLockUnlock(bl.lock);
	}
	return snprintf(buf, size,
	    "temp_c=%d tier=%u thermal_cap_mn=%llu user_cap_mn=%llu user_target_mn=%llu effective_mn=%llu disp_c=%d hbm=%u",
	    temp_c, tier, (unsigned long long) tcap, (unsigned long long) ucap,
	    (unsigned long long) target, (unsigned long long) eff, disp_c, bl_hbm_enabled() ? 1u : 0u);
}

extern "C" int
annibale_backlight_thermal_test_get(void)
{
	return __atomic_load_n(&gBLThermalTestC, __ATOMIC_RELAXED);
}

extern "C" int
annibale_backlight_thermal_test_set(int temp_c)
{
	__atomic_store_n(&gBLThermalTestC, temp_c, __ATOMIC_RELAXED);
	if (bl.lock != NULL) {
		int disp_c = kBLThermalUnknownC;
		int eff_temp_c = bl_thermal_read_temp_unlocked(&disp_c);

		IOLockLock(bl.lock);
		bl.thermal_last_disp_c = disp_c;
		bl_thermal_apply_temp_locked(mach_absolute_time(), eff_temp_c, true);
		IOLockUnlock(bl.lock);
	}
	return 0;
}
