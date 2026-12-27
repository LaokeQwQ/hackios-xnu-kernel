/*
 * Auxiliary ADSP QMI SNS_CLIENT decoders and state for mag_cal (sns_cal_event)
 * and pedometer (sns_pedometer: sns_step_event_config / sns_step_event).
 *
 * Included by annibale_sensors_ssc.inc.
 */

#define SNS_PEDOMETER_MSGID_CONFIG      775u    /* sns_step_event_config: field 1 uint32 step_count */
#define SNS_PEDOMETER_MSGID_EVENT       1028u   /* sns_step_event: field 1 uint32 step_count */

static struct ssc_mag_cal_state {
	int32_t bias_milli[3];          /* hard-iron offset in milli-uT (subtracted from raw mag) */
	int32_t scale_milli[3];         /* optional diagonal scale * 1000 */
	int32_t comp_milli[9];          /* optional 3x3 row-major soft-iron matrix * 1000 */
	uint32_t status;                /* 0=UNRELIABLE, 1=LOW, 2=MEDIUM, 3=HIGH */
	bool has_bias;
	bool has_scale;
	bool has_comp;
} ssc_mag_cal;

static struct ssc_pedometer_state {
	uint64_t received_at;
	uint64_t ssc_ticks;
	uint64_t generation;
	uint32_t sequence;
	uint32_t total_steps;
	uint32_t raw_steps;
	uint32_t flags;
	bool session_anchored;
} ssc_pedometer;
static uint32_t ssc_pedometer_logs;

static int32_t
ssc_clamp_i32(int64_t v)
{
	if (v > INT32_MAX) return INT32_MAX;
	if (v < INT32_MIN + 1) return INT32_MIN + 1;
	return (int32_t)v;
}

static uint32_t
ssc_add_sat_u32(uint32_t a, uint32_t b)
{
	return (UINT32_MAX - a < b) ? UINT32_MAX : (a + b);
}

/* Integer-only IEEE-754 binary32 -> exact non-negative uint32 (rejects NaN, Inf, negative, fractional). */
static bool
ssc_f32_bits_to_exact_u32(uint32_t bits, uint32_t *out)
{
	uint32_t sign = bits >> 31;
	uint32_t exp = (bits >> 23) & 0xffu;
	uint32_t frac = bits & 0x7fffffu;

	if ((bits & 0x7fffffffu) == 0u) {
		*out = 0u;
		return true;
	}
	if (sign != 0u || exp == 0u || exp == 0xffu || exp < 127u) {
		return false;
	}
	uint32_t shift = exp - 127u;
	if (shift >= 32u) {
		return false;
	}
	uint32_t mant = (1u << 23) | frac;
	if (shift < 23u) {
		uint32_t frac_mask = (1u << (23u - shift)) - 1u;
		if ((mant & frac_mask) != 0u) {
			return false;
		}
		*out = mant >> (23u - shift);
		return true;
	}
	uint64_t v = (uint64_t)mant << (shift - 23u);
	if (v > UINT32_MAX) {
		return false;
	}
	*out = (uint32_t)v;
	return true;
}

static void
ssc_apply_mag_cal_locked(int32_t xyz_milli[3], uint64_t *status)
{
	if (!ssc_mag_cal.has_bias || ssc_mag_cal.status == 0) {
		return;
	}
	int64_t u[3];
	for (uint32_t i = 0; i < 3u; i++) {
		u[i] = (int64_t)xyz_milli[i] - (int64_t)ssc_mag_cal.bias_milli[i];
	}
	if (ssc_mag_cal.has_comp) {
		for (uint32_t i = 0; i < 3u; i++) {
			int64_t acc = (int64_t)ssc_mag_cal.comp_milli[3u * i + 0u] * u[0] +
			    (int64_t)ssc_mag_cal.comp_milli[3u * i + 1u] * u[1] +
			    (int64_t)ssc_mag_cal.comp_milli[3u * i + 2u] * u[2];
			xyz_milli[i] = ssc_clamp_i32(acc / 1000);
		}
	} else if (ssc_mag_cal.has_scale) {
		for (uint32_t i = 0; i < 3u; i++) {
			xyz_milli[i] = ssc_clamp_i32(((int64_t)ssc_mag_cal.scale_milli[i] * u[i]) / 1000);
		}
	} else {
		for (uint32_t i = 0; i < 3u; i++) {
			xyz_milli[i] = ssc_clamp_i32(u[i]);
		}
	}
	*status = ssc_mag_cal.status;
}

/* Parse a packed or unpacked repeated binary32 protobuf field into dst[0..cap-1]. */
static bool
ssc_pb_take_f32_field(struct pb_reader *r, uint32_t wire, uint32_t *dst, uint32_t cap, uint32_t *count)
{
	if (wire == 5u) {
		uint32_t v = 0;
		if (!pb_get_fixed32(r, &v)) return false;
		if (*count < cap) dst[(*count)++] = v;
		return true;
	}
	if (wire == 2u) {
		uint64_t plen = 0;
		if (!pb_get_varint(r, &plen) || plen > r->len - r->pos || (plen & 3u) != 0) return false;
		size_t end = r->pos + (size_t)plen;
		while (r->pos + 4u <= end) {
			uint32_t v = 0;
			(void)pb_get_fixed32(r, &v);
			if (*count < cap) dst[(*count)++] = v;
		}
		r->pos = end;
		return true;
	}
	return false;
}

/* Qualcomm QSH sns_cal_event (msg_id 1022) from mag_cal: bias[3] (uT), optional scale[3] / comp_matrix[9], status. */
static void
ssc_handle_cal_event(const struct ssc_suid *uid, const uint8_t *buf, size_t len)
{
	struct pb_reader r = { buf, len, 0 };
	uint32_t bias_f32[3] = { 0 }, scale_f32[3] = { 0 }, comp_f32[9] = { 0 };
	uint32_t nb = 0, ns = 0, nc = 0;
	uint64_t status = 0;
	bool has_status = false;

	while (r.pos < r.len) {
		uint64_t tag = 0;
		if (!pb_get_varint(&r, &tag)) return;
		uint32_t field = (uint32_t)(tag >> 3), wire = (uint32_t)(tag & 7u);
		if (field == 1u && (wire == 5u || wire == 2u)) {
			if (!ssc_pb_take_f32_field(&r, wire, bias_f32, 3u, &nb)) return;
		} else if (field == 2u && (wire == 5u || wire == 2u)) {
			if (!ssc_pb_take_f32_field(&r, wire, scale_f32, 3u, &ns)) return;
		} else if (field == 3u && (wire == 5u || wire == 2u)) {
			if (!ssc_pb_take_f32_field(&r, wire, comp_f32, 9u, &nc)) return;
		} else if (field == 4u && wire == 0u) {
			if (!pb_get_varint(&r, &status)) return;
			has_status = true;
		} else if (!pb_skip_field(&r, wire)) {
			return;
		}
	}
	if (nb != 3u || !has_status || status > 3u) {
		return;
	}
	int32_t bias_m[3], scale_m[3] = { 1000, 1000, 1000 }, comp_m[9] = { 0 };
	for (uint32_t i = 0; i < 3u; i++) {
		if (((bias_f32[i] >> 23) & 0xffu) == 0xffu) return;
		bias_m[i] = ssc_f32_bits_to_milli(bias_f32[i]);
		if (bias_m[i] < -2000000 || bias_m[i] > 2000000) return;
	}
	bool has_scale = (ns == 3u);
	if (has_scale) {
		for (uint32_t i = 0; i < 3u; i++) {
			if (((scale_f32[i] >> 23) & 0xffu) == 0xffu) { has_scale = false; break; }
			scale_m[i] = ssc_f32_bits_to_milli(scale_f32[i]);
			if (scale_m[i] < 100 || scale_m[i] > 4000) { has_scale = false; break; }
		}
	}
	bool has_comp = (nc == 9u);
	if (has_comp) {
		for (uint32_t i = 0; i < 9u; i++) {
			if (((comp_f32[i] >> 23) & 0xffu) == 0xffu) { has_comp = false; break; }
			comp_m[i] = ssc_f32_bits_to_milli(comp_f32[i]);
			if (comp_m[i] < -4000 || comp_m[i] > 4000) { has_comp = false; break; }
		}
	}
	lck_mtx_lock(&sensors_lck);
	if (!ssc_srv_up || !ssc_suid_is(uid, &ssc_mag_cal_suid)) {
		lck_mtx_unlock(&sensors_lck);
		return;
	}
	memcpy(ssc_mag_cal.bias_milli, bias_m, sizeof(bias_m));
	memcpy(ssc_mag_cal.scale_milli, scale_m, sizeof(scale_m));
	memcpy(ssc_mag_cal.comp_milli, comp_m, sizeof(comp_m));
	ssc_mag_cal.status = (uint32_t)status;
	ssc_mag_cal.has_bias = true;
	ssc_mag_cal.has_scale = has_scale;
	ssc_mag_cal.has_comp = has_comp;
	lck_mtx_unlock(&sensors_lck);
	if (ssc_mag_cal_logs < 8u) {
		ssc_mag_cal_logs++;
		say("sensors-ssc: mag_cal bias=%d,%d,%d milli-uT status=%llu comp=%u scale=%u\n",
		    bias_m[0], bias_m[1], bias_m[2], (unsigned long long)status, has_comp, has_scale);
	}
}

/* Preserve monotonic total_steps across ADSP/SNS_CLIENT restarts while dropping the stale session anchor. */
static void
ssc_pedometer_reset_session_locked(void)
{
	ssc_pedometer.session_anchored = false;
	ssc_pedometer.received_at = 0;
	ssc_pedometer.ssc_ticks = 0;
	ssc_pedometer.flags = 0;
}

static void
ssc_pedometer_record(const struct ssc_suid *uid, uint32_t raw_count, bool is_config, const uint64_t *ssc_ticks)
{
	lck_mtx_lock(&sensors_lck);
	if (!ssc_srv_up || !ssc_suid_is(uid, &ssc_pedometer_suid)) {
		lck_mtx_unlock(&sensors_lck);
		return;
	}
	uint32_t flags = ssc_ticks != NULL ? ANNIBALE_PEDOMETER_FLAG_HAS_SSC_TICKS : 0u;
	if (!ssc_pedometer.session_anchored) {
		bool had_prior = (ssc_pedometer.generation != 0u);
		ssc_pedometer.generation++;
		ssc_pedometer.session_anchored = true;
		ssc_pedometer.raw_steps = raw_count;
		if (is_config) {
			flags |= ANNIBALE_PEDOMETER_FLAG_CONFIG_ONLY;
		} else {
			ssc_pedometer.total_steps = ssc_add_sat_u32(ssc_pedometer.total_steps, raw_count);
		}
		if (had_prior) {
			flags |= ANNIBALE_PEDOMETER_FLAG_REBASED;
		}
	} else if (is_config) {
		ssc_pedometer.generation++;
		ssc_pedometer.raw_steps = raw_count;
		flags |= ANNIBALE_PEDOMETER_FLAG_CONFIG_ONLY | ANNIBALE_PEDOMETER_FLAG_REBASED;
	} else if (raw_count < ssc_pedometer.raw_steps) {
		/* ADSP pedometer counter reset mid-session: rebase without regressing total_steps. */
		ssc_pedometer.generation++;
		ssc_pedometer.total_steps = ssc_add_sat_u32(ssc_pedometer.total_steps, raw_count);
		ssc_pedometer.raw_steps = raw_count;
		flags |= ANNIBALE_PEDOMETER_FLAG_REBASED;
	} else {
		uint32_t delta = raw_count - ssc_pedometer.raw_steps;
		ssc_pedometer.total_steps = ssc_add_sat_u32(ssc_pedometer.total_steps, delta);
		ssc_pedometer.raw_steps = raw_count;
	}
	ssc_pedometer.received_at = mach_absolute_time();
	ssc_pedometer.ssc_ticks = ssc_ticks != NULL ? *ssc_ticks : 0u;
	ssc_pedometer.flags = flags;
	uint32_t pseq = ++ssc_pedometer.sequence;
	uint32_t ptotal = ssc_pedometer.total_steps;
	uint64_t pgen = ssc_pedometer.generation;
	sensor_reported_locked();
	lck_mtx_unlock(&sensors_lck);

	if (ssc_pedometer_logs < 8u || pseq % 200u == 0u) {
		ssc_pedometer_logs++;
		say("sensors-ssc: pedometer #%u total=%u raw=%u gen=%llu flags=%#x\n",
		    pseq, ptotal, raw_count, (unsigned long long)pgen, flags);
	}
}

/* Qualcomm QSH sns_step_event_config (775) / sns_step_event (1028): field 1 uint32 step_count. */
static void
ssc_handle_pedometer_event(const struct ssc_suid *uid, uint32_t msg_id, const uint8_t *buf, size_t len,
    const uint64_t *ssc_ticks)
{
	struct pb_reader r = { buf, len, 0 };
	uint64_t step_count = 0;
	bool has_count = false;

	while (r.pos < r.len) {
		uint64_t tag = 0;
		if (!pb_get_varint(&r, &tag)) return;
		uint32_t field = (uint32_t)(tag >> 3), wire = (uint32_t)(tag & 7u);
		if (field == 1u && wire == 0u) {
			if (!pb_get_varint(&r, &step_count)) return;
			has_count = true;
		} else if (!pb_skip_field(&r, wire)) {
			return;
		}
	}
	if (!has_count || step_count > UINT32_MAX) {
		return;
	}
	ssc_pedometer_record(uid, (uint32_t)step_count, msg_id == SNS_PEDOMETER_MSGID_CONFIG, ssc_ticks);
}

/* Defensive fallback if an OEM pedometer provider emits SNS_STD_SENSOR_MSGID_EVENT (1025) float32 count. */
static void
ssc_handle_pedometer_std_event(const struct ssc_suid *uid, uint32_t count_f32_bits, const uint64_t *ssc_ticks)
{
	uint32_t raw_count = 0;
	if (!ssc_f32_bits_to_exact_u32(count_f32_bits, &raw_count)) {
		return;
	}
	ssc_pedometer_record(uid, raw_count, false, ssc_ticks);
}

static int
ssc_pedometer_snapshot(void *data)
{
	struct annibale_pedometer_snapshot_v1 *out = (struct annibale_pedometer_snapshot_v1 *)data;

	lck_mtx_lock(&sensors_lck);
	if (!ssc_srv_up || !ssc_pedometer_suid.valid || ssc_pedometer.received_at == 0u) {
		lck_mtx_unlock(&sensors_lck);
		return EAGAIN;
	}
	memset(out, 0, sizeof(*out));
	out->version = ANNIBALE_PEDOMETER_SNAPSHOT_VERSION;
	out->size = (uint32_t)sizeof(*out);
	out->sequence = ssc_pedometer.sequence;
	out->flags = ssc_pedometer.flags;
	out->received_at = ssc_pedometer.received_at;
	out->ssc_ticks = ssc_pedometer.ssc_ticks;
	out->generation = ssc_pedometer.generation;
	out->step_count = ssc_pedometer.total_steps;
	out->raw_step_count = ssc_pedometer.raw_steps;
	lck_mtx_unlock(&sensors_lck);
	return 0;
}
