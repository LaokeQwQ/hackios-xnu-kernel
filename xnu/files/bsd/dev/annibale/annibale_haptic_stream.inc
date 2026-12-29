/*
 * annibale_haptic_stream.inc -- what iOS plays on its actuator, turned into the motor's drive: one
 * DIRECT_PLAY amplitude for each period of the motor, which annibale_haptic.c plays one a period on
 * the driver's own sine, each with the drive period it is to be played at. Arithmetic and a queue
 * only: no register is touched here, so the host tests compile this file as it is.
 *
 * iOS's waveform is the drive of Apple's actuator. Its carriers ran from 56 to 246 Hz in runs
 * kernel-12377-s2b, -s2h and -s2j, around a motor whose f0 is 173.7 Hz (vib_cal_f0); played as 8 kHz
 * 8-bit PCM (s2b, s2h), every sample a step, users heard a crisp click with every tap. The vendor
 * plays its own short effects as amplitudes on the driver's sine at the motor's period instead
 * (every effect_N and primitive_N of the device tree: one FIFO sample a period, 0x7f for 2 to 6
 * periods at wf-vmax-mv), and its constant vibration the same way through DIRECT_PLAY
 * (haptics_load_constant_effect), changing the amplitude while it plays (haptics_set_gain_work).
 * So iOS's waveform keeps one strength a period of the motor, the periods counted from the first
 * sample of a burst.
 *
 * The carrier still weighs in. Apple's actuator, driven well under its resonance, moves far less
 * than near it, and iOS's soft events are low carriers: in run s2j the app switcher's swipe was 12590
 * of 32768 at 56 Hz and a long press 24355 at 161 Hz; played by their peaks they came out alike (167
 * and 224 of 255), where an iPhone gives the swipe a much lighter tap. On the motor's resonance a
 * period's strength is its steepest step |x[n] - x[n-1]| times 48000 / (2 pi f0): a sine of amplitude
 * A at f gives A f / f0, with no estimate of f. Two guards go with the step:
 *   - under 87 Hz a period may hold no zero crossing, where the steepest step lies (a 56 Hz sine
 *     lost up to 16% every third period); such a period takes its predecessor's step when larger, the
 *     two together spanning half a cycle down to 44 Hz;
 *   - the strength stays under the burst's largest sample: above f0 the weight would raise a waveform
 *     over its own level, and a sample jumping from silence would read as full scale.
 * iOS carries the model of Apple's actuator (Library/Audio/Tunings/AID8023/VAD/actuator_general:
 * AUHapticsProtection's plantTap_f0 130 Hz, _Q 7.23, _m 3.37 g, _Km 1.23 N/A, _Rcoil 9.2 ohm). Run on
 * it, the s2j swipe, switch and long press peak at 0.11 : 0.27 : 1 of acceleration, where this weight
 * gives 0.18 : 0.32 : 1. The weight stays: turning Apple's acceleration into this motor's drive needs
 * this motor's Q, moving mass and force factor, which neither its device tree nor its calibration gives.
 *
 * A burst still going after its first six periods is a vibration more than a tap (iOS's charger
 * vibration: 384 ms at 134 Hz, run s2k), and on the resonance it lost its low pitch. From its seventh
 * period on such a burst is driven at its own carrier, measured over the sign changes so far, when
 * that is under the lowest f0 the vendor accepts from calibration (LRA_F0_MIN_HZ) and at most
 * DRIVE_MAX_US: the vendor's farthest drive off resonance on this block. Driven at its carrier the
 * motor's own response already falls off, which the weight stood in for on the resonance, so the step
 * is weighed against the drive's frequency instead of f0, and a carrier under the bound keeps only
 * the rest of the weight. Taps -- six periods or fewer -- never leave the resonance.
 *
 * Strength 1 is 255, haptic_vmax_mv, for the first six periods of a burst (the longest effect_N at
 * wf-vmax-mv). After them a burst on the resonance is held under vmax-mv, the vendor's constant
 * vibration's; one at its carrier only under wf-vmax-mv. The vendor streams its own long effects of
 * any length off the resonance and without brake at up to custom_vmax_mv (haptics_load_custom_effect,
 * no length, duty or thermal limit), and off the resonance the motor moves less for a volt than on it,
 * so wf-vmax-mv there keeps the excursion under that of the vendor's own wf-vmax-mv effects. At 1300 mV
 * the charger's vibration at its carrier was too weak (run s2n). A burst ends with its first silent
 * period, so the driver's brake (the device tree's closed-loop ff 3f 1f) follows the last driven
 * period at once.
 */

#define STREAM_PERIOD_UNITS     ((uint64_t)LRA_PERIOD_US * ANNIBALE_AUDIO_RATE)    /* a period, in us times samples a second */
#define STREAM_SAMPLE_UNITS     1000000u                                           /* one sample, in the same units */
#define STREAM_TRANSIENT        (TRANSIENT_US / LRA_PERIOD_US)                     /* periods allowed full scale */
#define STREAM_STEP_GAIN        ((uint64_t)ANNIBALE_AUDIO_RATE * 10000000u)        /* a step's weight: the rate over */
#define STREAM_TWO_PI_MILLIONTHS 6283185ull                                        /* 2 pi f, f in tenths of Hz */

enum annibale_haptic_shape {
	HAPTIC_SHAPE_WARM_HOLD = 1,     /* < 195 Hz warm/soft hold */
	HAPTIC_SHAPE_TRANSIENT = 2,     /* 195..234 Hz transient impact */
	HAPTIC_SHAPE_CRISP_TAP = 3,     /* >= 235 Hz crisp click */
	HAPTIC_SHAPE_LONG_LOOP = 4,     /* >= STREAM_TRANSIENT sustained loop */
};

struct haptic_stream {
	uint8_t         ring[STREAM_RING];              /* DIRECT_PLAY amplitudes, one a motor period, never 0 */
	uint16_t        ring_us[STREAM_RING];           /* the drive period each is played at */
	uint16_t        ring_sharp_hz[STREAM_RING];     /* Wave-64 instantaneous slew-rate frequency */
	uint8_t         ring_shape[STREAM_RING];        /* enum annibale_haptic_shape */
	uint32_t        head, tail;                     /* queued and taken, counting on (unsigned wrap) */
	bool            burst;                          /* a burst is coming in (silence before one is dropped) */
	bool            crossed;                        /* the current period holds a sign change */
	uint64_t        elapsed;                        /* into the current period, in STREAM_PERIOD_UNITS' units */
	int32_t         last;                           /* the sample before, silent or not: 0 after a flush or an end */
	uint32_t        peak;                           /* the current period's largest sample, of 32768 */
	uint32_t        step, step_before;              /* its steepest step, and the period before's */
	uint32_t        top;                            /* the burst's largest sample so far */
	uint32_t        age;                            /* periods queued since the burst began */
	uint32_t        at;                             /* samples since the burst began */
	uint32_t        first_cross, last_cross, crosses; /* the burst's sign changes: the first's and last's sample, how many */
	uint32_t        drive_us;                       /* the burst's drive period */
	uint32_t        hold, hold_off;                 /* the amplitude kept after the six periods: on the resonance, off it */
	uint16_t        last_sharp_hz;
	uint8_t         last_shape;
	int8_t          sign;                           /* the last voiced sample's sign: crossings */
	struct haptic_told {                            /* since annibale_haptic.c last took them */
		uint32_t peak_in;                       /* of 32768 */
		uint32_t strength;                      /* of 32768, before the hold */
		uint32_t peak_out;                      /* of 255 */
		uint32_t drive_us;                      /* the longest drive period queued */
		uint32_t voiced, crossings;             /* 48 kHz samples above silence, and their sign changes */
		uint32_t periods, limited, dropped, bursts;
	} told;
};

/* Wave-64 pure-integer (FP_ARITH=0) instantaneous slew-rate frequency in Hz [40, 400]. */
static inline uint16_t
stream_calc_sharp_hz(uint32_t step, uint32_t p_peak, bool crossed, uint32_t fallback_hz)
{
	uint32_t fb = fallback_hz < 40u ? 40u : (fallback_hz > 400u ? 400u : fallback_hz);

	if (p_peak == 0u || step == 0u) {
		return (uint16_t)fb;
	}
	uint64_t denom = STREAM_TWO_PI_MILLIONTHS * (uint64_t)p_peak;
	uint64_t hz = ((uint64_t)step * ((uint64_t)ANNIBALE_AUDIO_RATE * 1000000ULL) + (denom >> 1)) / denom;
	if (!crossed && hz > fb) {
		/* Guard DC step-from-silence spikes without discarding genuine sub-f0 soft swipes. */
		hz = fb;
	}
	if (hz < 40u) {
		hz = 40u;
	} else if (hz > 400u) {
		hz = 400u;
	}
	return (uint16_t)hz;
}

static inline uint8_t
stream_select_waveform_sharp(uint32_t strength, uint32_t sharp_hz, uint32_t age, uint32_t sharpness_mode)
{
	if (age >= STREAM_TRANSIENT) {
		return HAPTIC_SHAPE_LONG_LOOP;
	}
	if (sharpness_mode == 0u) {
		return strength >= 16384u ? HAPTIC_SHAPE_TRANSIENT : HAPTIC_SHAPE_WARM_HOLD;
	}
	if (sharp_hz >= 235u) {
		return HAPTIC_SHAPE_CRISP_TAP;
	}
	if (sharp_hz >= 195u) {
		return HAPTIC_SHAPE_TRANSIENT;
	}
	return HAPTIC_SHAPE_WARM_HOLD;
}

static inline uint8_t
stream_scale_amp_wave64(uint8_t raw_amp, uint8_t shape, uint32_t boost_en, uint32_t gain_scale_pct)
{
	uint32_t pct = gain_scale_pct < 50u ? 50u : (gain_scale_pct > 100u ? 100u : gain_scale_pct);
	uint32_t amp = ((uint32_t)raw_amp * pct + 50u) / 100u;

	if (boost_en != 0u && shape != HAPTIC_SHAPE_LONG_LOOP) {
		if (shape == HAPTIC_SHAPE_CRISP_TAP) {
			amp = (amp * 112u + 50u) / 100u;
		} else if (shape == HAPTIC_SHAPE_TRANSIENT) {
			amp = (amp * 106u + 50u) / 100u;
		}
	}
	if (amp == 0u) {
		amp = 1u;
	} else if (amp > HAP_AMP_FULL) {
		amp = HAP_AMP_FULL;
	}
	return (uint8_t)amp;
}

static void
stream_init(struct haptic_stream *s, uint32_t full_scale_mv)
{
	memset(s, 0, sizeof(*s));
	s->drive_us = LRA_PERIOD_US;
	s->hold = HAP_AMP_FULL * VMAX_MV / full_scale_mv;       /* rounded down: never over vmax-mv */
	s->hold_off = full_scale_mv > WF_VMAX_MV ? HAP_AMP_FULL * WF_VMAX_MV / full_scale_mv : HAP_AMP_FULL;
}

/* everything queued and the period under way thrown away, as after a cut */
static void
stream_flush(struct haptic_stream *s)
{
	s->tail = s->head;
	s->burst = false;
	s->elapsed = 0;
	s->peak = 0;
	s->last = 0;
}

static uint32_t
stream_queued(const struct haptic_stream *s)
{
	return s->head - s->tail;
}

/* the oldest `most' amplitudes at most, and optionally drive periods, sharp_hz, and shape */
static uint32_t
stream_take_sharp(struct haptic_stream *s, uint8_t *out, uint16_t *period_us,
    uint16_t *sharp_hz_out, uint8_t *shape_out, uint32_t most)
{
	uint32_t n = stream_queued(s);

	n = n < most ? n : most;
	for (uint32_t i = 0; i < n; i++) {
		uint32_t idx = (s->tail + i) % STREAM_RING;
		out[i] = s->ring[idx];
		if (period_us != NULL) {
			period_us[i] = s->ring_us[idx];
		}
		if (sharp_hz_out != NULL) {
			sharp_hz_out[i] = s->ring_sharp_hz[idx];
		}
		if (shape_out != NULL) {
			shape_out[i] = s->ring_shape[idx];
		}
	}
	s->tail += n;
	return n;
}

static void
stream_begin(struct haptic_stream *s)
{
	s->burst = true;
	s->crossed = false;
	s->elapsed = 0;
	s->peak = 0;
	s->step = 0;
	s->step_before = 0;
	s->top = 0;
	s->age = 0;
	s->at = 0;
	s->crosses = 0;
	s->drive_us = LRA_PERIOD_US;
	s->sign = 0;
	s->told.bursts++;
}

/* One period's strength (of 32768) as an amplitude of 255, queued with its drive period. */
static void
stream_queue(struct haptic_stream *s, uint32_t strength, uint32_t drive_us)
{
	uint32_t amp = (strength * HAP_AMP_FULL + 16384) >> 15, hold = drive_us == LRA_PERIOD_US ? s->hold : s->hold_off;

	amp = amp > HAP_AMP_FULL ? HAP_AMP_FULL : amp == 0 ? 1 : amp;
	s->told.strength = strength > s->told.strength ? strength : s->told.strength;
	if (s->age >= STREAM_TRANSIENT && amp > hold) {
		amp = hold;
		s->told.limited++;
	}
	s->told.peak_out = amp > s->told.peak_out ? amp : s->told.peak_out;
	s->told.drive_us = drive_us > s->told.drive_us ? drive_us : s->told.drive_us;
	if (stream_queued(s) < STREAM_RING) {
		uint32_t idx = s->head % STREAM_RING;
		s->ring[idx] = (uint8_t)amp;
		s->ring_us[idx] = (uint16_t)drive_us;
		s->ring_sharp_hz[idx] = s->last_sharp_hz ? s->last_sharp_hz : (uint16_t)(VIB_CAL_F0_DECIDHZ / 10u);
		s->ring_shape[idx] = s->last_shape ? s->last_shape :
		    stream_select_waveform_sharp(strength, s->ring_sharp_hz[idx], s->age, 1u);
		s->head++;
	} else {
		s->told.dropped++;
	}
	s->age++;
	s->told.periods++;
}

/* the burst's carrier as a drive period, from its sign changes so far: the resonance's unless under LRA_F0_MIN_HZ */
static uint32_t
stream_carrier_us(const struct haptic_stream *s)
{
	uint32_t us;

	if (s->crosses < 3) {
		return LRA_PERIOD_US;
	}
	us = (uint32_t)((uint64_t)(s->last_cross - s->first_cross) * 2000000 / ((uint64_t)ANNIBALE_AUDIO_RATE * (s->crosses - 1)));
	if (us <= 1000000 / LRA_F0_MIN_HZ) {
		return LRA_PERIOD_US;
	}
	us = us < DRIVE_MAX_US ? us : DRIVE_MAX_US;
	return us - us % TLRA_STEP_US;
}

/* The period under way, over: its strength, of 32768, at drive period `drive_us'; the next period starts empty. */
static uint32_t
stream_strength(struct haptic_stream *s, uint32_t drive_us)
{
	uint32_t p_peak = s->peak;
	bool was_crossed = s->crossed;
	uint32_t step = was_crossed || s->step >= s->step_before ? s->step : s->step_before;
	uint32_t decihz = drive_us == LRA_PERIOD_US ? VIB_CAL_F0_DECIDHZ : 10000000 / drive_us;
	uint64_t strength = (uint64_t)step * STREAM_STEP_GAIN / (STREAM_TWO_PI_MILLIONTHS * decihz);

	s->top = p_peak > s->top ? p_peak : s->top;
	s->last_sharp_hz = stream_calc_sharp_hz(s->step, p_peak, was_crossed, decihz / 10u);
	s->last_shape = stream_select_waveform_sharp((uint32_t)(strength < s->top ? strength : s->top),
	    s->last_sharp_hz, s->age, 1u);
	s->step_before = s->step;
	s->step = 0;
	s->peak = 0;
	s->crossed = false;
	return strength < s->top ? (uint32_t)strength : s->top;
}

/* The period under way, over and queued; the seventh of a burst sets the drive period of the rest. */
static void
stream_period(struct haptic_stream *s)
{
	if (s->age == STREAM_TRANSIENT) {
		s->drive_us = stream_carrier_us(s);
	}
	stream_queue(s, stream_strength(s, s->drive_us), s->drive_us);
}

/* A burst over before its silent period, iOS no longer writing: the period under way counts. */
static void
stream_end(struct haptic_stream *s)
{
	if (s->burst && s->peak > SILENT_BELOW) {
		stream_period(s);
	}
	s->burst = false;
	s->elapsed = 0;
	s->peak = 0;
	s->last = 0;
}

/* What the plug-in wrote: 48 kHz mono, any number of samples (a period carries over writes). */
static void
stream_push_pcm(struct haptic_stream *s, const int16_t *pcm, uint32_t count)
{
	for (uint32_t i = 0; i < count; i++) {
		int32_t x = pcm[i];
		uint32_t magnitude = (uint32_t)(x < 0 ? -x : x);
		uint32_t step = (uint32_t)(x > s->last ? x - s->last : s->last - x);

		s->last = x;
		if (!s->burst) {
			if (magnitude <= SILENT_BELOW) {
				continue;
			}
			stream_begin(s);
		}
		if (magnitude > SILENT_BELOW) {
			int8_t sign = x < 0 ? -1 : 1;
			bool crossing = s->sign != 0 && sign != s->sign;

			if (crossing) {
				s->first_cross = s->crosses++ == 0 ? s->at : s->first_cross;
				s->last_cross = s->at;
			}
			s->crossed |= crossing;
			s->told.crossings += crossing;
			s->sign = sign;
			s->told.voiced++;
		}
		s->peak = magnitude > s->peak ? magnitude : s->peak;
		s->step = step > s->step ? step : s->step;
		s->told.peak_in = magnitude > s->told.peak_in ? magnitude : s->told.peak_in;
		s->at++;
		s->elapsed += STREAM_SAMPLE_UNITS;
		if (s->elapsed >= STREAM_PERIOD_UNITS) {
			s->elapsed -= STREAM_PERIOD_UNITS;
			if (s->peak <= SILENT_BELOW) {
				s->burst = false;
			} else {
				stream_period(s);
			}
		}
	}
}

/*
 * A click for a test from the shell (`echo 7 > /dev/annibale-haptic'): two periods at a strength of
 * ninths/9, as the device tree's primitive_1..8 are two periods of 0x7f.
 */
static void
stream_push_click(struct haptic_stream *s, uint32_t ninths)
{
	uint32_t strength = 32768 * ninths / 9;

	stream_begin(s);
	s->told.peak_in = strength > s->told.peak_in ? strength : s->told.peak_in;
	stream_queue(s, strength, LRA_PERIOD_US);
	stream_queue(s, strength, LRA_PERIOD_US);
	s->burst = false;
}
