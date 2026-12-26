/*
 * REDMI K90 (annibale, SM8750) P12 T3 PMIC TEMP_ALARM_LITE (PPID 0x70c) read-only
 * decoder and SPMI ADC5 Gen3/Gen4 SDAM immediate-conversion engine + VADC7 scaling.
 *
 * Pure C11 header so both XNU kernel drivers and ASan/UBSan host unit tests execute
 * the exact same production decoder, table interpolation, and SDAM state machine.
 *
 * Locking & safety invariants:
 *   - Callers MUST hold a sleepable mutex across annibale_adc5_convert_once(), while
 *     ops->read_reg / ops->write_reg acquire annibale_spmi_lock() ONLY around each
 *     individual 1..7-byte SPMI transfer (never across ops->sleep_us).
 *   - No SDAM write is ever issued unless AP ownership (slot->sdam_owner == 0) is
 *     confirmed and the slot is not quarantined.
 *   - Any pre-existing foreign EOC or fault bit refuses conversion and quarantines
 *     the slot without clearing another subsystem's state.
 *
 * Sources:
 *   - K90 merged DTS: docs/analysis/data/annibale.dts.gz (vadc@9000 L12937-13179,
 *     pmih010x-temp-alarm-lite@c00 L12438-12446, pmih010x_lite_tz L16601-16631).
 *   - Upstream SM8750 Linux 6028f47f: drivers/iio/adc/qcom-spmi-adc5-gen3.c,
 *     drivers/iio/adc/qcom-vadc-common.c, drivers/thermal/qcom/qcom-spmi-temp-alarm.c.
 */
#ifndef _ANNIBALE_PMIC_ADC5_H_
#define _ANNIBALE_PMIC_ADC5_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- PMIC TEMP_ALARM_LITE (pmih010x-temp-alarm-lite@c00, PPID 0x70c) ---- */

#define ANN_PMIC_LITE_PPID              0x70cu
#define ANN_PMIC_LITE_REG_TYPE          0x04u
#define ANN_PMIC_LITE_REG_SUBTYPE       0x05u
#define ANN_PMIC_LITE_REG_IRQ_STATUS    0x10u
#define ANN_PMIC_LITE_REG_ALARM_CTRL    0x46u
#define ANN_PMIC_LITE_REG_CFG1          0x50u
#define ANN_PMIC_LITE_REG_CFG2          0x51u

#define ANN_PMIC_LITE_TYPE              0x09u
#define ANN_PMIC_LITE_SUBTYPE           0xc0u
#define ANN_PMIC_LITE_IRQ_BIT           (1u << 0)
#define ANN_PMIC_LITE_FORCE_ENABLE      (1u << 7)
#define ANN_PMIC_LITE_THRESH_SHIFT      2u
#define ANN_PMIC_LITE_THRESH_MASK       0x03u

struct annibale_pmic_lite_regs {
	uint8_t type;
	uint8_t subtype;
	uint8_t irq_status;
	uint8_t alarm_ctrl;
	uint8_t temp_cfg1;
	uint8_t temp_cfg2;
};

struct annibale_pmic_lite_state {
	bool     valid;
	bool     irq_active;
	bool     force_enable;
	uint8_t  warn_index;
	uint8_t  shutdown_index;
	int32_t  warn_mc;               /* millidegrees C: 115000..145000 */
	int32_t  shutdown_mc;           /* millidegrees C: 135000..175000 */
	struct annibale_pmic_lite_regs raw;
};

static inline bool
annibale_pmic_lite_decode(const struct annibale_pmic_lite_regs *r,
    struct annibale_pmic_lite_state *out)
{
	static const int32_t warn_map[4] = { 115000, 125000, 135000, 145000 };
	static const int32_t shut_map[4] = { 135000, 145000, 160000, 175000 };

	if (r == NULL || out == NULL) {
		return false;
	}
	out->raw = *r;
	out->valid = false;
	out->irq_active = false;
	out->force_enable = false;
	out->warn_index = 0;
	out->shutdown_index = 0;
	out->warn_mc = 0;
	out->shutdown_mc = 0;

	if (r->type != ANN_PMIC_LITE_TYPE || r->subtype != ANN_PMIC_LITE_SUBTYPE) {
		return false;
	}
	out->irq_active = (r->irq_status & ANN_PMIC_LITE_IRQ_BIT) != 0;
	out->force_enable = (r->alarm_ctrl & ANN_PMIC_LITE_FORCE_ENABLE) != 0;
	out->warn_index = (uint8_t)((r->temp_cfg1 >> ANN_PMIC_LITE_THRESH_SHIFT) & ANN_PMIC_LITE_THRESH_MASK);
	out->shutdown_index = (uint8_t)((r->temp_cfg2 >> ANN_PMIC_LITE_THRESH_SHIFT) & ANN_PMIC_LITE_THRESH_MASK);
	out->warn_mc = warn_map[out->warn_index];
	out->shutdown_mc = shut_map[out->shutdown_index];
	out->valid = true;
	return true;
}

/* ---- SPMI ADC5 Gen3/Gen4 SDAM registers (vadc@9000, PPID 0x090 / 0x091) ---- */

#define ANN_ADC5_SDAM0_PPID             0x090u
#define ANN_ADC5_SDAM1_PPID             0x091u

#define ANN_ADC5_REG_REGMAP_ID          0x40u
#define ANN_ADC5_REG_HS                 0x45u
#define ANN_ADC5_HS_READY               0x01u
#define ANN_ADC5_HS_BUSY                0x80u
#define ANN_ADC5_REG_STATUS1            0x46u
#define ANN_ADC5_STATUS1_CONV_FAULT     0x80u
#define ANN_ADC5_STATUS1_THR_CROSS      0x40u
#define ANN_ADC5_STATUS1_EOC            0x01u
#define ANN_ADC5_REG_EOC_STS            0x4au
#define ANN_ADC5_EOC_CHAN_0             0x01u
#define ANN_ADC5_REG_EOC_CLR            0x4bu
#define ANN_ADC5_REG_CONV_ERR_CLR       0x4eu
#define ANN_ADC5_REG_SID                0x4fu
#define ANN_ADC5_SID_MASK               0x0fu
#define ANN_ADC5_REG_PERPH_CH           0x50u
#define ANN_ADC5_CHAN_CONV_REQ          0x80u
#define ANN_ADC5_REG_TIMER_SEL          0x51u
#define ANN_ADC5_TIME_IMMEDIATE         0x01u
#define ANN_ADC5_REG_DIG_PARAM          0x52u
#define ANN_ADC5_DIG_CAL_MASK           0x30u
#define ANN_ADC5_DIG_CAL_SHIFT          4u
#define ANN_ADC5_DIG_DEC_MASK           0x0cu
#define ANN_ADC5_DIG_DEC_SHIFT          2u
#define ANN_ADC5_REG_FAST_AVG           0x53u
#define ANN_ADC5_FAST_AVG_EN            0x80u
#define ANN_ADC5_FAST_AVG_SAMPLES_MASK  0x07u
#define ANN_ADC5_REG_CH_SEL             0x54u
#define ANN_ADC5_REG_DELAY_CTL          0x55u
#define ANN_ADC5_HW_SETTLE_MASK         0x0fu
#define ANN_ADC5_REG_CH0_DATA0          0x5cu
#define ANN_ADC5_REG_CH0_DATA1          0x5du
#define ANN_ADC5_REG_CONV_REQ           0xe5u
#define ANN_ADC5_CONV_REQ_BIT           0x01u

#define ANN_ADC5_CAL_RATIOMETRIC        1u
#define ANN_ADC5_CAL_ABSOLUTE           2u
#define ANN_ADC5_GEN3_DEC_DEFAULT       2u
#define ANN_ADC5_GEN4_DEC_DEFAULT       1u

#define ANN_ADC5_GEN3_FULL_SCALE_RAW    0x4000u
#define ANN_ADC5_GEN4_FULL_SCALE_RAW    0xffffu
#define ANN_ADC5_FULL_SCALE_VOLT        0x70e4u
#define ANN_ADC5_GEN3_INVALID_CODE      0x8000u
#define ANN_ADC5_MAX_VOLT_CODE          0x7fffu
#define ANN_ADC5_VREF_UV                1875000ULL
#define ANN_ADC5_R_PU_100K              100000ULL

#define ANN_ADC5_HS_POLL_RETRIES        150u
#define ANN_ADC5_HS_POLL_DELAY_US       100u
#define ANN_ADC5_EOC_POLL_ATTEMPTS      10u
#define ANN_ADC5_EOC_POLL_DELAY_US      50000u

enum annibale_adc5_gen {
	ANN_ADC5_GEN3 = 0,
	ANN_ADC5_GEN4 = 1,
};

enum annibale_adc5_scale {
	ANN_ADC5_SCALE_NTC_100K = 0,
	ANN_ADC5_SCALE_PM7_DIE_TEMP = 1,
	ANN_ADC5_SCALE_PM7_CHG_TEMP = 2,
};

enum annibale_adc5_chan_id {
	ANN_ADC5_XO_THERM = 0,
	ANN_ADC5_CHARGER_THERM0,
	ANN_ADC5_CPU_THERM,
	ANN_ADC5_FLASH_THERM,
	ANN_ADC5_WIFI_THERM,
	ANN_ADC5_DISPLAY_THERM,
	ANN_ADC5_PA_THERM1,
	ANN_ADC5_CONN_THERM2,
	ANN_ADC5_CHG_TEMP,
	ANN_ADC5_LITE_DIE_TEMP,
	ANN_ADC5_USB_THERM,
	ANN_ADC5_QUIET_THERM,
	ANN_ADC5_PA_THERM2,
	ANN_ADC5_CHAN_COUNT,
};

struct annibale_adc5_channel {
	enum annibale_adc5_chan_id id;
	const char *               label;
	uint16_t                   vchan;          /* (sid << 8) | channel */
	enum annibale_adc5_gen     gen;
	enum annibale_adc5_scale   scale;
	uint8_t                    hw_settle_idx;  /* 0=15us/default, 2=200us (0xc8 in DTS) */
	uint8_t                    avg_samples;    /* 0=1 sample */
	uint8_t                    prescale_num;
	uint8_t                    prescale_den;
};

static const struct annibale_adc5_channel annibale_adc5_k90_channels[ANN_ADC5_CHAN_COUNT] = {
	{ ANN_ADC5_XO_THERM,       "pmk8550_xo_therm",       0x044u, ANN_ADC5_GEN3, ANN_ADC5_SCALE_NTC_100K,     2u, 0u, 1u, 1u },
	{ ANN_ADC5_CHARGER_THERM0, "pmk8550_charger_therm0", 0x046u, ANN_ADC5_GEN3, ANN_ADC5_SCALE_NTC_100K,     2u, 0u, 1u, 1u },
	{ ANN_ADC5_CPU_THERM,      "pm8550_cpu_therm",       0x144u, ANN_ADC5_GEN3, ANN_ADC5_SCALE_NTC_100K,     2u, 0u, 1u, 1u },
	{ ANN_ADC5_FLASH_THERM,    "pm8550_flash_therm",     0x145u, ANN_ADC5_GEN3, ANN_ADC5_SCALE_NTC_100K,     2u, 0u, 1u, 1u },
	{ ANN_ADC5_WIFI_THERM,     "pm8550_wifi_therm",      0x146u, ANN_ADC5_GEN3, ANN_ADC5_SCALE_NTC_100K,     2u, 0u, 1u, 1u },
	{ ANN_ADC5_DISPLAY_THERM,  "pm8550_display_therm",   0x149u, ANN_ADC5_GEN3, ANN_ADC5_SCALE_NTC_100K,     0u, 0u, 1u, 1u },
	{ ANN_ADC5_PA_THERM1,      "pm8550_pa_therm1",       0x14au, ANN_ADC5_GEN3, ANN_ADC5_SCALE_NTC_100K,     0u, 0u, 1u, 1u },
	{ ANN_ADC5_CONN_THERM2,    "pm8550_conn_therm2",     0x14bu, ANN_ADC5_GEN3, ANN_ADC5_SCALE_NTC_100K,     0u, 0u, 1u, 1u },
	{ ANN_ADC5_CHG_TEMP,       "pmih010x_chg_temp",      0x710u, ANN_ADC5_GEN4, ANN_ADC5_SCALE_PM7_CHG_TEMP, 0u, 0u, 1u, 1u },
	{ ANN_ADC5_LITE_DIE_TEMP,  "pmih010x_lite_die_temp", 0x718u, ANN_ADC5_GEN4, ANN_ADC5_SCALE_PM7_DIE_TEMP, 0u, 0u, 1u, 1u },
	{ ANN_ADC5_USB_THERM,      "pmih010x_usb_therm",     0x747u, ANN_ADC5_GEN4, ANN_ADC5_SCALE_NTC_100K,     2u, 0u, 1u, 1u },
	{ ANN_ADC5_QUIET_THERM,    "pmih010x_quiet_therm",   0x74au, ANN_ADC5_GEN4, ANN_ADC5_SCALE_NTC_100K,     0u, 0u, 1u, 1u },
	{ ANN_ADC5_PA_THERM2,      "pmih010x_pa_therm2",     0x75eu, ANN_ADC5_GEN4, ANN_ADC5_SCALE_NTC_100K,     0u, 0u, 1u, 1u },
};

/* ---- VADC7 Lookup Tables (exact SM8750 qcom-vadc-common.c 6028f47f) ---- */

struct annibale_vadc_pt {
	int32_t x;
	int32_t y;
};

/* Descending resistance (ohms) -> raw table units (1024/degC, -40..+127 degC). */
static const struct annibale_vadc_pt annibale_adcmap7_100k[] = {
	{ 4250657, -40960 }, { 3962085, -39936 }, { 3694875, -38912 }, { 3447322, -37888 },
	{ 3217867, -36864 }, { 3005082, -35840 }, { 2807660, -34816 }, { 2624405, -33792 },
	{ 2454218, -32768 }, { 2296094, -31744 }, { 2149108, -30720 }, { 2012414, -29696 },
	{ 1885232, -28672 }, { 1766846, -27648 }, { 1656598, -26624 }, { 1553884, -25600 },
	{ 1458147, -24576 }, { 1368873, -23552 }, { 1285590, -22528 }, { 1207863, -21504 },
	{ 1135290, -20480 }, { 1067501, -19456 }, { 1004155, -18432 }, { 944935,  -17408 },
	{ 889550,  -16384 }, { 837731,  -15360 }, { 789229,  -14336 }, { 743813,  -13312 },
	{ 701271,  -12288 }, { 661405,  -11264 }, { 624032,  -10240 }, { 588982,  -9216  },
	{ 556100,  -8192  }, { 525239,  -7168  }, { 496264,  -6144  }, { 469050,  -5120  },
	{ 443480,  -4096  }, { 419448,  -3072  }, { 396851,  -2048  }, { 375597,  -1024  },
	{ 355598,  0      }, { 336775,  1024   }, { 319052,  2048   }, { 302359,  3072   },
	{ 286630,  4096   }, { 271806,  5120   }, { 257829,  6144   }, { 244646,  7168   },
	{ 232209,  8192   }, { 220471,  9216   }, { 209390,  10240  }, { 198926,  11264  },
	{ 189040,  12288  }, { 179698,  13312  }, { 170868,  14336  }, { 162519,  15360  },
	{ 154622,  16384  }, { 147150,  17408  }, { 140079,  18432  }, { 133385,  19456  },
	{ 127046,  20480  }, { 121042,  21504  }, { 115352,  22528  }, { 109960,  23552  },
	{ 104848,  24576  }, { 100000,  25600  }, { 95402,   26624  }, { 91038,   27648  },
	{ 86897,   28672  }, { 82965,   29696  }, { 79232,   30720  }, { 75686,   31744  },
	{ 72316,   32768  }, { 69114,   33792  }, { 66070,   34816  }, { 63176,   35840  },
	{ 60423,   36864  }, { 57804,   37888  }, { 55312,   38912  }, { 52940,   39936  },
	{ 50681,   40960  }, { 48531,   41984  }, { 46482,   43008  }, { 44530,   44032  },
	{ 42670,   45056  }, { 40897,   46080  }, { 39207,   47104  }, { 37595,   48128  },
	{ 36057,   49152  }, { 34590,   50176  }, { 33190,   51200  }, { 31853,   52224  },
	{ 30577,   53248  }, { 29358,   54272  }, { 28194,   55296  }, { 27082,   56320  },
	{ 26020,   57344  }, { 25004,   58368  }, { 24033,   59392  }, { 23104,   60416  },
	{ 22216,   61440  }, { 21367,   62464  }, { 20554,   63488  }, { 19776,   64512  },
	{ 19031,   65536  }, { 18318,   66560  }, { 17636,   67584  }, { 16982,   68608  },
	{ 16355,   69632  }, { 15755,   70656  }, { 15180,   71680  }, { 14628,   72704  },
	{ 14099,   73728  }, { 13592,   74752  }, { 13106,   75776  }, { 12640,   76800  },
	{ 12192,   77824  }, { 11762,   78848  }, { 11350,   79872  }, { 10954,   80896  },
	{ 10574,   81920  }, { 10209,   82944  }, { 9858,    83968  }, { 9521,    84992  },
	{ 9197,    86016  }, { 8886,    87040  }, { 8587,    88064  }, { 8299,    89088  },
	{ 8023,    90112  }, { 7757,    91136  }, { 7501,    92160  }, { 7254,    93184  },
	{ 7017,    94208  }, { 6789,    95232  }, { 6570,    96256  }, { 6358,    97280  },
	{ 6155,    98304  }, { 5959,    99328  }, { 5770,    100352 }, { 5588,    101376 },
	{ 5412,    102400 }, { 5243,    103424 }, { 5080,    104448 }, { 4923,    105472 },
	{ 4771,    106496 }, { 4625,    107520 }, { 4484,    108544 }, { 4348,    109568 },
	{ 4217,    110592 }, { 4090,    111616 }, { 3968,    112640 }, { 3850,    113664 },
	{ 3736,    114688 }, { 3626,    115712 }, { 3519,    116736 }, { 3417,    117760 },
	{ 3317,    118784 }, { 3221,    119808 }, { 3129,    120832 }, { 3039,    121856 },
	{ 2952,    122880 }, { 2868,    123904 }, { 2787,    124928 }, { 2709,    125952 },
	{ 2633,    126976 }, { 2560,    128000 }, { 2489,    129024 }, { 2420,    130048 },
};

/* Descending voltage (uV) -> millidegrees C (PM7 die temp). */
static const struct annibale_vadc_pt annibale_adcmap7_die_temp[] = {
	{ 857300, 160000 }, { 820100, 140000 }, { 782500, 120000 }, { 744600, 100000 },
	{ 706400, 80000  }, { 667900, 60000  }, { 629300, 40000  }, { 590500, 20000  },
	{ 551500, 0      }, { 512400, -20000 }, { 473100, -40000 }, { 433700, -60000 },
};

enum annibale_adc5_err {
	ANN_ADC5_OK = 0,
	ANN_ADC5_ERR_INVAL = -1,
	ANN_ADC5_ERR_NOT_OWNER = -2,
	ANN_ADC5_ERR_QUARANTINED = -3,
	ANN_ADC5_ERR_BUS = -4,
	ANN_ADC5_ERR_HS_TIMEOUT = -5,
	ANN_ADC5_ERR_FOREIGN_PENDING = -6,
	ANN_ADC5_ERR_CONV_FAULT = -7,
	ANN_ADC5_ERR_EOC_TIMEOUT = -8,
	ANN_ADC5_ERR_CLEANUP = -9,
	ANN_ADC5_ERR_BAD_CODE = -10,
	ANN_ADC5_ERR_OUT_OF_RANGE = -11,
};

/*
 * Linear interpolation on a strictly descending x table. Rejects out-of-range inputs
 * rather than clamping open/short saturation as a valid normal reading.
 */
static inline enum annibale_adc5_err
annibale_vadc_interp_desc(const struct annibale_vadc_pt *pts, size_t count,
    int64_t x, int32_t *y_out)
{
	if (pts == NULL || count < 2 || y_out == NULL) {
		return ANN_ADC5_ERR_INVAL;
	}
	if (x > (int64_t)pts[0].x || x < (int64_t)pts[count - 1].x) {
		return ANN_ADC5_ERR_OUT_OF_RANGE;
	}
	for (size_t i = 0; i < count; i++) {
		if (x == (int64_t)pts[i].x) {
			*y_out = pts[i].y;
			return ANN_ADC5_OK;
		}
		if (i + 1 < count && x < (int64_t)pts[i].x && x > (int64_t)pts[i + 1].x) {
			int64_t dx = (int64_t)pts[i].x - (int64_t)pts[i + 1].x;
			int64_t dy = (int64_t)pts[i + 1].y - (int64_t)pts[i].y;
			int64_t off = (int64_t)pts[i].x - x;
			*y_out = (int32_t)((int64_t)pts[i].y + (dy * off) / dx);
			return ANN_ADC5_OK;
		}
	}
	return ANN_ADC5_ERR_OUT_OF_RANGE;
}

/*
 * Scale 100 kOhm ratiometric NTC code to raw adcmap7_100k table units (1024/degC)
 * and approximate millidegrees C ((raw * 1000) / 1024). Preserves raw_table_out so
 * callers can cross-check against stock K90 thermal-zone scaling before adopting mC.
 */
static inline enum annibale_adc5_err
annibale_adc5_scale_ntc_100k(enum annibale_adc5_gen gen, uint16_t code,
    int64_t *resistance_ohm_out, int32_t *raw_table_out, int32_t *approx_mc_out)
{
	uint32_t full_scale = gen == ANN_ADC5_GEN4 ? ANN_ADC5_GEN4_FULL_SCALE_RAW
	    : ANN_ADC5_GEN3_FULL_SCALE_RAW;
	int64_t resist;
	int32_t raw_val = 0;
	enum annibale_adc5_err err;

	if (gen == ANN_ADC5_GEN3 && code == ANN_ADC5_GEN3_INVALID_CODE) {
		return ANN_ADC5_ERR_BAD_CODE;
	}
	if (code == 0u || (uint32_t)code >= full_scale) {
		return ANN_ADC5_ERR_BAD_CODE;
	}
	resist = ((int64_t)code * (int64_t)ANN_ADC5_R_PU_100K) / (int64_t)(full_scale - (uint32_t)code);
	if (resistance_ohm_out != NULL) {
		*resistance_ohm_out = resist;
	}
	err = annibale_vadc_interp_desc(annibale_adcmap7_100k,
	    sizeof(annibale_adcmap7_100k) / sizeof(annibale_adcmap7_100k[0]),
	    resist, &raw_val);
	if (err != ANN_ADC5_OK) {
		return err;
	}
	if (raw_table_out != NULL) {
		*raw_table_out = raw_val;
	}
	if (approx_mc_out != NULL) {
		*approx_mc_out = (int32_t)(((int64_t)raw_val * 1000LL) / 1024LL);
	}
	return ANN_ADC5_OK;
}

/*
 * Scale PM7 absolute die-temp channel (0x718, SCALE_HW_CALIB_PMIC_THERM_PM7) to uV
 * and millidegrees C. Rejects codes > VADC5_MAX_CODE (0x7fff) and out-of-table uV.
 */
static inline enum annibale_adc5_err
annibale_adc5_scale_die_temp(uint16_t code, uint8_t prescale_num, uint8_t prescale_den,
    int32_t *uv_out, int32_t *mc_out)
{
	int64_t uv;
	int32_t mc = 0;
	enum annibale_adc5_err err;

	if (prescale_num == 0u || prescale_den == 0u || code > ANN_ADC5_MAX_VOLT_CODE) {
		return ANN_ADC5_ERR_BAD_CODE;
	}
	uv = ((int64_t)code * (int64_t)ANN_ADC5_VREF_UV) / (int64_t)ANN_ADC5_FULL_SCALE_VOLT;
	uv = (uv * (int64_t)prescale_den) / (int64_t)prescale_num;
	if (uv_out != NULL) {
		*uv_out = (int32_t)uv;
	}
	err = annibale_vadc_interp_desc(annibale_adcmap7_die_temp,
	    sizeof(annibale_adcmap7_die_temp) / sizeof(annibale_adcmap7_die_temp[0]),
	    uv, &mc);
	if (err != ANN_ADC5_OK) {
		return err;
	}
	if (mc_out != NULL) {
		*mc_out = mc;
	}
	return ANN_ADC5_OK;
}

/*
 * Scale PMIH010X charger temp channel (0x710, qcom_vadc_scale_hw_pm7_chg_temp):
 * T(C) = Vadc / 0.0033 - 277.12 -> mC = (30303 * uV - 27712000000) / 100000.
 */
static inline enum annibale_adc5_err
annibale_adc5_scale_chg_temp(uint16_t code, uint8_t prescale_num, uint8_t prescale_den,
    int32_t *uv_out, int32_t *mc_out)
{
	int64_t uv, mc;

	if (prescale_num == 0u || prescale_den == 0u || code > ANN_ADC5_MAX_VOLT_CODE) {
		return ANN_ADC5_ERR_BAD_CODE;
	}
	uv = ((int64_t)code * (int64_t)ANN_ADC5_VREF_UV) / (int64_t)ANN_ADC5_FULL_SCALE_VOLT;
	uv = (uv * (int64_t)prescale_den) / (int64_t)prescale_num;
	if (uv_out != NULL) {
		*uv_out = (int32_t)uv;
	}
	mc = ((30303LL * uv) - 27712000000LL) / 100000LL;
	if (mc < -60000LL || mc > 180000LL) {
		return ANN_ADC5_ERR_OUT_OF_RANGE;
	}
	if (mc_out != NULL) {
		*mc_out = (int32_t)mc;
	}
	return ANN_ADC5_OK;
}

/* ---- SDAM0 Channel-0 Immediate Conversion State Machine ---- */

struct annibale_adc5_ops {
	int  (*read_reg)(void *ctx, uint8_t reg, uint8_t *buf, uint32_t len);
	int  (*write_reg)(void *ctx, uint8_t reg, const uint8_t *buf, uint32_t len);
	void (*sleep_us)(void *ctx, uint32_t us);
};

struct annibale_adc5_slot {
	uint8_t  sdam_owner;            /* must be 0 (APPS EE0) before any write */
	bool     quarantined;           /* latched on foreign pending / fault / timeout / cleanup err */
	uint32_t generation;
	uint32_t conversions;
	uint32_t faults;
	uint32_t timeouts;
	enum annibale_adc5_err last_err;
};

struct annibale_adc5_reading {
	enum annibale_adc5_chan_id id;
	uint16_t                   vchan;
	uint16_t                   raw_code;
	int32_t                    raw_table_val;  /* adcmap7_100k raw value (1024/C) or uV for die temp */
	int32_t                    temp_mc;        /* exact mC for die/chg temp; raw*1000/1024 for 100k NTC */
	uint64_t                   completed_at;   /* mach_absolute_time() on valid conversion, 0 on error */
	uint32_t                   generation;
	enum annibale_adc5_err     err;
	bool                       valid;
};

static inline enum annibale_adc5_err
annibale_adc5_wait_hs(const struct annibale_adc5_ops *ops, void *ctx)
{
	for (uint32_t i = 0; i < ANN_ADC5_HS_POLL_RETRIES; i++) {
		uint8_t hs = 0, req = 1;
		if (ops->read_reg(ctx, ANN_ADC5_REG_HS, &hs, 1) != 0) {
			return ANN_ADC5_ERR_BUS;
		}
		if (hs == ANN_ADC5_HS_READY) {
			if (ops->read_reg(ctx, ANN_ADC5_REG_CONV_REQ, &req, 1) != 0) {
				return ANN_ADC5_ERR_BUS;
			}
			if (req == 0u) {
				return ANN_ADC5_OK;
			}
		}
		if (ops->sleep_us != NULL) {
			ops->sleep_us(ctx, ANN_ADC5_HS_POLL_DELAY_US);
		}
	}
	return ANN_ADC5_ERR_HS_TIMEOUT;
}

static inline enum annibale_adc5_err
annibale_adc5_convert_once(const struct annibale_adc5_ops *ops, void *ctx,
    struct annibale_adc5_slot *slot, const struct annibale_adc5_channel *ch,
    struct annibale_adc5_reading *out)
{
	uint8_t status1 = 0, eoc = 0, cfg[7], rslt[2], val;
	enum annibale_adc5_err err;
	uint16_t code;

	if (ops == NULL || ops->read_reg == NULL || ops->write_reg == NULL ||
	    slot == NULL || ch == NULL || out == NULL) {
		return ANN_ADC5_ERR_INVAL;
	}
	out->id = ch->id;
	out->vchan = ch->vchan;
	out->raw_code = 0;
	out->raw_table_val = 0;
	out->temp_mc = 0;
	out->completed_at = 0;
	out->generation = slot->generation;
	out->valid = false;

	if (slot->sdam_owner != 0u) {
		slot->last_err = out->err = ANN_ADC5_ERR_NOT_OWNER;
		return out->err;
	}
	if (slot->quarantined) {
		slot->last_err = out->err = ANN_ADC5_ERR_QUARANTINED;
		return out->err;
	}

	err = annibale_adc5_wait_hs(ops, ctx);
	if (err != ANN_ADC5_OK) {
		if (err == ANN_ADC5_ERR_HS_TIMEOUT) {
			slot->timeouts++;
			slot->quarantined = true;
		}
		slot->last_err = out->err = err;
		return err;
	}

	/* Refuse without clobbering if another subsystem left a pending EOC or fault. */
	if (ops->read_reg(ctx, ANN_ADC5_REG_STATUS1, &status1, 1) != 0 ||
	    ops->read_reg(ctx, ANN_ADC5_REG_EOC_STS, &eoc, 1) != 0) {
		slot->last_err = out->err = ANN_ADC5_ERR_BUS;
		return out->err;
	}
	if ((status1 & ANN_ADC5_STATUS1_CONV_FAULT) != 0u || (eoc & ANN_ADC5_EOC_CHAN_0) != 0u) {
		slot->faults++;
		slot->quarantined = true;
		slot->last_err = out->err = ANN_ADC5_ERR_FOREIGN_PENDING;
		return out->err;
	}

	/* Read-modify-write +0x4f..+0x55 preserving unrelated reserved bits. */
	if (ops->read_reg(ctx, ANN_ADC5_REG_SID, cfg, sizeof(cfg)) != 0) {
		slot->last_err = out->err = ANN_ADC5_ERR_BUS;
		return out->err;
	}
	uint8_t cal = ch->scale == ANN_ADC5_SCALE_NTC_100K ? ANN_ADC5_CAL_RATIOMETRIC : ANN_ADC5_CAL_ABSOLUTE;
	uint8_t dec = ch->gen == ANN_ADC5_GEN4 ? ANN_ADC5_GEN4_DEC_DEFAULT : ANN_ADC5_GEN3_DEC_DEFAULT;

	cfg[0] = (uint8_t)((ch->vchan >> 8) & ANN_ADC5_SID_MASK);
	cfg[1] = ANN_ADC5_CHAN_CONV_REQ | 0u;
	cfg[2] = ANN_ADC5_TIME_IMMEDIATE;
	cfg[3] = (uint8_t)((cfg[3] & (uint8_t)~(ANN_ADC5_DIG_CAL_MASK | ANN_ADC5_DIG_DEC_MASK)) |
	    ((cal << ANN_ADC5_DIG_CAL_SHIFT) & ANN_ADC5_DIG_CAL_MASK) |
	    ((dec << ANN_ADC5_DIG_DEC_SHIFT) & ANN_ADC5_DIG_DEC_MASK));
	cfg[4] = (uint8_t)((cfg[4] & (uint8_t)~ANN_ADC5_FAST_AVG_SAMPLES_MASK) |
	    (ch->avg_samples & ANN_ADC5_FAST_AVG_SAMPLES_MASK) | ANN_ADC5_FAST_AVG_EN);
	cfg[5] = (uint8_t)(ch->vchan & 0xffu);
	cfg[6] = (uint8_t)((cfg[6] & (uint8_t)~ANN_ADC5_HW_SETTLE_MASK) |
	    (ch->hw_settle_idx & ANN_ADC5_HW_SETTLE_MASK));

	if (ops->write_reg(ctx, ANN_ADC5_REG_SID, cfg, sizeof(cfg)) != 0) {
		slot->quarantined = true;
		slot->last_err = out->err = ANN_ADC5_ERR_BUS;
		return out->err;
	}
	val = ANN_ADC5_CONV_REQ_BIT;
	if (ops->write_reg(ctx, ANN_ADC5_REG_CONV_REQ, &val, 1) != 0) {
		slot->quarantined = true;
		slot->last_err = out->err = ANN_ADC5_ERR_BUS;
		return out->err;
	}

	bool got_eoc = false;
	for (uint32_t i = 0; i < ANN_ADC5_EOC_POLL_ATTEMPTS; i++) {
		if (ops->read_reg(ctx, ANN_ADC5_REG_STATUS1, &status1, 1) != 0 ||
		    ops->read_reg(ctx, ANN_ADC5_REG_EOC_STS, &eoc, 1) != 0) {
			slot->quarantined = true;
			slot->last_err = out->err = ANN_ADC5_ERR_BUS;
			return out->err;
		}
		if ((status1 & ANN_ADC5_STATUS1_CONV_FAULT) != 0u) {
			slot->faults++;
			slot->quarantined = true;
			slot->last_err = out->err = ANN_ADC5_ERR_CONV_FAULT;
			return out->err;
		}
		if ((eoc & ANN_ADC5_EOC_CHAN_0) != 0u) {
			got_eoc = true;
			break;
		}
		if (ops->sleep_us != NULL) {
			ops->sleep_us(ctx, ANN_ADC5_EOC_POLL_DELAY_US);
		}
	}
	if (!got_eoc) {
		slot->timeouts++;
		slot->quarantined = true;
		slot->last_err = out->err = ANN_ADC5_ERR_EOC_TIMEOUT;
		return out->err;
	}

	if (ops->read_reg(ctx, ANN_ADC5_REG_CH0_DATA0, rslt, 2) != 0) {
		slot->quarantined = true;
		slot->last_err = out->err = ANN_ADC5_ERR_BUS;
		return out->err;
	}
	code = (uint16_t)((uint16_t)rslt[1] << 8) | (uint16_t)rslt[0];

	/* Normal EOC cleanup: EOC_CLR=1, PERPH_CH=0, CONV_REQ=1, wait HS ready. */
	val = ANN_ADC5_EOC_CHAN_0;
	if (ops->write_reg(ctx, ANN_ADC5_REG_EOC_CLR, &val, 1) != 0) {
		slot->quarantined = true;
		slot->last_err = out->err = ANN_ADC5_ERR_CLEANUP;
		return out->err;
	}
	val = 0u;
	if (ops->write_reg(ctx, ANN_ADC5_REG_PERPH_CH, &val, 1) != 0) {
		slot->quarantined = true;
		slot->last_err = out->err = ANN_ADC5_ERR_CLEANUP;
		return out->err;
	}
	val = ANN_ADC5_CONV_REQ_BIT;
	if (ops->write_reg(ctx, ANN_ADC5_REG_CONV_REQ, &val, 1) != 0) {
		slot->quarantined = true;
		slot->last_err = out->err = ANN_ADC5_ERR_CLEANUP;
		return out->err;
	}
	err = annibale_adc5_wait_hs(ops, ctx);
	if (err != ANN_ADC5_OK) {
		slot->quarantined = true;
		slot->last_err = out->err = ANN_ADC5_ERR_CLEANUP;
		return out->err;
	}

	slot->generation++;
	slot->conversions++;
	out->generation = slot->generation;
	out->raw_code = code;

	if (ch->scale == ANN_ADC5_SCALE_NTC_100K) {
		err = annibale_adc5_scale_ntc_100k(ch->gen, code, NULL, &out->raw_table_val, &out->temp_mc);
	} else if (ch->scale == ANN_ADC5_SCALE_PM7_DIE_TEMP) {
		err = annibale_adc5_scale_die_temp(code, ch->prescale_num, ch->prescale_den,
		    &out->raw_table_val, &out->temp_mc);
	} else {
		err = annibale_adc5_scale_chg_temp(code, ch->prescale_num, ch->prescale_den,
		    &out->raw_table_val, &out->temp_mc);
	}
	out->err = err;
	slot->last_err = err;
	out->valid = (err == ANN_ADC5_OK);
	return err;
}

#ifdef __cplusplus
}
#endif

#endif /* _ANNIBALE_PMIC_ADC5_H_ */
