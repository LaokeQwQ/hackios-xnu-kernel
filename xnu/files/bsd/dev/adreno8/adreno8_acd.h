/*
 * P12 Gen8 GPU ACD (Adaptive Clock Distribution) protocol, K90 bin 232 table,
 * AOSS QMP payload builder, and per-boot-generation state machine.
 *
 * Pure freestanding C11/C++17 header (no MMIO or runtime side effects until opted
 * in via thermal_acd=1 on a verified HWSCHED cold-boot candidate). Constants verified
 * against K90 merged DTS (docs/analysis/data/annibale.dts.gz L11074-11212) and
 * OnePlusOSS SM8750 graphics-kernel d50b305f7da9 (adreno_gen8_gmu.c / adreno_gen8_hfi.c).
 */
#ifndef _DEV_ADRENO8_ACD_H
#define _DEV_ADRENO8_ACD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ADRENO8_ACD_BIN_K90             232u    /* QFPROM 0x221c8138 [8:0] = 0xe8 */
#define ADRENO8_ACD_GX_POINTS_K90       15u     /* index 0 idle (0 Hz) + 14 active points */
#define ADRENO8_ACD_ACTIVE_POINTS_K90   14u     /* speeds 1..14 (160..1100 MHz) */
#define ADRENO8_ACD_LEVEL_COUNT_K90     11u     /* speeds 4..14 (389..1100 MHz) */
#define ADRENO8_ACD_MASK_K90            0x7ff0u /* bits 4..14 set */
#define ADRENO8_ACD_MAX_PWRLEVELS       32u     /* KGSL_MAX_PWRLEVELS */
#define ADRENO8_ACD_MAX_STRIDE          2u
#define ADRENO8_ACD_MAX_DATA_WORDS      (ADRENO8_ACD_MAX_PWRLEVELS * ADRENO8_ACD_MAX_STRIDE) /* 64 */
#define ADRENO8_ACD_VERSION             1u
#define ADRENO8_ACD_STRIDE              1u

/* HFI message IDs and wire sizes (adreno_hfi.h / adreno_gen8_hwsched_hfi.c). */
#define ADRENO8_HFI_MSG_ACD_TBL         7u
#define ADRENO8_HFI_MSG_FEATURE_CTRL    11u
#define ADRENO8_HFI_FEATURE_ACD         12u
#define ADRENO8_HFI_FEATURE_CTRL_DWORDS 4u      /* header + {feature, enable, data} */
#define ADRENO8_HFI_ACD_TBL_PAYLOAD_DW  68u     /* version, mask, stride, num_levels, 64 data words */
#define ADRENO8_HFI_ACD_TBL_DWORDS      69u     /* header + 68 payload words = 276 bytes */
#define ADRENO8_HFI_ACD_TBL_BYTES       (ADRENO8_HFI_ACD_TBL_DWORDS * 4u)

/* AOSS QMP payload (30 ASCII bytes + NUL, rounded up to 4-byte boundary = 32 bytes). */
#define ADRENO8_ACD_QMP_ENABLE_STR      "{class: gpu, res: acd, val: 1}"
#define ADRENO8_ACD_QMP_DISABLE_STR     "{class: gpu, res: acd, val: 0}"
#define ADRENO8_ACD_QMP_ALIGNED_BYTES   32u
#define ADRENO8_ACD_QMP_MAX_BYTES       64u

#define ADRENO8_ACD_GDSC_POWER_ON       (1u << 31)
#define ADRENO8_ACD_GDSC_SW_COLLAPSE    (1u << 0)

enum adreno8_acd_err {
	ADRENO8_ACD_OK = 0,
	ADRENO8_ACD_ERR_DISABLED = -1,
	ADRENO8_ACD_ERR_NOT_HWSCHED = -2,
	ADRENO8_ACD_ERR_BAD_BIN = -3,
	ADRENO8_ACD_ERR_BAD_FW = -4,
	ADRENO8_ACD_ERR_BAD_TABLE_LEN = -5,
	ADRENO8_ACD_ERR_FREQ_MISMATCH = -6,
	ADRENO8_ACD_ERR_DUP_OR_ORDER = -7,
	ADRENO8_ACD_ERR_BAD_MASK = -8,
	ADRENO8_ACD_ERR_CX_ALREADY_ON = -9,
	ADRENO8_ACD_ERR_BAD_SEQ = -10,
	ADRENO8_ACD_ERR_BAD_ACK = -11,
	ADRENO8_ACD_ERR_BAD_STATE = -12,
	ADRENO8_ACD_ERR_INVAL = -13,
};

enum adreno8_acd_phase {
	ADRENO8_ACD_PHASE_IDLE = 0,
	ADRENO8_ACD_PHASE_PREFLIGHT_OK = 1,
	ADRENO8_ACD_PHASE_QMP_SENT = 2,
	ADRENO8_ACD_PHASE_FEATURE_ACK = 3,
	ADRENO8_ACD_PHASE_TABLE_ACK = 4,
	ADRENO8_ACD_PHASE_STARTED = 5,
	ADRENO8_ACD_PHASE_DCVS_OK = 6,
	ADRENO8_ACD_PHASE_SKIPPED = 7,
	ADRENO8_ACD_PHASE_FAILED = 8,
};

struct adreno8_acd_point {
	uint32_t hz;
	uint32_t acd_level;     /* 0 when speed has no qcom,acd-level in DTS */
};

struct adreno8_acd_candidate {
	bool            thermal_acd_enabled;
	bool            is_gen8;
	bool            is_hwsched_cold_boot;
	bool            fw_verified;
	uint32_t        speed_bin;
	uint32_t        cx_gdscr;
	uint32_t        cx_hw_ctrl;
	uint32_t        gx_count;       /* must include index 0 (0 Hz) + active points */
	const uint32_t *gx_hz;          /* length gx_count; unaffected by runtime adreno8_speed cap */
};

struct adreno8_acd_table {
	uint32_t version;
	uint32_t enable_by_level;
	uint32_t stride;
	uint32_t num_levels;
	uint32_t data[ADRENO8_ACD_MAX_DATA_WORDS];
};

struct adreno8_acd_state {
	uint32_t               boot_gen;
	enum adreno8_acd_phase phase;
	enum adreno8_acd_err   first_err;
	bool                   qmp_enabled;
};

/*
 * K90 SM8750 bin 0xe8 (232) frequencies and qcom,acd-level words (speeds 1..14, slowest first).
 * Verified against docs/analysis/data/annibale.dts.gz L11074-11212.
 */
static const struct adreno8_acd_point adreno8_k90_bin232_points[ADRENO8_ACD_ACTIVE_POINTS_K90] = {
	{ 160000000u,  0x00000000u },   /* speed 1  */
	{ 222000000u,  0x00000000u },   /* speed 2  */
	{ 342000000u,  0x00000000u },   /* speed 3  */
	{ 389000000u,  0xc8285ffdu },   /* speed 4  -> data[0]  */
	{ 443000000u,  0xc02e5ffdu },   /* speed 5  -> data[1]  */
	{ 525000000u,  0xc02e5ffdu },   /* speed 6  -> data[2]  */
	{ 607000000u,  0xa82e5ffdu },   /* speed 7  -> data[3]  */
	{ 660000000u,  0x882c5ffdu },   /* speed 8  -> data[4]  */
	{ 734000000u,  0xa82a5ffdu },   /* speed 9  -> data[5]  */
	{ 832000000u,  0x882a5ffdu },   /* speed 10 -> data[6]  */
	{ 900000000u,  0x882a5ffdu },   /* speed 11 -> data[7]  */
	{ 967000000u,  0x882a5ffdu },   /* speed 12 -> data[8]  */
	{ 1050000000u, 0xa8295ffdu },   /* speed 13 -> data[9]  */
	{ 1100000000u, 0x88295ffdu },   /* speed 14 -> data[10] */
};

static inline uint32_t
adreno8_acd_popcount32(uint32_t v)
{
	uint32_t c = 0;

	while (v != 0u) {
		v &= v - 1u;
		c++;
	}
	return c;
}

static inline uint32_t
adreno8_acd_hfi_header(uint32_t seq, uint32_t dwords, uint32_t id)
{
	return ((seq & 0xfffu) << 20) | ((dwords & 0xffu) << 8) | (id & 0xffu);
}

static inline enum adreno8_acd_err
adreno8_acd_validate_table(const struct adreno8_acd_table *tbl, uint32_t gx_count)
{
	uint32_t expected_pop;

	if (tbl == NULL) {
		return ADRENO8_ACD_ERR_INVAL;
	}
	if (tbl->version != ADRENO8_ACD_VERSION || tbl->stride == 0u || tbl->stride > ADRENO8_ACD_MAX_STRIDE) {
		return ADRENO8_ACD_ERR_BAD_MASK;
	}
	if (gx_count == 0u || gx_count > ADRENO8_ACD_MAX_PWRLEVELS) {
		return ADRENO8_ACD_ERR_BAD_TABLE_LEN;
	}
	if (tbl->enable_by_level == 0u || (tbl->enable_by_level & 1u) != 0u) {
		return ADRENO8_ACD_ERR_BAD_MASK;
	}
	if (gx_count < 32u && (tbl->enable_by_level >> gx_count) != 0u) {
		return ADRENO8_ACD_ERR_BAD_MASK;
	}
	expected_pop = adreno8_acd_popcount32(tbl->enable_by_level);
	if (tbl->num_levels == 0u || tbl->num_levels != expected_pop ||
	    tbl->num_levels * tbl->stride > ADRENO8_ACD_MAX_DATA_WORDS) {
		return ADRENO8_ACD_ERR_BAD_MASK;
	}
	for (uint32_t i = 0; i < tbl->num_levels * tbl->stride; i++) {
		if (tbl->data[i] == 0u) {
			return ADRENO8_ACD_ERR_BAD_MASK;
		}
	}
	for (uint32_t i = tbl->num_levels * tbl->stride; i < ADRENO8_ACD_MAX_DATA_WORDS; i++) {
		if (tbl->data[i] != 0u) {
			return ADRENO8_ACD_ERR_BAD_MASK;
		}
	}
	return ADRENO8_ACD_OK;
}

/*
 * Preflight check and K90 bin 232 ACD table synthesis. Fails closed before any
 * QMP or HFI traffic when any hardware, firmware, frequency, or CX GDSC invariant fails.
 */
static inline enum adreno8_acd_err
adreno8_acd_preflight(const struct adreno8_acd_candidate *cand, struct adreno8_acd_table *out_tbl)
{
	struct adreno8_acd_table tbl;
	uint32_t idx = 0;

	if (cand == NULL || out_tbl == NULL) {
		return ADRENO8_ACD_ERR_INVAL;
	}
	memset(out_tbl, 0, sizeof(*out_tbl));
	if (!cand->thermal_acd_enabled) {
		return ADRENO8_ACD_ERR_DISABLED;
	}
	if (!cand->is_gen8 || !cand->is_hwsched_cold_boot) {
		return ADRENO8_ACD_ERR_NOT_HWSCHED;
	}
	if (cand->speed_bin != ADRENO8_ACD_BIN_K90) {
		return ADRENO8_ACD_ERR_BAD_BIN;
	}
	if (!cand->fw_verified) {
		return ADRENO8_ACD_ERR_BAD_FW;
	}
	/* QMP must run before CX GDSC is enabled or under HW control (design §6.3 #2). */
	if (((cand->cx_gdscr | cand->cx_hw_ctrl) & ADRENO8_ACD_GDSC_POWER_ON) != 0u ||
	    (cand->cx_gdscr & ADRENO8_ACD_GDSC_SW_COLLAPSE) == 0u) {
		return ADRENO8_ACD_ERR_CX_ALREADY_ON;
	}
	if (cand->gx_hz == NULL || cand->gx_count != ADRENO8_ACD_GX_POINTS_K90) {
		return ADRENO8_ACD_ERR_BAD_TABLE_LEN;
	}
	if (cand->gx_hz[0] != 0u) {
		return ADRENO8_ACD_ERR_FREQ_MISMATCH;
	}
	for (uint32_t i = 1; i < cand->gx_count; i++) {
		if (cand->gx_hz[i] <= cand->gx_hz[i - 1u]) {
			return ADRENO8_ACD_ERR_DUP_OR_ORDER;
		}
		if (cand->gx_hz[i] != adreno8_k90_bin232_points[i - 1u].hz) {
			return ADRENO8_ACD_ERR_FREQ_MISMATCH;
		}
	}

	memset(&tbl, 0, sizeof(tbl));
	tbl.version = ADRENO8_ACD_VERSION;
	tbl.stride = ADRENO8_ACD_STRIDE;
	for (uint32_t i = 0; i < ADRENO8_ACD_ACTIVE_POINTS_K90; i++) {
		uint32_t lvl = adreno8_k90_bin232_points[i].acd_level;
		if (lvl != 0u) {
			tbl.enable_by_level |= 1u << (i + 1u);
			tbl.data[idx++] = lvl;
		}
	}
	tbl.num_levels = idx;
	if (tbl.enable_by_level != ADRENO8_ACD_MASK_K90 || tbl.num_levels != ADRENO8_ACD_LEVEL_COUNT_K90) {
		return ADRENO8_ACD_ERR_BAD_MASK;
	}
	if (adreno8_acd_validate_table(&tbl, cand->gx_count) != ADRENO8_ACD_OK) {
		return ADRENO8_ACD_ERR_BAD_MASK;
	}
	*out_tbl = tbl;
	return ADRENO8_ACD_OK;
}

/* Build 4-byte-aligned AOSS QMP payload (32 bytes with zero padding). */
static inline enum adreno8_acd_err
adreno8_acd_qmp_payload(bool enable, uint8_t out[ADRENO8_ACD_QMP_MAX_BYTES], uint32_t *len_out)
{
	const char *msg = enable ? ADRENO8_ACD_QMP_ENABLE_STR : ADRENO8_ACD_QMP_DISABLE_STR;
	size_t raw_len = strlen(msg);
	uint32_t aligned = (uint32_t)((raw_len + 1u + 3u) & ~3u);

	if (out == NULL || len_out == NULL || aligned > ADRENO8_ACD_QMP_MAX_BYTES) {
		return ADRENO8_ACD_ERR_INVAL;
	}
	memset(out, 0, ADRENO8_ACD_QMP_MAX_BYTES);
	memcpy(out, msg, raw_len);
	*len_out = aligned;
	return ADRENO8_ACD_OK;
}

/* Build HFI FEATURE_CTRL (id 11, 4 DWORDs: header + {12, 1, 0}). */
static inline enum adreno8_acd_err
adreno8_acd_build_feature_ctrl(uint32_t seq, uint32_t out_dwords[ADRENO8_HFI_FEATURE_CTRL_DWORDS])
{
	if (out_dwords == NULL || seq == 0u || seq > 0xfffu) {
		return ADRENO8_ACD_ERR_BAD_SEQ;
	}
	out_dwords[0] = adreno8_acd_hfi_header(seq, ADRENO8_HFI_FEATURE_CTRL_DWORDS, ADRENO8_HFI_MSG_FEATURE_CTRL);
	out_dwords[1] = ADRENO8_HFI_FEATURE_ACD;
	out_dwords[2] = 1u;
	out_dwords[3] = 0u;
	return ADRENO8_ACD_OK;
}

/* Build full 69-DWORD (276-byte) HFI ACD_TBL packet (id 7) with guaranteed zero tail. */
static inline enum adreno8_acd_err
adreno8_acd_build_table(uint32_t seq, const struct adreno8_acd_table *tbl, uint32_t gx_count,
    uint32_t out_dwords[ADRENO8_HFI_ACD_TBL_DWORDS])
{
	enum adreno8_acd_err err;

	if (out_dwords == NULL || tbl == NULL) {
		return ADRENO8_ACD_ERR_INVAL;
	}
	if (seq == 0u || seq > 0xfffu) {
		return ADRENO8_ACD_ERR_BAD_SEQ;
	}
	err = adreno8_acd_validate_table(tbl, gx_count);
	if (err != ADRENO8_ACD_OK) {
		return err;
	}
	memset(out_dwords, 0, ADRENO8_HFI_ACD_TBL_BYTES);
	out_dwords[0] = adreno8_acd_hfi_header(seq, ADRENO8_HFI_ACD_TBL_DWORDS, ADRENO8_HFI_MSG_ACD_TBL);
	out_dwords[1] = tbl->version;
	out_dwords[2] = tbl->enable_by_level;
	out_dwords[3] = tbl->stride;
	out_dwords[4] = tbl->num_levels;
	memcpy(&out_dwords[5], tbl->data, sizeof(tbl->data));
	return ADRENO8_ACD_OK;
}

/* Validate HFI ACK payload for id 11 (>= 4 words, data==0 && error==0) or id 7 (>= 3 words, status==0). */
static inline enum adreno8_acd_err
adreno8_acd_check_ack(uint32_t expected_req_hdr, const uint32_t *resp, uint32_t words)
{
	uint32_t id = expected_req_hdr & 0xffu;

	if (resp == NULL || words < 3u) {
		return ADRENO8_ACD_ERR_BAD_ACK;
	}
	/* Echoed request header in resp[1] ignoring bit 19 record flag (adreno8_hfi_pump). */
	if ((resp[1] & ~(1u << 19)) != (expected_req_hdr & ~(1u << 19))) {
		return ADRENO8_ACD_ERR_BAD_SEQ;
	}
	if (id == ADRENO8_HFI_MSG_FEATURE_CTRL) {
		if (words < 4u || resp[2] != 0u || resp[3] != 0u) {
			return ADRENO8_ACD_ERR_BAD_ACK;
		}
		return ADRENO8_ACD_OK;
	}
	if (id == ADRENO8_HFI_MSG_ACD_TBL) {
		if (resp[2] != 0u) {
			return ADRENO8_ACD_ERR_BAD_ACK;
		}
		return ADRENO8_ACD_OK;
	}
	return ADRENO8_ACD_ERR_INVAL;
}

/* Boot-generation state machine: records first error and never carries success across resets. */
static inline void
adreno8_acd_state_begin_boot(struct adreno8_acd_state *st)
{
	if (st == NULL) {
		return;
	}
	st->boot_gen++;
	st->phase = ADRENO8_ACD_PHASE_IDLE;
	st->first_err = ADRENO8_ACD_OK;
	st->qmp_enabled = false;
}

static inline enum adreno8_acd_err
adreno8_acd_state_record_err(struct adreno8_acd_state *st, enum adreno8_acd_err err, bool skipped)
{
	if (st == NULL) {
		return ADRENO8_ACD_ERR_INVAL;
	}
	if (st->first_err == ADRENO8_ACD_OK) {
		st->first_err = err;
	}
	st->phase = skipped ? ADRENO8_ACD_PHASE_SKIPPED : ADRENO8_ACD_PHASE_FAILED;
	return err;
}

static inline enum adreno8_acd_err
adreno8_acd_state_advance(struct adreno8_acd_state *st, enum adreno8_acd_phase next)
{
	if (st == NULL) {
		return ADRENO8_ACD_ERR_INVAL;
	}
	if (st->phase == ADRENO8_ACD_PHASE_FAILED || st->phase == ADRENO8_ACD_PHASE_SKIPPED) {
		return ADRENO8_ACD_ERR_BAD_STATE;
	}
	if ((int)next != (int)st->phase + 1 || next > ADRENO8_ACD_PHASE_DCVS_OK) {
		return adreno8_acd_state_record_err(st, ADRENO8_ACD_ERR_BAD_STATE, false);
	}
	st->phase = next;
	if (next == ADRENO8_ACD_PHASE_QMP_SENT) {
		st->qmp_enabled = true;
	}
	return ADRENO8_ACD_OK;
}

#ifdef __cplusplus
}
#endif

#endif /* _DEV_ADRENO8_ACD_H */
