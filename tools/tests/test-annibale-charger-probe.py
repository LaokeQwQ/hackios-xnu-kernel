#!/usr/bin/env python3
"""Host ASan+UBSan tests for Stage 2 read-only charger probes and Stage 3A 9 V Buck eligibility."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
HDR = ROOT / "xnu/files/bsd/dev/annibale/annibale_charger_probe.h"

TEST_SRC = f"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "{HDR}"

static void build_mac_raw(uint16_t subcmd, const uint8_t *payload, uint8_t plen,
    uint8_t raw[BQ27Z561_MAC_RAW_LEN]) {{
    memset(raw, 0, BQ27Z561_MAC_RAW_LEN);
    raw[0] = (uint8_t)(subcmd & 0xFFu);
    raw[1] = (uint8_t)((subcmd >> 8) & 0xFFu);
    if (payload != NULL && plen > 0u) {{
        memcpy(raw + 2u, payload, plen);
    }}
    uint8_t mac_len = (uint8_t)(plen + 4u);
    raw[BQ27Z561_MAC_LEN_OFF] = mac_len;
    uint32_t sum = 0;
    for (uint8_t i = 0; i < (uint8_t)(mac_len - 2u); i++) {{
        sum += raw[i];
    }}
    raw[BQ27Z561_MAC_CSUM_OFF] = (uint8_t)(~sum & 0xFFu);
}}

static void test_bq27z561_mac_and_cell_vendor(void) {{
    uint8_t raw[BQ27Z561_MAC_RAW_LEN];
    struct bq_mac_block blk;

    /* All 12 K90 bq27z561.ko jump-table letters 'A'..'L' map to exact cell vendors. */
    const struct {{
        uint8_t code;
        enum bq_cell_vendor vendor;
        const char *name;
    }} cases[] = {{
        {{ 'A', BQ_CELL_SAMSUNG,   "samsung" }},
        {{ 'B', BQ_CELL_SONY,      "sony" }},
        {{ 'C', BQ_CELL_SANYO,     "sanyo" }},
        {{ 'D', BQ_CELL_LG,        "lg" }},
        {{ 'E', BQ_CELL_PANASONIC, "panasonic" }},
        {{ 'F', BQ_CELL_ATL,       "atl" }},
        {{ 'G', BQ_CELL_BYD,       "byd" }},
        {{ 'H', BQ_CELL_TWS,       "tws" }},
        {{ 'I', BQ_CELL_LISHEN,    "lishen" }},
        {{ 'J', BQ_CELL_COSLIGHT,  "coslight" }},
        {{ 'K', BQ_CELL_DEFAULT,   "default" }},
        {{ 'L', BQ_CELL_LWN,       "lwn" }},
    }};
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {{
        uint8_t pay[4] = {{ 'X', cases[i].code, '1', '0' }};
        build_mac_raw(BQ27Z561_MAC_CMD_CELL_VENDOR, pay, 4u, raw);
        assert(bq27z561_mac_validate(BQ27Z561_MAC_CMD_CELL_VENDOR, raw, &blk));
        assert(blk.valid && blk.data_len == 4u && blk.data[1] == cases[i].code);
        enum bq_cell_vendor v = bq27z561_decode_cell_vendor(&blk);
        assert(v == cases[i].vendor);
        assert(strcmp(bq27z561_cell_vendor_name(v), cases[i].name) == 0);
    }}

    /* Out-of-table letter ('M', '0', 0xFF) fails closed to BQ_CELL_UNKNOWN. */
    uint8_t pay_bad[4] = {{ 'X', 'M', '1', '0' }};
    build_mac_raw(BQ27Z561_MAC_CMD_CELL_VENDOR, pay_bad, 4u, raw);
    assert(bq27z561_mac_validate(BQ27Z561_MAC_CMD_CELL_VENDOR, raw, &blk));
    assert(bq27z561_decode_cell_vendor(&blk) == BQ_CELL_UNKNOWN);
    assert(strcmp(bq27z561_cell_vendor_name(BQ_CELL_UNKNOWN), "unknown") == 0);

    /* Short payload (< 2 bytes) cannot decode cell vendor. */
    uint8_t pay_short[1] = {{ 'F' }};
    build_mac_raw(BQ27Z561_MAC_CMD_CELL_VENDOR, pay_short, 1u, raw);
    assert(bq27z561_mac_validate(BQ27Z561_MAC_CMD_CELL_VENDOR, raw, &blk));
    assert(bq27z561_decode_cell_vendor(&blk) == BQ_CELL_UNKNOWN);

    /* Checksum mismatch, echoed subcmd mismatch, and invalid length bounds are rejected. */
    uint8_t pay_atl[4] = {{ '0', 'F', '2', '5' }};
    build_mac_raw(BQ27Z561_MAC_CMD_CELL_VENDOR, pay_atl, 4u, raw);
    raw[BQ27Z561_MAC_CSUM_OFF] ^= 0x01u;
    assert(!bq27z561_mac_validate(BQ27Z561_MAC_CMD_CELL_VENDOR, raw, &blk) && !blk.valid);

    build_mac_raw(BQ27Z561_MAC_CMD_DEVICE_NAME, pay_atl, 4u, raw);
    assert(!bq27z561_mac_validate(BQ27Z561_MAC_CMD_CELL_VENDOR, raw, &blk));

    build_mac_raw(BQ27Z561_MAC_CMD_CELL_VENDOR, pay_atl, 4u, raw);
    raw[BQ27Z561_MAC_LEN_OFF] = 3u;
    assert(!bq27z561_mac_validate(BQ27Z561_MAC_CMD_CELL_VENDOR, raw, &blk));
    raw[BQ27Z561_MAC_LEN_OFF] = 37u;
    assert(!bq27z561_mac_validate(BQ27Z561_MAC_CMD_CELL_VENDOR, raw, &blk));

    /* 0x004A DeviceName ASCII decode + non-ASCII rejection. */
    const uint8_t dname[8] = {{ 'N', 'V', 'T', '7', '1', '0', '0', 0 }};
    build_mac_raw(BQ27Z561_MAC_CMD_DEVICE_NAME, dname, 8u, raw);
    assert(bq27z561_mac_validate(BQ27Z561_MAC_CMD_DEVICE_NAME, raw, &blk));
    char out_name[9];
    assert(bq27z561_decode_device_name(&blk, out_name));
    assert(strcmp(out_name, "NVT7100") == 0);
    /* Wrong subcmd cannot pass device_name decoder. */
    assert(bq27z561_decode_cell_vendor(&blk) == BQ_CELL_UNKNOWN);

    const uint8_t bad_ascii[4] = {{ 'A', 0xFFu, 'B', 0 }};
    build_mac_raw(BQ27Z561_MAC_CMD_DEVICE_NAME, bad_ascii, 4u, raw);
    assert(bq27z561_mac_validate(BQ27Z561_MAC_CMD_DEVICE_NAME, raw, &blk));
    assert(!bq27z561_decode_device_name(&blk, out_name) && out_name[0] == '\\0');
}}

static void test_cp_readonly_probe(void) {{
    /* HWID address rule: only (valid && hwid0==3 && hwid7==0x10004) shifts 0x6e -> 0x6f. */
    assert(cp_probe_expected_i2c_addr(false, 3u, 0x10004u) == CP_I2C_ADDR_DEFAULT);
    assert(cp_probe_expected_i2c_addr(true, 2u, 0x10004u) == CP_I2C_ADDR_DEFAULT);
    assert(cp_probe_expected_i2c_addr(true, 3u, 0x10003u) == CP_I2C_ADDR_DEFAULT);
    assert(cp_probe_expected_i2c_addr(true, 3u, 0x10004u) == CP_I2C_ADDR_ALT_HWID);

    /* SC8585 awake, disabled, mode 2 (DIV2). */
    struct cp_readonly_raw raw;
    struct cp_probe_result res;
    memset(&raw, 0, sizeof(raw));
    raw.nlpm_gpio110_known = true;
    raw.nlpm_gpio110_high = true;
    raw.int_gpio68_known = true;
    raw.int_gpio68_high = true;
    raw.id_acked = true;
    raw.i2c_addr = CP_I2C_ADDR_DEFAULT;
    raw.reg_6e_id = CP_CHIP_ID_SC8585;
    raw.enable_reg_ok = true;
    raw.enable_reg_val = 0x00u; /* SC bit 7 = 0 */
    raw.mode_reg_ok = true;
    raw.mode_reg_val = 0xFAu;   /* low 3 bits = 2 */
    cp_probe_decode_readonly(&raw, &res);
    assert(res.status == CP_PROBE_READY_IDENTIFIED);
    assert(res.chip == CP_CHIP_SC8585 && strcmp(cp_chip_name(res.chip), "sc8585") == 0);
    assert(cp_enable_read_reg_for(res.chip) == CP_REG_SC_CHG_CTRL);
    assert(res.chg_enabled_valid && !res.chg_enabled);
    assert(res.work_mode_valid && res.work_mode == 2u);

    /* SC8581 enabled (bit 7 = 1). */
    raw.reg_6e_id = CP_CHIP_ID_SC8581;
    raw.enable_reg_val = 0x80u;
    cp_probe_decode_readonly(&raw, &res);
    assert(res.status == CP_PROBE_READY_IDENTIFIED && res.chip == CP_CHIP_SC8581);
    assert(res.chg_enabled);

    /* SY6541 uses reg 0x0a bit 1 (NOT bit 7!). */
    raw.reg_6e_id = CP_CHIP_ID_SY6541;
    raw.enable_reg_val = 0x80u; /* bit 7 set, bit 1 clear -> disabled on SY6541 */
    cp_probe_decode_readonly(&raw, &res);
    assert(res.status == CP_PROBE_READY_IDENTIFIED && res.chip == CP_CHIP_SY6541);
    assert(cp_enable_read_reg_for(res.chip) == CP_REG_SY_CHG_STAT);
    assert(!res.chg_enabled);
    raw.enable_reg_val = 0x02u; /* bit 1 set -> enabled on SY6541 */
    cp_probe_decode_readonly(&raw, &res);
    assert(res.chg_enabled);

    /* SC8561 identification. */
    raw.reg_6e_id = CP_CHIP_ID_SC8561;
    cp_probe_decode_readonly(&raw, &res);
    assert(res.status == CP_PROBE_READY_IDENTIFIED && res.chip == CP_CHIP_SC8561);

    /* NACK with GPIO110 LOW -> classified as LPM without touching GPIO110. */
    memset(&raw, 0, sizeof(raw));
    raw.nlpm_gpio110_known = true;
    raw.nlpm_gpio110_high = false;
    raw.id_acked = false;
    cp_probe_decode_readonly(&raw, &res);
    assert(res.status == CP_PROBE_LPM_GPIO110_LOW && res.chip == CP_CHIP_UNKNOWN);

    /* NACK with GPIO110 HIGH -> NACK_AWAKE. */
    raw.nlpm_gpio110_high = true;
    cp_probe_decode_readonly(&raw, &res);
    assert(res.status == CP_PROBE_NACK_AWAKE && res.chip == CP_CHIP_UNKNOWN);

    /* Unknown chip ID (e.g. 0x00 or 0xFF) fails closed. */
    raw.id_acked = true;
    raw.reg_6e_id = 0xFFu;
    cp_probe_decode_readonly(&raw, &res);
    assert(res.status == CP_PROBE_UNKNOWN_ID && res.chip == CP_CHIP_UNKNOWN);

    /* Known chip ID with failed enable/mode status read fails closed. */
    raw.reg_6e_id = CP_CHIP_ID_SC8585;
    raw.enable_reg_ok = true;
    raw.mode_reg_ok = false;
    cp_probe_decode_readonly(&raw, &res);
    assert(res.status == CP_PROBE_STATUS_READ_FAIL && res.chip == CP_CHIP_SC8585);
}}

static void test_fixed_9v_buck_eligibility(void) {{
    struct charger_fixed_9v_pdo pdos[4] = {{
        {{ 5000u, 5000u, 3000u }},
        {{ 9000u, 9000u, 3000u }},
        {{ 15000u, 15000u, 3000u }},
        {{ 3300u, 11000u, 5000u }}, /* PPS APDO: min != max, must NOT match fixed 9V */
    }};
    struct charger_fixed_9v_eval ev;

    /* Happy path: XM_PD_VERIFY (11), 25 C, no fault, antiburn ok, VBUS 8950 mV confirmed. */
    charger_fixed_9v_evaluate(11u, pdos, 4u, true, 2500, false, true, false, 8950u, true, &ev);
    assert(ev.eligible && ev.vbus_confirmed && ev.pdo_slot == 1u);
    assert(ev.target_icl_ma == 1600u && ev.target_ichg_ma == 3000u);

    /* Before 9V negotiation (VBUS still 5000 mV): eligible=true, vbus_confirmed=false! */
    charger_fixed_9v_evaluate(10u, pdos, 4u, true, 2500, false, true, false, 5020u, true, &ev);
    assert(ev.eligible && !ev.vbus_confirmed && ev.pdo_slot == 1u);

    /* Lower 9V PDO current (1200 mA) clamps target_icl_ma to 1200 mA. */
    struct charger_fixed_9v_pdo low9v[2] = {{
        {{ 5000u, 5000u, 2000u }},
        {{ 9000u, 9000u, 1200u }},
    }};
    charger_fixed_9v_evaluate(12u, low9v, 2u, true, 2500, false, true, false, 9000u, true, &ev);
    assert(ev.eligible && ev.vbus_confirmed && ev.target_icl_ma == 1200u);

    /* PPS APDO spanning 9000 mV (min=3300, max=11000) must NOT match fixed 9000 mV PDO. */
    struct charger_fixed_9v_pdo pps_only[2] = {{
        {{ 5000u, 5000u, 3000u }},
        {{ 3300u, 11000u, 5000u }},
    }};
    charger_fixed_9v_evaluate(12u, pps_only, 2u, true, 2500, false, true, false, 9000u, true, &ev);
    assert(!ev.eligible && !ev.vbus_confirmed);

    /* Safety blocks: missing temp, >=48C hot zone, <-9C cold zone, fault, antiburn, battery_only, non-PD type. */
    charger_fixed_9v_evaluate(11u, pdos, 4u, false, 2500, false, true, false, 9000u, true, &ev);
    assert(!ev.eligible);
    charger_fixed_9v_evaluate(11u, pdos, 4u, true, 4800, false, true, false, 9000u, true, &ev);
    assert(!ev.eligible);
    charger_fixed_9v_evaluate(11u, pdos, 4u, true, -901, false, true, false, 9000u, true, &ev);
    assert(!ev.eligible);
    charger_fixed_9v_evaluate(11u, pdos, 4u, true, 2500, true, true, false, 9000u, true, &ev);
    assert(!ev.eligible);
    charger_fixed_9v_evaluate(11u, pdos, 4u, true, 2500, false, false, false, 9000u, true, &ev);
    assert(!ev.eligible);
    charger_fixed_9v_evaluate(11u, pdos, 4u, true, 2500, false, true, true, 9000u, true, &ev);
    assert(!ev.eligible);
    charger_fixed_9v_evaluate(3u /* DCP */, pdos, 4u, true, 2500, false, true, false, 9000u, true, &ev);
    assert(!ev.eligible);

    /* VBUS out of 8200..9800 mV window (e.g. 10200 mV) is NOT confirmed. */
    charger_fixed_9v_evaluate(11u, pdos, 4u, true, 2500, false, true, false, 10200u, true, &ev);
    assert(ev.eligible && !ev.vbus_confirmed);
}}

static void test_cp_adc_and_status_decoders(void) {{
    int32_t val = -1;
    uint8_t reg = 0u;

    /* Chip-aware channel-to-register mapping: SC allows 0..8; SY allows 0..5 & 8 (TDIE 0x27), rejects IBAT/TBAT. */
    assert(cp_adc_reg_for_chan(CP_CHIP_SC8585, CP_ADC_IBUS, &reg) && reg == 0x17u);
    assert(cp_adc_reg_for_chan(CP_CHIP_SC8585, CP_ADC_VBUS, &reg) && reg == 0x19u);
    assert(cp_adc_reg_for_chan(CP_CHIP_SC8585, CP_ADC_VBAT, &reg) && reg == 0x21u);
    assert(cp_adc_reg_for_chan(CP_CHIP_SC8585, CP_ADC_IBAT, &reg) && reg == 0x23u);
    assert(cp_adc_reg_for_chan(CP_CHIP_SC8585, CP_ADC_TBAT, &reg) && reg == 0x25u);
    assert(cp_adc_reg_for_chan(CP_CHIP_SC8585, CP_ADC_TDIE, &reg) && reg == 0x27u);
    assert(cp_adc_reg_for_chan(CP_CHIP_SY6541, CP_ADC_IBUS, &reg) && reg == 0x17u);
    assert(cp_adc_reg_for_chan(CP_CHIP_SY6541, CP_ADC_VBAT, &reg) && reg == 0x21u);
    assert(cp_adc_reg_for_chan(CP_CHIP_SY6541, CP_ADC_TDIE, &reg) && reg == 0x27u);
    assert(!cp_adc_reg_for_chan(CP_CHIP_SY6541, CP_ADC_IBAT, &reg) && reg == 0u);
    assert(!cp_adc_reg_for_chan(CP_CHIP_SY6541, CP_ADC_TBAT, &reg) && reg == 0u);
    assert(!cp_adc_reg_for_chan(CP_CHIP_UNKNOWN, CP_ADC_VBUS, &reg));
    assert(!cp_adc_reg_for_chan(CP_CHIP_SC8585, CP_ADC_CHAN_COUNT, &reg));
    assert(!cp_adc_reg_for_chan(CP_CHIP_SC8585, CP_ADC_VBUS, NULL));

    /* SC8585 vs SC8581/SC8561 IBUS scaling (1.875 vs 1.5625 mA/LSB). */
    assert(cp_adc_decode_bytes(CP_CHIP_SC8585, CP_ADC_IBUS, 0x03u, 0xE8u, &val) && val == 1875);
    assert(cp_adc_decode_bytes(CP_CHIP_SC8581, CP_ADC_IBUS, 0x03u, 0xE8u, &val) && val == 1562);
    assert(cp_adc_decode_bytes(CP_CHIP_SC8561, CP_ADC_IBUS, 0x03u, 0xE8u, &val) && val == 1562);

    /* SC8585 VBUS (6.25 mV/LSB), VBAT (1.25 mV/LSB), IBAT (3.125 mA/LSB), TBAT, TDIE (0.5 C/LSB). */
    assert(cp_adc_decode_bytes(CP_CHIP_SC8585, CP_ADC_VBUS, 0x05u, 0xA0u, &val) && val == 9000);
    assert(cp_adc_decode_bytes(CP_CHIP_SC8585, CP_ADC_VUSB, 0x03u, 0x20u, &val) && val == 5000);
    assert(cp_adc_decode_bytes(CP_CHIP_SC8585, CP_ADC_VBAT, 0x0Cu, 0xE4u, &val) && val == 4125);
    assert(cp_adc_decode_bytes(CP_CHIP_SC8585, CP_ADC_IBAT, 0x03u, 0xE8u, &val) && val == 3125);
    assert(cp_adc_decode_bytes(CP_CHIP_SC8585, CP_ADC_TBAT, 0x04u, 0x00u, &val) && val == 100);
    assert(cp_adc_decode_bytes(CP_CHIP_SC8585, CP_ADC_TDIE, 0x00u, 0x5Au, &val) && val == 45);

    /* SY6541: IBUS (0.732), VBUS (1.1718), VBAT (0.22), TDIE (0.495 - 40); IBAT/TBAT unsupported. */
    assert(cp_adc_decode_bytes(CP_CHIP_SY6541, CP_ADC_IBUS, 0x03u, 0xE8u, &val) && val == 732);
    assert(cp_adc_decode_bytes(CP_CHIP_SY6541, CP_ADC_VBUS, 0x1Eu, 0x00u, &val) && val == 8999);
    assert(cp_adc_decode_bytes(CP_CHIP_SY6541, CP_ADC_VBAT, 0x49u, 0x00u, &val) && val == 4111);
    assert(cp_adc_decode_bytes(CP_CHIP_SY6541, CP_ADC_TDIE, 0x00u, 0xC8u, &val) && val == 59);
    assert(cp_adc_decode_bytes(CP_CHIP_SY6541, CP_ADC_TDIE, 0x00u, 0x00u, &val) && val == -40);
    assert(!cp_adc_decode_bytes(CP_CHIP_SY6541, CP_ADC_IBAT, 0x01u, 0x00u, &val));
    assert(!cp_adc_decode_bytes(CP_CHIP_SY6541, CP_ADC_TBAT, 0x01u, 0x00u, &val));

    /* Unknown chip or out-of-range channel fails closed. */
    assert(!cp_adc_decode_bytes(CP_CHIP_UNKNOWN, CP_ADC_VBUS, 0x01u, 0x00u, &val));
    assert(!cp_adc_decode_bytes(CP_CHIP_SC8585, CP_ADC_CHAN_COUNT, 0x01u, 0x00u, &val));

    /* reg 0x0a errorhl (bit 4 high checked before bit 3 low). */
    assert(cp_decode_errorhl_stat(0x00u) == CP_ERRORHL_NONE);
    assert(cp_decode_errorhl_stat(0x10u) == CP_ERRORHL_HIGH);
    assert(cp_decode_errorhl_stat(0x08u) == CP_ERRORHL_LOW);
    assert(cp_decode_errorhl_stat(0x18u) == CP_ERRORHL_HIGH);

    /* reg 0x10 int_stat: type 0..5 -> bits 5..0 (type 5 = bit 0 USB_PRESENT). */
    bool bit = false;
    assert(cp_decode_int_stat_bit(0x01u, 5u, &bit) && bit);
    assert(cp_decode_int_stat_bit(0x20u, 0u, &bit) && bit);
    assert(cp_decode_int_stat_bit(0x20u, 5u, &bit) && !bit);
    assert(!cp_decode_int_stat_bit(0xFFu, 6u, &bit));
}}

static void test_dual_ntc_antiburn(void) {{
    struct charger_antiburn_state st;
    struct charger_antiburn_input in;
    struct charger_antiburn_decision dec;

    /* 1. Baseline sample establishes history but blocks HV until 2nd sample confirms rate. */
    charger_antiburn_init(&st);
    memset(&in, 0, sizeof(in));
    in.ntc_valid[0] = true; in.ntc_mc[0] = 30000; in.ntc_ms[0] = 1000ULL;
    in.ntc_valid[1] = true; in.ntc_mc[1] = 30000; in.ntc_ms[1] = 1000ULL;
    in.board_valid = true;  in.board_mc = 32000;
    in.usb_online = true;
    charger_antiburn_step(&st, &in, &dec);
    assert(!dec.active && !dec.hv_allowed && !dec.rate_valid && dec.hot_channel == 0u);

    /* 2nd valid sample 1000 ms later at steady 30 C unlocks hv_allowed. */
    in.ntc_ms[0] = 2000ULL;
    in.ntc_ms[1] = 2000ULL;
    charger_antiburn_step(&st, &in, &dec);
    assert(!dec.active && dec.hv_allowed && dec.rate_valid && dec.hot_rate_cs == 0);

    /* 2. Equal temperature selects ch0; hotter ch1 selects ch1. */
    in.ntc_mc[1] = 31000;
    in.ntc_ms[0] = 3000ULL;
    in.ntc_ms[1] = 3000ULL;
    charger_antiburn_step(&st, &in, &dec);
    assert(!dec.active && dec.hv_allowed && dec.hot_channel == 1u && dec.hot_temp_c == 31);

    /* 3. Board combination rule (0xe54 b.le): T=60 C, B=51 C does NOT trigger; B=50 C DOES trigger. */
    charger_antiburn_init(&st);
    in.ntc_mc[0] = 60000; in.ntc_ms[0] = 1000ULL;
    in.ntc_mc[1] = 58000; in.ntc_ms[1] = 1000ULL;
    in.board_mc = 51000;
    charger_antiburn_step(&st, &in, &dec);
    assert(!dec.active);
    in.ntc_ms[0] = 2000ULL; in.ntc_ms[1] = 2000ULL;
    in.board_mc = 50000;
    charger_antiburn_step(&st, &in, &dec);
    assert(dec.active && !dec.hv_allowed && dec.trigger_reason == CHARGER_ANTIBURN_BOARD_COMB);

    /* 4. Recovery blocks while OTG/CID active, T >= 55 C, or sensor missing; clears only when all safe. */
    in.ntc_mc[0] = 55000; in.ntc_ms[0] = 3000ULL;
    in.ntc_mc[1] = 54000; in.ntc_ms[1] = 3000ULL;
    charger_antiburn_step(&st, &in, &dec);
    assert(dec.active); /* T == 55 is NOT < 55 */

    in.ntc_mc[0] = 50000; in.ntc_ms[0] = 4000ULL;
    in.ntc_mc[1] = 49000; in.ntc_ms[1] = 4000ULL;
    in.cid_present = true;
    charger_antiburn_step(&st, &in, &dec);
    assert(dec.active); /* CID blocks recovery */

    in.cid_present = false;
    in.otg_active = true;
    in.ntc_ms[0] = 5000ULL; in.ntc_ms[1] = 5000ULL;
    charger_antiburn_step(&st, &in, &dec);
    assert(dec.active); /* OTG blocks recovery */

    in.otg_active = false;
    in.ntc_valid[1] = false; /* Missing 2nd NTC blocks recovery */
    in.ntc_ms[0] = 6000ULL;
    charger_antiburn_step(&st, &in, &dec);
    assert(dec.active);

    /* Stale delta (>5000 ms) resets baseline and cannot clear latch via 0 rate. */
    in.ntc_valid[1] = true;
    in.ntc_ms[0] = 20000ULL; in.ntc_ms[1] = 20000ULL;
    charger_antiburn_step(&st, &in, &dec);
    assert(dec.active && !dec.rate_valid && !dec.hv_allowed);

    /* Stale cooler NTC1 (>5000 ms) while hotter NTC0 is fresh still blocks recovery. */
    in.ntc_mc[0] = 50000; in.ntc_ms[0] = 21000ULL;
    in.ntc_mc[1] = 48000; in.ntc_ms[1] = 26000ULL; /* 6000 ms > 5000 ms stale on cooler ch1 */
    charger_antiburn_step(&st, &in, &dec);
    assert(dec.active && !dec.hv_allowed);

    /* Next valid 1000 ms sample on both channels clears latch, resets baselines, and keeps hv_allowed=false. */
    in.ntc_ms[0] = 22000ULL; in.ntc_ms[1] = 27000ULL;
    charger_antiburn_step(&st, &in, &dec);
    assert(!dec.active && !dec.hv_allowed && dec.trigger_reason == CHARGER_ANTIBURN_NONE);
    assert(!st.has_prev[0] && !st.has_prev[1]);

    /* Post-recovery tick 1 re-establishes baselines (hv_allowed still false); tick 2 enables hv_allowed. */
    in.ntc_ms[0] = 23000ULL; in.ntc_ms[1] = 28000ULL;
    charger_antiburn_step(&st, &in, &dec);
    assert(!dec.active && !dec.hv_allowed && st.has_prev[0] && st.has_prev[1]);
    in.ntc_ms[0] = 24000ULL; in.ntc_ms[1] = 29000ULL;
    charger_antiburn_step(&st, &in, &dec);
    assert(!dec.active && dec.hv_allowed);

    /* 5. Rate combination rule: T >= 35 C & R >= 4 C/s triggers; cold ambient 5->35 C in 3 s does NOT. */
    charger_antiburn_init(&st);
    memset(&in, 0, sizeof(in));
    in.usb_online = true; in.board_valid = true; in.board_mc = 30000;
    in.ntc_valid[0] = true; in.ntc_mc[0] = 5000;  in.ntc_ms[0] = 1000ULL;
    in.ntc_valid[1] = true; in.ntc_mc[1] = 5000;  in.ntc_ms[1] = 1000ULL;
    charger_antiburn_step(&st, &in, &dec);
    in.ntc_mc[0] = 35000; in.ntc_ms[0] = 4000ULL; /* (35 - 25) * 1000 / 3000 = 3 C/s < 4 */
    in.ntc_mc[1] = 35000; in.ntc_ms[1] = 4000ULL;
    charger_antiburn_step(&st, &in, &dec);
    assert(!dec.active && dec.hot_rate_cs == 3);

    in.ntc_mc[0] = 39000; in.ntc_ms[0] = 5000ULL; /* (39 - 35) * 1000 / 1000 = 4 C/s >= 4 */
    in.ntc_mc[1] = 36000; in.ntc_ms[1] = 5000ULL;
    charger_antiburn_step(&st, &in, &dec);
    assert(dec.active && dec.trigger_reason == CHARGER_ANTIBURN_RATE_COMB && dec.hot_rate_cs == 4);

    /* 6. Single working NTC at >= 65 C still triggers fail-safe protection even when the other NTC failed. */
    charger_antiburn_init(&st);
    memset(&in, 0, sizeof(in));
    in.usb_online = true;
    in.ntc_valid[0] = false;
    in.ntc_valid[1] = true; in.ntc_mc[1] = 65000; in.ntc_ms[1] = 1000ULL;
    charger_antiburn_step(&st, &in, &dec);
    assert(dec.active && !dec.hv_allowed && dec.trigger_reason == CHARGER_ANTIBURN_TEMP_HIGH && dec.hot_channel == 1u);
}}

static void test_chls_policy_evaluator(void) {{
    struct charger_chls_eval ev;

    /* Disabled / unwritten / 100% -> no hold. */
    charger_chls_evaluate(false, 80u, 0x02u, 90, true, false, &ev);
    assert(!ev.inhibit_charging && !ev.suspend_input && !ev.limit_active && ev.reason == CHARGER_HOLD_NONE);
    charger_chls_evaluate(true, 0u, 0x00u, 90, true, false, &ev);
    assert(!ev.inhibit_charging && !ev.limit_active);
    charger_chls_evaluate(true, 100u, 0x00u, 100, true, false, &ev);
    assert(!ev.inhibit_charging && !ev.limit_active);

    /* Active 80% limit: below 80% allows charging; >= 80% inhibits charging while preserving INPUT_SUSPEND=0. */
    charger_chls_evaluate(true, 80u, 0x02u, 79, true, false, &ev);
    assert(ev.limit_active && !ev.inhibit_charging && !ev.suspend_input && !ev.drain_requested);

    charger_chls_evaluate(true, 80u, 0x02u, 80, true, false, &ev);
    assert(ev.limit_active && ev.inhibit_charging && !ev.suspend_input && ev.reason == CHARGER_HOLD_CHLS_LIMIT);

    /* Drain bit recorded in telemetry without suspending AC input. */
    charger_chls_evaluate(true, 85u, 0x03u, 87, true, false, &ev);
    assert(ev.limit_active && ev.inhibit_charging && !ev.suspend_input && ev.drain_requested);

    /* Detached: limit remains active metadata, no hold needed. */
    charger_chls_evaluate(true, 80u, 0x02u, 85, false, false, &ev);
    assert(ev.limit_active && !ev.inhibit_charging && !ev.suspend_input);

    /* battery_only takes strict precedence and suspends input too. */
    charger_chls_evaluate(true, 80u, 0x02u, 50, true, true, &ev);
    assert(ev.inhibit_charging && ev.suspend_input && ev.reason == CHARGER_HOLD_BATTERY_ONLY);
}}

int main(void) {{
    test_bq27z561_mac_and_cell_vendor();
    test_cp_readonly_probe();
    test_fixed_9v_buck_eligibility();
    test_cp_adc_and_status_decoders();
    test_dual_ntc_antiburn();
    test_chls_policy_evaluator();
    puts("PASS: Annibale charger Stage 2 probe, CP ADC, antiburn, fixed-9V & CHLS policy tests passed");
    return 0;
}}
"""


def main() -> None:
    with tempfile.TemporaryDirectory(prefix="test-annibale-charger-probe-") as td:
        td_path = Path(td)
        for lang, compiler, std, ext in [
            ("C11", "clang", "-std=c11", ".c"),
            ("C++17", "clang++", "-std=c++17", ".cpp"),
        ]:
            src = td_path / f"probe_test{ext}"
            exe = td_path / f"probe_test_{lang.replace('+', 'p')}"
            src.write_text(TEST_SRC)
            subprocess.run(
                [
                    compiler,
                    std,
                    "-fsanitize=address,undefined",
                    "-fno-omit-frame-pointer",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    "-Wshadow",
                    str(src),
                    "-o",
                    str(exe),
                ],
                check=True,
            )
            subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    main()
