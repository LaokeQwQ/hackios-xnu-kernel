/* Mock BQ27Z561 GPIO data and optional QBG fallback for the battery host suites. */
static uint32_t saved_cfg[2], saved_io[2], input_cfg[2];
static uint32_t dwc3[0x200];
static uintptr_t dwc3_dev = (uintptr_t)dwc3;
static uint16_t readings[8] = {60, 3900, (uint16_t)-200, 2981, 3600, 6000, 6000, 10};
static unsigned completed = 8, reads, restores, charging_calls, word_reads;
static unsigned glitch[8];          /* reads of the gauge's word i that come as 0xffff before its value */
static uint32_t gauge_ffff;
static unsigned soh_reads, soh_glitches;
static uint16_t soh_word = 92;
static bool soh_ack = true;
static bool qbg_ok;
static uint16_t qbg_soc = 65, qbg_mv = 4100;
static uint32_t rd(unsigned, unsigned off) { return off == 4 ? 1 : 0; }
static void wr(unsigned, unsigned, uint32_t) { restores++; }
static void line(unsigned, bool) {}
static bool read_word(uint8_t reg, uint16_t *value) {
    if (reg == 0x2e) {
        assert(reads == 8);
        soh_reads++;
        *value = soh_word;
        if (soh_glitches) { soh_glitches--; *value = 0xffff; }
        return soh_ack;
    }
    const uint8_t expected[] = {0x2c, 0x08, 0x0c, 0x06, 0x10, 0x12, 0x3c, 0x2a};
    unsigned i = reads;
    if (reads > 0 && reg == expected[reads - 1]) {
        i = reads - 1;                  /* the same word again */
    } else {
        assert(reads < 8 && reg == expected[reads]);
        if (reads == completed) { *value = 0xffff; return false; }
        reads++;
    }
    word_reads++;
    if (glitch[i]) { glitch[i]--; *value = 0xffff; } else { *value = readings[i]; }
    return true;
}
static struct QbgModule { bool found; } qbg_mod = {true};
static bool spmi_read_reg(QbgModule *, unsigned reg, uint8_t *byte) {
    if (!qbg_ok) return false;
    uint16_t voltage = (qbg_mv * 10000000ULL + 1953124) / 1953125;
    uint16_t current = static_cast<uint16_t>(-4097);
    switch (reg) {
    case 0xa0: *byte = voltage; break;
    case 0xa1: *byte = voltage >> 8; break;
    case 0xa4: *byte = current; break;
    case 0xa5: *byte = current >> 8; break;
    case 0xb0: *byte = qbg_soc; break;
    default: assert(false);
    }
    return true;
}

/* Emulate only wire delivery and the DSP acknowledgement boundary. */
#ifdef HAS_W62
enum class StopReply { None, Applied, Refused, Reconnect };
static StopReply stop_reply;
#endif
static charge_limits last_limits;
static bool last_limits_given;
static std::vector<std::pair<uint32_t, int32_t>> replies;
void annibale_pmic_glink_rx(const void *data, uint32_t len);
static void deliver_reply(uint32_t op, uint32_t property, uint32_t result, int32_t value, uint32_t owner = 32778u) {
#ifdef SPLIT_CHARGER_STAGE1
    uint32_t seq = ++pmic_glink_state.seq;
    if (owner == 32778u) {
        pmic_glink_state.pending = {true, false, pmic_glink_state.glink_gen, op, property, seq, 0, 0};
    }
    uint32_t message[70] = {owner, 1, op, property, result, seq, (uint32_t)value};
    if (property == 0x21011) {
        message[6] = 5000; message[7] = 5000; message[8] = (uint32_t)value;
        if (value == 90002000) {
            message[8] = 3000;
            message[9] = 9000; message[10] = 9000; message[11] = 2000;
        }
    }
    annibale_pmic_glink_rx(message, sizeof(message));
    pmic_glink_state.pending.active = false;
#else
    uint32_t message[70] = {owner, 1, op, property, result, 7, (uint32_t)value};
    if (property == 0x21011) { message[6] = 5000; message[7] = 5000; message[8] = (uint32_t)value; }
    annibale_pmic_glink_rx(message, sizeof(message));
#endif
}
static void stub_poll_and_control(const charge_limits *limits) {
    charging_calls++; last_limits_given = limits != nullptr;
    if (limits) last_limits = *limits;
#ifdef HAS_W62
    if (limits && stop_reply != StopReply::None) {
        if (stop_reply == StopReply::Reconnect) pmic_glink_state.glink_gen++;
        pmic_glink_state.stop_unconfirmed = stop_reply == StopReply::Refused;
        pmic_glink_state.applied_set = !pmic_glink_state.stop_unconfirmed;
        pmic_glink_state.applied_gen = pmic_glink_state.glink_gen;
        pmic_glink_state.applied = *limits;
    }
#endif
    for (const auto &[property, value] : replies) {
        deliver_reply(1, property, 0, value);
    }
}
