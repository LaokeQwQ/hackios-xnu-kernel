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
