/* The microphones' hardware: the DSP's clocks and power, the pins and the VA macro. Included by annibale_mic.c. */

/* ---- LPASS PRM Voting, DMIC Pins & VA Macro Setup ---------------------------------------------- */

static bool
mic_prm_vote_hw_core(uint32_t core_id, bool on, const char *descr)
{
	struct mic_pkt p;
	uint32_t rop = 0;

	mpkt_begin(&p, OUR_MIC_PORT, PRM_IID, on ? PRM_CMD_REQUEST_HW_RSC : PRM_CMD_RELEASE_HW_RSC);
	uint32_t cmd = mpkt_cmd_begin(&p);
	uint32_t at = mpkt_param_begin(&p, PRM_IID, PARAM_ID_RSC_HW_CORE);
	mpkt_put32(&p, core_id);
	mpkt_set32(&p, at + 8, p.len - at - 16u);
	mpkt_cmd_end(&p, cmd);
	mpkt_finish(&p);
	return annibale_audio_reach_send_cmd(p.buf, p.len, descr, &rop, NULL, 0) &&
	    rop == (on ? PRM_CMD_RSP_REQUEST_HW_RSC : PRM_CMD_RSP_RELEASE_HW_RSC);
}

/* q6prm_set_lpass_clock(): 0 Hz releases the clock, by its id alone. */
static bool
mic_prm_set_clk(uint32_t clk_id, uint32_t freq_hz, const char *descr)
{
	struct mic_pkt p;
	uint32_t rop = 0;

	mpkt_begin(&p, OUR_MIC_PORT, PRM_IID, freq_hz != 0 ? PRM_CMD_REQUEST_HW_RSC : PRM_CMD_RELEASE_HW_RSC);
	uint32_t cmd = mpkt_cmd_begin(&p);
	uint32_t at = mpkt_param_begin(&p, PRM_IID, PARAM_ID_RSC_AUDIO_HW_CLK);
	mpkt_put32(&p, 1u);
	mpkt_put32(&p, clk_id);
	if (freq_hz != 0) {
		mpkt_put32(&p, freq_hz);
		mpkt_put32(&p, Q6PRM_LPASS_CLK_SRC_INT);
		mpkt_put32(&p, Q6PRM_LPASS_CLK_ROOT_DEF);
	}
	mpkt_set32(&p, at + 8, p.len - at - 16u);
	mpkt_cmd_end(&p, cmd);
	mpkt_finish(&p);
	return annibale_audio_reach_send_cmd(p.buf, p.len, descr, &rop, NULL, 0) &&
	    rop == (freq_hz != 0 ? PRM_CMD_RSP_REQUEST_HW_RSC : PRM_CMD_RSP_RELEASE_HW_RSC);
}

static bool
mic_configure_dmic_pins(void)
{
	static const unsigned en_pins[] = { PIN_DMIC23_EN, PIN_DMIC01_EN };
	static const struct {
		unsigned pin;
		bool is_clk;
	} lpi_dmic_pins[] = {
		{ 6u, true }, { 7u, false },
		{ 8u, true }, { 9u, false },
		{ 12u, true }, { 13u, false },
		{ 17u, true }, { 18u, false }, /* dmic67 pair, present in the K90 dts */
	};

	if (tlmm_base == 0) {
		tlmm_base = ml_io_map(TLMM_PHYS, TLMM_SIZE);
	}
	if (tlmm_base == 0) {
		say("TLMM mapping failed\n");
		return false;
	}
	for (unsigned i = 0; i < sizeof(en_pins) / sizeof(en_pins[0]); i++) {
		vm_offset_t cfg_reg = tlmm_base + 0x1000UL * en_pins[i];
		vm_offset_t io_reg = cfg_reg + 4UL;
		uint32_t cfg = *(volatile uint32_t *)cfg_reg;
		cfg = (cfg & ~0x3ffu) | (1u << 9) | (3u << 6) | 3u; /* GPIO output-high, 8 mA, pull-up */
		if (cfg & (1u << 11)) {
			cfg |= (1u << 12);
		}
		*(volatile uint32_t *)io_reg = 2u;
		*(volatile uint32_t *)cfg_reg = cfg;
	}
	__builtin_arm_dsb(0xf);

	if (lpi_tlmm_base == 0) {
		lpi_tlmm_base = ml_io_map(LPI_TLMM_PHYS, LPI_TLMM_SIZE);
	}
	if (lpi_tlmm_base == 0) {
		say("LPI TLMM mapping failed\n");
		return false;
	}
	vm_offset_t lpi_tlmm = lpi_tlmm_base;
	for (unsigned i = 0; i < sizeof(lpi_dmic_pins) / sizeof(lpi_dmic_pins[0]); i++) {
		vm_offset_t reg = lpi_tlmm + 0x1000UL * lpi_dmic_pins[i].pin;
		uint32_t v = *(volatile uint32_t *)reg;
		v = (v & ~0x3ffu) | (3u << 6) | (1u << 2); /* func 1, 8 mA, bias disable */
		if (lpi_dmic_pins[i].is_clk) {
			v |= (1u << 9);
			*(volatile uint32_t *)(reg + 4UL) = 2u;
		}
		*(volatile uint32_t *)reg = v;
	}
	/* VA SoundWire pins from the dts va_swr pinctrl: gpio0 clk, gpio1/2/14
	 * data0..2, all func 1 at 4 mA. DMICs can ride these lines in SWR_MIC
	 * mux mode (qcom,is-used-swr-gpio=1 on K90), so they are part of the
	 * candidate capture path even with the WCD codec disabled. */
	{
		static const unsigned swr_data_pins[] = { 1u, 2u, 14u };
		vm_offset_t clk_reg = lpi_tlmm;
		uint32_t v = *(volatile uint32_t *)clk_reg;
		v = (v & ~0x3ffu) | (1u << 9) | (1u << 6) | (1u << 2); /* clk: func1, 4 mA, output */
		*(volatile uint32_t *)(clk_reg + 4UL) = 2u;
		*(volatile uint32_t *)clk_reg = v;
		for (unsigned i = 0; i < sizeof(swr_data_pins) / sizeof(swr_data_pins[0]); i++) {
			vm_offset_t reg = lpi_tlmm + 0x1000UL * swr_data_pins[i];
			v = *(volatile uint32_t *)reg;
			v = (v & ~0x3ffu) | (1u << 6) | (1u << 2) | 3u; /* func1, 4 mA, bus hold */
			*(volatile uint32_t *)reg = v;
		}
	}
	__builtin_arm_dsb(0xf);
	return true;
}

static void mic_program_dec(volatile uint32_t *regs, uint32_t dec, uint32_t sel, uint32_t swr, bool is_tx);
static void mic_dump_regs(void);

/* Bring up the VA macro's internal SoundWire master (swr2, swrm-io-base
 * 0x7630000): on K90 the VA AIFs route over VA_SWR_CLK, so a silent bus means
 * the codec-DMA VA interfaces read an idle lane — matching the constant
 * captures. Sequence after qcom_swrm_init()/swrm_master_init(): HCTL gate
 * clear (SWR>=1.6 workaround), component reset, frame 50 rows x 2 columns at
 * 9.6 MHz, auto-enumeration, 31 no-pings, then the version-specific clock
 * start and component enable. */
static void
mic_swr_master_on(void)
{
	if (va_swrm_base == 0) {
		va_swrm_base = ml_io_map(VA_SWRM_PHYS, VA_SWRM_SIZE);
	}
	if (va_swrm_base == 0) {
		say("VA SWR master mapping failed\n");
		return;
	}
	volatile uint32_t *s = (volatile uint32_t *)va_swrm_base;
	uint32_t ver = s[0x0000 / 4];
	say("VA SWR master HW version %#x\n", ver);
	/* The v1.6 hw_ctl gate workaround applies via the reset framework's
	 * "swr_audio_cgcr" reset; the K90 dts binds none for this master, and the
	 * per-master HCTL region from older SoCs does not exist at the usual
	 * offset here (touching it panics), so this master takes no gate write. */
	s[0x0008 / 4] = 1u; /* COMP_SW_RESET */
	s[0x0008 / 4] = 1u;
	bool v2 = ver >= 0x02000000u;
	uint32_t frame = (1u << 3) | 0u | ((48u - 1u) << 16); /* 9.6MHz*2/(50*2*4kHz)-1 */
	s[0x101c / 4] = frame;               /* MCP_FRAME_CTRL_BANK0 */
	s[0x0500 / 4] = 1u;                  /* ENUMERATOR_CFG: auto */
	s[0x1048 / 4] = (s[0x1048 / 4] & ~0x3e0000u) | (0x1fu << 17); /* MCP_CFG pings */
	s[0x0314 / 4] = 3u;                  /* CMD_FIFO_CFG retries */
	if (v2) {
		s[0x0018 / 4] = 1u;            /* LINK_MANAGER_EE = CPU1 */
		s[0x5060 / 4] = 1u;            /* V2_0_CLK_CTRL: CLK_START */
	} else {
		s[0x1044 / 4] = 1u;
		s[0x1044 / 4] = 2u;            /* MCP_BUS_CTRL: CLK_START */
	}
	s[0x0004 / 4] = 2u;                  /* COMP_CFG: irq pulse */
	if (v2) {
		s[0x5008 / 4] = 0xffffffffu;   /* V2_0_INTERRUPT_CLEAR */
		s[0x5004 / 4] = 0x1fdfdu;      /* V2_0_INTERRUPT_CPU_EN */
	} else {
		s[0x0208 / 4] = 0xffffffffu;
		s[0x0204 / 4] = 0x1fdfdu;
		s[0x0210 / 4] = 0x1fdfdu;
	}
	s[0x0004 / 4] = 3u;                  /* COMP_CFG: enable + pulse */
	__builtin_arm_dsb(0xf);
	bool linked = false;
	for (unsigned i = 0; i < 100 && !linked; i++) {
		linked = (s[0x0014 / 4] & 1u) != 0;
		delay_for_interval(1, NSEC_PER_MSEC);
	}
	s[0x0314 / 4] |= 0x80000000u;        /* continue exec on cmd ignore */
	say("VA SWR master link %s (status %#x)\n", linked ? "UP" : "DOWN", s[0x0014 / 4]);
	/* The K90 dts declares swr-num-dev=5 on this master: if real slaves
	 * enumerated, the mics may reach the macro as SWR_MIC channels decoded
	 * off the bus rather than on the dedicated DMIC pads. */
	say("VA SWR slave status %#x, dev-ids", s[0x1090 / 4]);
	for (unsigned m = 0; m < 5u; m++) {
		say(" %u:%#x/%#x", m, s[(0x0530 + m * 8) / 4], s[(0x0534 + m * 8) / 4]);
	}
	say("\n");
}

static void
mic_configure_va_macro(void)
{
	if (va_macro_base == 0) {
		va_macro_base = ml_io_map(VA_MACRO_PHYS, VA_MACRO_SIZE);
	}
	if (va_macro_base == 0) {
		say("VA macro mapping failed\n");
		return;
	}
	volatile uint32_t *regs = (volatile uint32_t *)va_macro_base;
	say("VA macro core id %#x %#x %#x %#x\n",
	    regs[0x00c0 / 4], regs[0x00c4 / 4], regs[0x00c8 / 4], regs[0x00cc / 4]);

	regs[0x0000 / 4] |= 1u; /* MCLK_CONTROL_EN */
	regs[0x0004 / 4] = 3u;  /* FS_CNT clear + enable */
	if (mic_v41) {
		/* LPASS codec v4.1 keeps FS_CNT_BYPASS set while the counter is
		 * enabled; upstream does this for shikra-class parts. */
		regs[0x0004 / 4] = 0x83u;
		regs[0x0004 / 4] = 0x81u;
	} else {
		regs[0x0004 / 4] = 1u;
	}
	regs[0x0008 / 4] |= 1u; /* SWR_CONTROL SWR_CLK_ENABLE: sm8550 and newer
	 * carry the decimator output out over the macro's own SoundWire master;
	 * upstream lpass-va-macro turns this clock on in fsgen_gate_enable for
	 * has_swr_master parts. */
	regs[0x0008 / 4] |= 2u; /* SWR_RESET pulse, as upstream's SWR_CONTROL writes */
	delay_for_interval(1, NSEC_PER_MSEC);
	regs[0x0008 / 4] &= ~2u;
	mic_swr_master_on();
	regs[0x0080 / 4] |= 2u; /* FS_BROADCAST_EN */
	regs[0x0094 / 4] = 0u;  /* release RESET_ALL_DMICS */
	/* DMIC_CTL's div field is an index into {2,3,4,6,8,16}, matching the
	 * upstream VA_MACRO_CLK_DIV_* enum: 5 is the dts /16 selection. */
	regs[0x0084 / 4] = (5u << 1) | 1u; /* DMIC0/1 enable, /16 = 1.2 MHz */
	regs[0x0088 / 4] = (5u << 1) | 1u; /* DMIC2/3 enable, /16 */
	regs[0x008c / 4] = (5u << 1) | 1u; /* DMIC4/5 enable, /16 */
	regs[0x0090 / 4] = (5u << 1) | 1u; /* DMIC6/7 enable, /16 */
	/* Upstream lpass-cdc-va-macro probes SWR_MIC_CTL0..2 with 0xCC masked by
	 * 0xEE: the SWR-pin DMIC bridge configuration the K90 likely needs, since
	 * its dts routes DMICs over the SoundWire gpios (is-used-swr-gpio=1). */
	for (unsigned i = 0; i < 3u; i++) {
		uint32_t off = 0x00d0 + i * 4u;
		regs[off / 4] = (regs[off / 4] & ~0xeeu) | 0xccu;
	}
	/* VA decimator 0 stays enabled even though the proven binding is TX dec1:
	 * removing this line turned a working stream into zero completions on
	 * say50, so the VA block's decimator clock gates something the TX path
	 * shares (DMIC pad receivers or the codec island's decimator domain). */
	mic_program_dec(regs, 0, mic_dmic_sel, 0, false);
	__builtin_arm_dsb(0xf);
	/* Pin-level clock probe, with the mux parked on plain GPIO input: reading
	 * GPIO_VALUE on a func1 pin can return the pad level OR function internal
	 * state depending on the LPI generation, so both readings are taken —
	 * func0 first (true pad level), then the same read with the dts func1
	 * restored. A constant func0 level means nothing reaches the pad at all. */
	{
		if (lpi_tlmm_base == 0) {
			lpi_tlmm_base = ml_io_map(LPI_TLMM_PHYS, LPI_TLMM_SIZE);
		}
		vm_offset_t lpi = lpi_tlmm_base;
		if (lpi != 0) {
			static const struct { unsigned pin; const char *name; } probes[] = {
				{ 6u, "dmic01clk" }, { 7u, "dmic01dat" },
				{ 8u, "dmic23clk" }, { 9u, "dmic23dat" },
				{ 12u, "dmic45clk" }, { 13u, "dmic45dat" },
				{ 17u, "dmic67clk" }, { 18u, "dmic67dat" },
				{ 0u, "swrclk" }, { 1u, "swrdata0" },
			};
			for (unsigned p = 0; p < sizeof(probes) / sizeof(probes[0]); p++) {
				volatile uint32_t *cfg = (volatile uint32_t *)(lpi + 0x1000UL * probes[p].pin);
				volatile uint32_t *io = cfg + 1;
				uint32_t save = *cfg;
				unsigned hi0 = 0, hi1 = 0;
				*cfg = save & ~0x3fu;             /* gpio func, input, bias disable */
				__builtin_arm_dsb(0xf);
				for (unsigned s = 0; s < 2000u; s++) {
					hi0 += *io & 1u;
				}
				*cfg = save;                      /* restore func1/OE/drive */
				__builtin_arm_dsb(0xf);
				for (unsigned s = 0; s < 2000u; s++) {
					hi1 += *io & 1u;
				}
				say("pin probe %s (lpi gpio%u): %u/2000 high as gpio, %u/2000 as func1\n",
				    probes[p].name, probes[p].pin, hi0, hi1);
			}
		}
		if (tlmm_base != 0) {
			static const struct { unsigned pin; const char *name; } en_probes[] = {
				{ PIN_DMIC01_EN, "en-dmic01" }, { PIN_DMIC23_EN, "en-dmic23" },
			};
			for (unsigned p = 0; p < sizeof(en_probes) / sizeof(en_probes[0]); p++) {
				volatile uint32_t *io = (volatile uint32_t *)(tlmm_base + 0x1000UL * en_probes[p].pin + 4UL);
				say("pin probe %s (tlmm gpio%u): io %#x\n",
				    en_probes[p].name, en_probes[p].pin, *io);
			}
		}
	}
}

/* Bring up decimator `dec` listening to input-mux index `sel`: input mux at
 * 0x0100 + dec*8 (CFG0[7:4] selects DMICn in MSM_DMIC mode, CFG0[3:0] selects
 * SWR_MICn when CFG1 bit0=1), TX path at 0x0400 + dec*0x80, v4.1 ADPT block at
 * 0x0800 + dec*0x80 (VA macro only — TX macro tops out at 0x7a8). `swr` picks
 * the SWR_MIC source: DMICs riding the SoundWire pins, which upstream numbers
 * SWR_MIC5..10 (three pairs). */
static void
mic_program_dec(volatile uint32_t *regs, uint32_t dec, uint32_t sel, uint32_t swr, bool is_tx)
{
	uint32_t mux = 0x0100 + dec * 8u;
	uint32_t tx  = 0x0400 + dec * 0x80u;
	uint32_t adpt = 0x0800 + dec * 0x80u;

	regs[(mux + 4) / 4] = swr;          /* CFG1: 0 = MSM_DMIC, 1 = SWR_MIC */
	regs[mux / 4] = swr ? sel : (sel << 4);
	if (swr && !is_tx && sel >= 5u && sel <= 10u) {
		/* Upstream maps SWR_MIC5/6..9/10 onto SWR_MIC_CTL0..2 and writes
		 * the DMIC clock divider into bits[3:1]. */
		uint32_t ctl = 0x00d0 + ((sel - 5u) / 2u) * 4u;
		regs[ctl / 4] = (regs[ctl / 4] & ~0x0eu) | (5u << 1);
	}
	regs[(tx + 4) / 4] = (1u << 7) | (2u << 5); /* DMIC select, 150 Hz HPF */
	regs[tx / 4] = (1u << 5) | 4u;     /* TX CLK_EN, 48 kHz, unmuted */
	regs[(tx + 0x18) / 4] = 0u;
	__builtin_arm_dsb(0xf);
	delay_for_interval(1, NSEC_PER_MSEC);
	regs[(tx + 0x18) / 4] = 2u;
	delay_for_interval(1, NSEC_PER_MSEC);
	regs[(tx + 0x18) / 4] = 0u;
	regs[(tx + 0x18) / 4] = 1u;
	delay_for_interval(6, NSEC_PER_MSEC);
	regs[(tx + 0x0c) / 4] = 0u;        /* 0 dB gain */
	if (mic_v41 && !is_tx) {
		/* v4.1 ADPT blocks reset with the adaptive filter enabled;
		 * upstream clears the enable field in POST_PMU. */
		regs[adpt / 4] &= ~0xffu;
	}
}

/* TX macro @0x6AE0000 shares the VA block's register layout; the LPI DMIC pads
 * are shared lanes already clocked by the VA DMIC_CTL setup, so only the MCLK
 * domain and the decimator itself need programming here. Codec-DMA binds the
 * RXTX LPAIF for this block. */
static void
mic_setup_tx_macro(uint32_t dec, uint32_t dmic, uint32_t swr)
{
	if (tx_macro_base == 0) {
		tx_macro_base = ml_io_map(TX_MACRO_PHYS, TX_MACRO_SIZE);
	}
	if (tx_macro_base == 0) {
		say("TX macro mapping failed\n");
		return;
	}
	volatile uint32_t *tregs = (volatile uint32_t *)tx_macro_base;
	static bool tx_logged;
	if (!tx_logged) {
		tx_logged = true;
		/* 0xC0..0xCC are SWR_DMICn_CTL on TX — the reads just prove the map
		 * is alive, not a core id. */
		say("TX macro SWR_DMIC_CTL reads %#x %#x %#x %#x\n",
		    tregs[0x00c0 / 4], tregs[0x00c4 / 4], tregs[0x00c8 / 4], tregs[0x00cc / 4]);
	}
	/* Re-program MCLK/FS on every prepare so post-release DCODEC power collapse stays clocked. */
	tregs[0x0000 / 4] |= 1u; /* MCLK_EN */
	if (mic_v41) {
		tregs[0x0004 / 4] = 0x83u;
		tregs[0x0004 / 4] = 0x81u;
	} else {
		tregs[0x0004 / 4] = 3u;
		tregs[0x0004 / 4] = 1u;
	}
	tregs[0x0080 / 4] |= 2u; /* FS_BROADCAST_EN */
	mic_program_dec(tregs, dec, dmic, swr, true);
}

/* What mic_hw_prepare() asked for, given back in the reverse order: the DSP's audio domain, and with it the
 * DSP itself, stays powered for as long as any of it is held. */
static void
mic_hw_release(void)
{
	if (!mic_hw_prepared && mic_prm_held == 0) {
		return;
	}
	mic_hw_prepared = false;
	bool released = true;
	if ((mic_prm_held & MIC_PRM_TX_MCLK) != 0) {
		released &= mic_prm_set_clk(Q6PRM_LPASS_CLK_ID_TX_MCLK, 0, "REL TX MCLK");
		mic_prm_held &= ~MIC_PRM_TX_MCLK;
	}
	if ((mic_prm_held & MIC_PRM_VA_2XMCLK) != 0) {
		released &= mic_prm_set_clk(Q6PRM_LPASS_CLK_ID_VA_2XMCLK, 0, "REL VA 2X MCLK");
		mic_prm_held &= ~MIC_PRM_VA_2XMCLK;
	}
	if ((mic_prm_held & MIC_PRM_VA_MCLK) != 0) {
		released &= mic_prm_set_clk(Q6PRM_LPASS_CLK_ID_VA_MCLK, 0, "REL VA MCLK");
		mic_prm_held &= ~MIC_PRM_VA_MCLK;
	}
	if ((mic_prm_held & MIC_PRM_DCODEC_CORE) != 0) {
		released &= mic_prm_vote_hw_core(Q6PRM_HW_CORE_ID_DCODEC, false, "REL DCODEC CORE");
		mic_prm_held &= ~MIC_PRM_DCODEC_CORE;
	}
	if ((mic_prm_held & MIC_PRM_LPASS_CORE) != 0) {
		released &= mic_prm_vote_hw_core(Q6PRM_HW_CORE_ID_LPASS, false, "REL LPASS CORE");
		mic_prm_held &= ~MIC_PRM_LPASS_CORE;
	}
	if (!released) {
		say("the DSP did not take back all of the microphone's clocks\n");
	}
}

static bool
mic_hw_prepare(void)
{
	if (mic_hw_prepared) {
		return true;
	}
	volatile uint8_t *dma_va;
	uint64_t dma_pa, dsp_addr;
	uint32_t map_handle;

	if (!annibale_adsp_is_hw_up() || !annibale_audio_reach_dma_info(&dma_va, &dma_pa, &dsp_addr, &map_handle) ||
	    map_handle == 0) {
		return false;           /* (no audio service yet) */
	}

	if (!mic_prm_vote_hw_core(Q6PRM_HW_CORE_ID_LPASS, true, "REQ LPASS CORE")) {
		say("LPASS core resource request failed\n");
		return false;
	}
	mic_prm_held |= MIC_PRM_LPASS_CORE;
	/* The codec digital island powers the decimator-to-LPAIF data path; the
	 * VA macro registers stay writable without it, which matches reads that
	 * take but never produce samples. Upstream votes it with the macro vote. */
	if (!mic_prm_vote_hw_core(Q6PRM_HW_CORE_ID_DCODEC, true, "REQ DCODEC CORE")) {
		say("DCODEC core resource request failed\n");
		mic_hw_release();
		return false;
	}
	mic_prm_held |= MIC_PRM_DCODEC_CORE;
	if (!mic_prm_set_clk(Q6PRM_LPASS_CLK_ID_VA_MCLK, VA_MACRO_MCLK_HZ, "REQ VA MCLK")) {
		say("LPASS VA MCLK request failed\n");
		mic_hw_release();
		return false;
	}
	mic_prm_held |= MIC_PRM_VA_MCLK;
	/* The decimator-to-LPAIF path in the VA macro runs on the 2X core clock;
	 * without this request the TX DMA interface has no clock and returns zeros. */
	if (!mic_prm_set_clk(Q6PRM_LPASS_CLK_ID_VA_2XMCLK, VA_MACRO_MCLK_HZ, "REQ VA 2X MCLK")) {
		say("LPASS VA 2X MCLK request failed\n");
		mic_hw_release();
		return false;
	}
	mic_prm_held |= MIC_PRM_VA_2XMCLK;
	/* The codec-DMA TX interface itself runs on the TX core domain, which is a
	 * different island from the VA macro's; upstream binds the va-macro mclk to
	 * it. PRM requests are reference counted, so this stacks on the VA votes. */
	if (!mic_prm_set_clk(Q6PRM_LPASS_CLK_ID_TX_MCLK, VA_MACRO_MCLK_HZ, "REQ TX MCLK")) {
		say("LPASS TX MCLK request failed\n");
		mic_hw_release();
		return false;
	}
	mic_prm_held |= MIC_PRM_TX_MCLK;

	if (!mic_configure_dmic_pins()) {
		mic_hw_release();
		return false;
	}
	mic_configure_va_macro();
	/* Measured-good binding on the K90: the DMIC0 pad pair feeds TX macro
	 * decimator 1 and the codec-DMA reads it over RXTX TX_CDC_DMA_TX_3,
	 * the same port redwood validates. The sweep overrides this binding. */
	mic_setup_tx_macro(1, mic_dmic_sel, 0);

	mic_hw_prepared = true;
	say("LPASS core, VA macro and DMIC pins configured\n");
	return true;
}

static bool
open_capture_graphs(void)
{
	static const struct mic_mod mic_mods[] = {
		{ MOD_CODEC_DMA_SOURCE, IID_MIC_SOURCE, 0, 1 }
	};
	static const struct mic_mod cap_mods[] = {
		{ MOD_RD_SHMEM, IID_CAP_SHMEM, 1, 0 },
		{ MOD_PCM_ENC,  IID_CAP_ENC,   1, 1 },
		{ MOD_PCM_CNV,  IID_CAP_CNV,   1, 1 },
		{ MOD_MFC,      IID_CAP_MFC,   1, 1 }
	};
	static const struct mic_link cap_links[] = {
		{ IID_MIC_SOURCE, IID_CAP_MFC },
		{ IID_CAP_MFC,    IID_CAP_CNV },
		{ IID_CAP_CNV,    IID_CAP_ENC },
		{ IID_CAP_ENC,    IID_CAP_SHMEM }
	};
	struct mic_pkt p;

	/* 1. Open SG_MIC (0x4007) */
	mpkt_graph_open(&p, SG_MIC, 1, mic_mods, 1, NULL, 0);
	if (!annibale_audio_reach_send_cmd(p.buf, p.len, "OPEN SG_MIC (0x4007)", NULL, NULL, 0)) return false;
	mic_graphs_opened |= 1u;

	/* 2. Codec DMA source as audioreach_codec_dma_set_media_format: VA TX0, 48 kHz 16-bit mono */
	mpkt_begin(&p, OUR_MIC_PORT, APM_IID, OP_SET_CFG);
	uint32_t cmd = mpkt_cmd_begin(&p);
	uint32_t at = mpkt_param_begin(&p, IID_MIC_SOURCE, 0x08001063); /* CODEC_DMA_INTF_CFG */
	mpkt_put32(&p, mic_lpaif_type); /* lpaif_type: 1 RXTX, 2 WSA, 3 VA, 4 AXI; mic_lpaif= overrides */
	mpkt_put32(&p, mic_intf_index); /* intf_index: TX0 by default, mic_intf= boot-arg overrides */
	mpkt_put32(&p, mic_ch_mask); /* active_channels_mask: slot i = decimator i */
	mpkt_param_end(&p, at);
	at = mpkt_param_begin(&p, IID_MIC_SOURCE, 0x08001018); /* HW_EP_FRAME_SIZE_FACTOR */
	mpkt_put32(&p, 1);
	mpkt_param_end(&p, at);
	at = mpkt_param_begin(&p, IID_MIC_SOURCE, 0x08001017); /* HW_EP_MF */
	mpkt_put32(&p, MIC_RATE);
	mpkt_put16(&p, 16);
	mpkt_put16(&p, 1);
	mpkt_put32(&p, 1);
	mpkt_param_end(&p, at);
	at = mpkt_param_begin(&p, IID_MIC_SOURCE, PARAM_ID_HW_EP_POWER_MODE_CFG);
	mpkt_put32(&p, mic_pmode);
	mpkt_param_end(&p, at);
	if (!mic_noalign) {
		/* Upstream omits DMA_DATA_ALIGN for codec-DMA; mic_noalign=1
		 * drops it to check whether the extra param disturbs the port. */
		at = mpkt_param_begin(&p, IID_MIC_SOURCE, PARAM_ID_HW_EP_DMA_DATA_ALIGN);
		mpkt_put32(&p, HW_EP_DMA_DATA_ALIGN_LSB);
		mpkt_param_end(&p, at);
	}
	mpkt_cmd_end(&p, cmd);
	mpkt_finish(&p);
	if (!annibale_audio_reach_send_cmd(p.buf, p.len, "SET_CFG MIC_SOURCE", NULL, NULL, 0)) return false;

	/* 3. Open SG_CAPTURE (0x4003) */
	mpkt_graph_open(&p, SG_CAPTURE, 1, cap_mods, 4, cap_links, 4);
	if (!annibale_audio_reach_send_cmd(p.buf, p.len, "OPEN SG_CAPTURE (0x4003)", NULL, NULL, 0)) return false;
	mic_graphs_opened |= 2u;

	/* 3a. MFC output format, as audioreach_set_media_format: 48 kHz 16-bit mono fixed-point */
	mpkt_begin(&p, OUR_MIC_PORT, APM_IID, OP_SET_CFG);
	cmd = mpkt_cmd_begin(&p);
	at = mpkt_param_begin(&p, IID_CAP_MFC, 0x08001024); /* MFC_OUTPUT_MEDIA_FORMAT */
	mpkt_put32(&p, MIC_RATE);
	mpkt_put16(&p, 16);
	mpkt_put16(&p, 1);
	mpkt_put16(&p, 1); /* channel_mapping[0] = PCM_CHANNEL_FL */
	mpkt_put16(&p, 0);
	mpkt_param_end(&p, at);
	mpkt_cmd_end(&p, cmd);
	mpkt_finish(&p);
	if (!annibale_audio_reach_send_cmd(p.buf, p.len, "SET_CFG CAP_MFC", NULL, NULL, 0)) return false;

	/*
	 * 4. PCM_OUTPUT_FORMAT_CFG for the shmem endpoint, the converter and the encoder, the
	 * layout the playback graph sends its PCM modules: 16-bit Q15 LE interleaved mono.
	 * The payload size excludes padding.
	 */
	mpkt_begin(&p, OUR_MIC_PORT, APM_IID, OP_SET_CFG);
	cmd = mpkt_cmd_begin(&p);
	const uint32_t pcm_iids[] = { IID_CAP_CNV, IID_CAP_ENC };
	for (unsigned i = 0; i < 2; i++) {
		at = mpkt_param_begin(&p, pcm_iids[i], 0x08001008);
		mpkt_put32(&p, 1); mpkt_put32(&p, 0x09001000); mpkt_put32(&p, 17);
		mpkt_put16(&p, 16); mpkt_put16(&p, 1); mpkt_put16(&p, 16); mpkt_put16(&p, 15);
		mpkt_put16(&p, 1);  mpkt_put16(&p, 1); mpkt_put16(&p, 0);  mpkt_put16(&p, 1);
		mpkt_put8(&p, 1);
		mpkt_param_end(&p, at);
	}
	mpkt_cmd_end(&p, cmd);
	mpkt_finish(&p);
	return annibale_audio_reach_send_cmd(p.buf, p.len, "SET_CFG CAP_CNV & ENC", NULL, NULL, 0);
}

/* A sub-graph left open after a failed setup answers the next OPEN with AR_EALREADY. */
static void
close_capture_graphs(void)
{
	if ((mic_graphs_opened & 2u) != 0) {
		(void)mic_graph_cmd(OP_GRAPH_CLOSE, SG_CAPTURE, "CLOSE SG_CAPTURE");
	}
	if ((mic_graphs_opened & 1u) != 0) {
		(void)mic_graph_cmd(OP_GRAPH_CLOSE, SG_MIC, "CLOSE SG_MIC");
	}
	mic_graphs_opened = 0;
}

static void
mic_apply_combo(const struct mic_combo *c)
{
	if (c->mac != 0) {
		mic_setup_tx_macro(c->dec, c->dmic, c->swr);
	} else {
		if (va_macro_base == 0) {
			va_macro_base = ml_io_map(VA_MACRO_PHYS, VA_MACRO_SIZE);
		}
		if (va_macro_base != 0) {
			mic_program_dec((volatile uint32_t *)va_macro_base, c->dec, c->dmic, c->swr, false);
		}
	}
	mic_lpaif_type = c->lpaif;
	mic_intf_index = c->intf;
	mic_dmic_sel = c->dmic;
	mic_ch_mask = 1u << c->dec;
	say("mic sweep: combo %u/%u lpaif %u intf %u dec %u %s %u\n",
	    mic_combo_idx + 1, (uint32_t)(sizeof(mic_combos) / sizeof(mic_combos[0])),
	    c->lpaif, c->intf, c->dec, c->swr ? "swrmic" : "dmic", c->dmic);
}

static bool
start_graphs(void)
{
	if (!mic_hw_prepare()) return false;
	if (mic_sweep && mic_combo_idx < (uint32_t)(sizeof(mic_combos) / sizeof(mic_combos[0]))) {
		mic_apply_combo(&mic_combos[mic_combo_idx]);
	}

	if (mic_graphs_opened != 3u) {
		if (!open_capture_graphs()) {
			close_capture_graphs();
			return false;
		}
	}

	/* 5. Prepare & Start SG_MIC and SG_CAPTURE. Prepare both first and arm
	 * the sink side (SG_CAPTURE) before the codec-DMA source so the stream
	 * has a live endpoint when data starts flowing, matching the single
	 * container START upstream relies on. */
	if (!mic_graph_cmd_retry(OP_GRAPH_PREPARE, SG_MIC, "PREPARE SG_MIC") ||
	    !mic_graph_cmd_retry(OP_GRAPH_PREPARE, SG_CAPTURE, "PREPARE SG_CAPTURE") ||
	    !mic_graph_cmd_retry(OP_GRAPH_START, SG_CAPTURE, "START SG_CAPTURE") ||
	    !mic_graph_cmd_retry(OP_GRAPH_START, SG_MIC, "START SG_MIC")) return false;

	__atomic_store_n(&mic_async_failed, false, __ATOMIC_RELEASE);
	__atomic_store_n(&mic_graphs_started, true, __ATOMIC_RELEASE);
	say("AudioReach capture graphs SG_MIC (0x4007) & SG_CAPTURE (0x4003) started\n");
	mic_dump_regs();
	return true;
}

static bool
start_capture_graphs(void)
{
	if (!mic_graphs_started) {
		annibale_busy(ANNIBALE_BUSY_MICROPHONE, true);
		if (!start_graphs()) {
			if (mic_graphs_opened == 3u) {  /* (either may run already) */
				(void)mic_graph_cmd(OP_GRAPH_STOP, SG_CAPTURE, "STOP SG_CAPTURE");
				(void)mic_graph_cmd(OP_GRAPH_STOP, SG_MIC, "STOP SG_MIC");
			}
			mic_hw_release();
			annibale_busy(ANNIBALE_BUSY_MICROPHONE, false);
			return false;
		}
	}
	return true;
}

/* Read the decimator/DMIC/SWR state back after the DSP graph has started: if
 * firmware rewrote the VA macro for its own capture session the reads show
 * its expected values instead of ours, which pins the gap to driver vs DSP
 * ownership of these registers. */
static void
mic_dump_regs(void)
{
	if (va_macro_base == 0) {
		va_macro_base = ml_io_map(VA_MACRO_PHYS, VA_MACRO_SIZE);
	}
	if (va_macro_base == 0) {
		return;
	}
	volatile uint32_t *r = (volatile uint32_t *)va_macro_base;
	uint32_t dec = mic_ch_mask ? (uint32_t)__builtin_ctz(mic_ch_mask) : 0;
	uint32_t mux = 0x0100 + dec * 8u, tx = 0x0400 + dec * 0x80u;
	say("VA regs now: mclk %#x fs %#x swr %#x top %#x dmic %#x %#x %#x %#x reset %#x\n",
	    r[0x000 / 4], r[0x004 / 4], r[0x008 / 4], r[0x080 / 4],
	    r[0x084 / 4], r[0x088 / 4], r[0x08c / 4], r[0x090 / 4], r[0x094 / 4]);
	say("VA dec%u: mux cfg0 %#x cfg1 %#x | tx ctl %#x cfg0 %#x hpf %#x gain %#x\n",
	    dec, r[mux / 4], r[(mux + 4) / 4],
	    r[tx / 4], r[(tx + 4) / 4], r[(tx + 0x18) / 4], r[(tx + 0x0c) / 4]);
	say("VA swr-mic ctl: %#x %#x %#x\n", r[0x0d0 / 4], r[0x0d4 / 4], r[0x0d8 / 4]);
}
