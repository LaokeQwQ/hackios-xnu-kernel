/*
 * What stays on behind a sleeping panel: the link's clocks and the display's own request unit (RSC).
 *
 * The crystal and the main rail go off only while every request unit of the chip is asleep. This one never was:
 * the boot firmware loads its sequence and the resource manager's tables, and the vendor's driver (sde_cesta.c)
 * makes the votes that let it sleep and wake; here the processor votes for the display's rails itself. The unit's
 * switch is a software client's vote for the power level (register LEVEL): at 4 it is awake, back at 0 it
 * sleeps at once, provided that each bandwidth node has had a vote and lost it again, once. While it sleeps the
 * hardware holds back every flush of the display controller, so it has to be awake whenever the panel is. It then
 * carries the display's bandwidth votes, which go with it.
 *
 * The sequence as loaded also takes the display's power domain down, which costs the DSI controller, its PHY and
 * the mixers their registers. The shorter one here leaves the domain alone; its rail rests at retention instead.
 *
 * The crystal's stop ends the lock of the PLLs that run from it, and a panel does not hear a Sleep Out sent with
 * the link's PLL adrift. So that PLL and the display clock's are stopped with the panel and started before its
 * first packet, in the order of the vendor's dsi_pll_3nm.c and Linux's clk-alpha-pll.c.
 *
 * Everything here runs with dcs.lock held. Included by MiniFramebufferFlip.inc, before MiniFramebufferPanelSleep.inc.
 */

#define UNIT_PHYS               0x0af20000UL    /* qcom,sde_cesta: rscc; +0x1000 the resource manager, +0x10000 wrapper */
#define UNIT_SIZE               0x17000UL
#define UNIT_SEQUENCE           0x370
#define UNIT_SEQUENCE_WORDS     5u
#define UNIT_POWER              0x2d0           /* 0 awake; bit 12: the sequence has come to its wait */
#define UNIT_POWER_DOWN         (1u << 12)
#define UNIT_LEVEL              0x10e0          /* the manager's software client 0: 0 to 4 */
#define UNIT_LEVEL_AWAKE        4u              /* all of its supplies: only their end together lets it sleep */
#define UNIT_NODE(n)            (0x1110u + 0x10u * (n))
#define UNIT_NODES              5u
#define UNIT_NODES_TAKE         0x11e0
#define UNIT_NODE_NONE          0x60000000u     /* commit, valid; [27:14] average, [13:0] peak */
#define UNIT_SCENE(n)           (0x11004u + 0x1000u * (n))
#define UNIT_SCENES             6u
#define UNIT_SCENE_ACTIVE       5u              /* take effect now; active */
#define UNIT_WAIT_US            2000u
#define LINK_RETRY_MS           10u

#define LINK_DSI_CLK_STATUS     0x120
#define LINK_PLL_UNLOCKED       (1u << 16)      /* (sticky) */
#define PHY_CLK_CFG1            0x014
#define PHY_CLK_CFG1_ON         (1u << 5 | 1u << 4)
#define PHY_RBUF_CTRL           0x01c
#define PHY_CTRL_0              0x024
#define PHY_CTRL_0_PLL          (1u << 5)
#define PHY_CTRL_3              0x030
#define PHY_PLL_CNTRL           0x03c
#define PHY_PLL_MUXES           0x528
#define PHY_PLL_STATUS          0x6b0           /* bit 0: locked */
#define PHY_PHYS                0x0ae95000UL
#define PHY_SIZE                0x1000UL
#define PLL_LOCK_US             5000u

#define DISP_PLL_MODE           0x0             /* bit 0 output, bit 31 locked */
#define DISP_PLL_OPMODE         0x4             /* 0 standby, 1 run */
#define DISP_PLL_USER           0x18            /* bits 2 to 0: the outputs */
#define DISP_MDP_RCGR           0x8150          /* bit 0: take the new configuration, which follows */
#define DISP_MDP_FROM_CRYSTAL   0x100001u

/* the panel's own clocks, from its PLL: pixel, byte, byte to the interface */
static const uint16_t linkBranch[] = { 0x8004, 0x8034, 0x8038 };

/*
 * What the lit display asks for: nothing of the memory (MC0) and the last level cache (SH0), which the processor's
 * votes keep going (annibale_ddr.c), the way there (SH1, a switch), the multimedia network (MM0) for the 4326 MB/s
 * average and 1690 MB/s peak that the phone's Android votes for this panel at 120 Hz, in the command database's
 * 64 bytes of 2350000 on two channels of 32, and ACV as the vendor's interconnect driver has it.
 */
static const uint32_t unitNodes[UNIT_NODES] = { UNIT_NODE_NONE, UNIT_NODE_NONE, 0x60004001, 0x61cc459e, 0x60020008 };

static const uint32_t unitLoaded[UNIT_SEQUENCE_WORDS] = { 0xbdf9b9a0, 0xe1a199fe, 0xa2e0ac81, 0xfd9d82e2, 0x0000208c };
static const uint32_t unitShort[UNIT_SEQUENCE_WORDS] = { 0x81e1a1a0, 0xe2a2e0ac, 0x00208c82, 0, 0 };

static struct {
	vm_offset_t     unit, phy;
	thread_call_t   call;
	bool            ready;          /* the unit sleeps and wakes */
	bool            asleep;
	uint32_t        clk_cfg1, muxes, rbuf, mdp;
	uint32_t        sleeps, slow, lost;
} linkSleep;

extern "C" void annibale_display_busy(bool busy);        /* annibale_rest.c */
extern "C" bool annibale_rpmh_bcm_vote(const char * name, uint64_t bytes_per_second, uint32_t raw);   /* annibale_rpmh.c */
static void link_sleep_due(thread_call_param_t, thread_call_param_t);     /* MiniFramebufferPanelSleep.inc */

static uint32_t
link_rd(vm_offset_t base, uint32_t off)
{
	return *(volatile uint32_t *)(base + off);
}

static void
link_wr(vm_offset_t base, uint32_t off, uint32_t value)
{
	*(volatile uint32_t *)(base + off) = value;
	__builtin_arm_dsb(0xf);
}

static bool
link_wait(vm_offset_t base, uint32_t off, uint32_t mask, uint32_t value, uint32_t us)
{
	for (uint32_t waited = 0; (link_rd(base, off) & mask) != value; waited += 5) {
		if (waited >= us) {
			linkSleep.slow++;
			return false;
		}
		delay(5);
	}
	return true;
}

/* EACH adds to every node's vote. */
static void
unit_nodes(bool on, uint32_t each)
{
	for (unsigned n = 0; n < UNIT_NODES; n++) {
		link_wr(linkSleep.unit, UNIT_NODE(n), (on ? unitNodes[n] : UNIT_NODE_NONE) | each);
	}
	link_wr(linkSleep.unit, UNIT_NODES_TAKE, 1);
	delay(1);
	link_wr(linkSleep.unit, UNIT_NODES_TAKE, 0);
	delay(200);             /* (the firmware's answers) */
}

static bool
unit_wake(void)
{
	for (unsigned n = 0; n < UNIT_SCENES; n++) {    /* (also ends a change of level that waits for it) */
		link_wr(linkSleep.unit, UNIT_SCENE(n), UNIT_SCENE_ACTIVE);
	}
	link_wr(linkSleep.unit, UNIT_LEVEL, UNIT_LEVEL_AWAKE);
	if (!link_wait(linkSleep.unit, UNIT_POWER, ~0u, 0, UNIT_WAIT_US)) {
		return false;
	}
	unit_nodes(true, 0);
	return true;
}

static bool
unit_sleep(void)
{
	unit_nodes(false, 0);
	link_wr(linkSleep.unit, UNIT_LEVEL, 0);
	return link_wait(linkSleep.unit, UNIT_POWER, UNIT_POWER_DOWN, UNIT_POWER_DOWN, UNIT_WAIT_US);
}

/* From flip_start(): the unit's sequence and first votes. It is awake afterwards, as it was. */
static void
link_sleep_start(void)
{
	bool loaded = true, shortened = true;

	linkSleep.unit = ml_io_map(UNIT_PHYS, UNIT_SIZE);
	linkSleep.phy = ml_io_map(PHY_PHYS, PHY_SIZE);
	linkSleep.call = thread_call_allocate(link_sleep_due, NULL);
	if (linkSleep.unit == 0 || linkSleep.phy == 0 || linkSleep.call == NULL) {
		return;
	}
	for (unsigned i = 0; i < UNIT_SEQUENCE_WORDS; i++) {
		uint32_t word = link_rd(linkSleep.unit, UNIT_SEQUENCE + 4 * i);

		loaded = loaded && word == unitLoaded[i];
		shortened = shortened && word == unitShort[i];  /* a kernel before this one */
	}
	if (!loaded && !shortened) {
		IOLog("MiniIOMobileFramebuffer: link: an unknown sequence (%08x): the display's request unit stays awake\n",
		    link_rd(linkSleep.unit, UNIT_SEQUENCE));
		return;
	}
	if (loaded) {
		for (unsigned i = 0; i < UNIT_SEQUENCE_WORDS; i++) {
			link_wr(linkSleep.unit, UNIT_SEQUENCE + 4 * i, unitShort[i]);
		}
	}
	(void)unit_wake();
	unit_nodes(true, 1);
	linkSleep.ready = unit_sleep();
	if (!unit_wake()) {
		linkSleep.ready = false;
	}
	if (linkSleep.ready) {          /* the boot firmware's votes for the same, with the processor's unit */
		(void)annibale_rpmh_bcm_vote("MM0", 0, 0);
		(void)annibale_rpmh_bcm_vote("ACV", 0, 0);
	}
	IOLog("MiniIOMobileFramebuffer: link: the display's request unit %s (%08x)\n",
	    linkSleep.ready ? "sleeps with the panel" : "does not sleep and wake", link_rd(linkSleep.unit, UNIT_POWER));
}

static void
link_mdp_clock(uint32_t config)
{
	link_wr(flip.dispcc, DISP_MDP_RCGR + 4, config);
	link_wr(flip.dispcc, DISP_MDP_RCGR, link_rd(flip.dispcc, DISP_MDP_RCGR) | 1u);
	(void)link_wait(flip.dispcc, DISP_MDP_RCGR, 1u, 0, 500);
}

/* The panel has been asleep for as long as it needs its supplies and the link. */
static void
link_sleep(void)
{
	vm_offset_t phy = linkSleep.phy, cc = flip.dispcc;

	if (!linkSleep.ready || linkSleep.asleep) {
		return;
	}
	if ((dcs_rd(DSI_STATUS) & (DSI_STATUS_DMA_BUSY | DSI_STATUS_MDP_BUSY)) != 0) {
		uint64_t due;

		clock_interval_to_deadline(LINK_RETRY_MS, NSEC_PER_MSEC, &due);
		thread_call_enter_delayed(linkSleep.call, due);
		return;
	}
	linkSleep.asleep = true;
	linkSleep.sleeps++;
	for (unsigned i = 0; i < sizeof(linkBranch) / sizeof(linkBranch[0]); i++) {
		link_wr(cc, linkBranch[i], link_rd(cc, linkBranch[i]) & ~1u);
		(void)link_wait(cc, linkBranch[i], 1u << 31, 1u << 31, 200);
	}
	linkSleep.clk_cfg1 = link_rd(phy, PHY_CLK_CFG1);
	linkSleep.muxes = link_rd(phy, PHY_PLL_MUXES);
	linkSleep.rbuf = link_rd(phy, PHY_RBUF_CTRL);
	link_wr(phy, PHY_CLK_CFG1, linkSleep.clk_cfg1 & ~(1u << 5));
	link_wr(phy, PHY_PLL_CNTRL, 0);
	link_wr(phy, PHY_RBUF_CTRL, 0);
	link_wr(phy, PHY_PLL_MUXES, 0);
	link_wr(phy, PHY_CTRL_0, link_rd(phy, PHY_CTRL_0) & ~PHY_CTRL_0_PLL);
	delay(1);
	linkSleep.mdp = link_rd(cc, DISP_MDP_RCGR + 4);
	link_mdp_clock(DISP_MDP_FROM_CRYSTAL);
	link_wr(cc, DISP_PLL_MODE, link_rd(cc, DISP_PLL_MODE) & ~1u);
	link_wr(cc, DISP_PLL_USER, link_rd(cc, DISP_PLL_USER) & ~7u);
	link_wr(cc, DISP_PLL_OPMODE, 0);
	if (unit_sleep()) {
		annibale_display_busy(false);
	}
}

/* Before anything is sent to the panel again. */
static void
link_wake(void)
{
	vm_offset_t phy = linkSleep.phy, cc = flip.dispcc;

	if (!linkSleep.asleep) {
		return;
	}
	linkSleep.asleep = false;
	annibale_display_busy(true);
	if (!unit_wake() && !unit_wake()) {
		linkSleep.lost++;
		IOLog("MiniIOMobileFramebuffer: link: display RSC wake timed out (%08x)\n",
		    link_rd(linkSleep.unit, UNIT_POWER));
		unit_nodes(true, 0);
	}
	link_wr(cc, DISP_PLL_OPMODE, 1);
	if (link_wait(cc, DISP_PLL_MODE, 1u << 31, 1u << 31, PLL_LOCK_US)) {
		link_wr(cc, DISP_PLL_USER, link_rd(cc, DISP_PLL_USER) | 1u);
		link_wr(cc, DISP_PLL_MODE, link_rd(cc, DISP_PLL_MODE) | 1u);
		link_mdp_clock(linkSleep.mdp);
	} else {
		linkSleep.lost++;
		IOLog("MiniIOMobileFramebuffer: link: DISP PLL did not lock (%08x)\n",
		    link_rd(cc, DISP_PLL_MODE));
	}
	link_wr(phy, PHY_CTRL_0, link_rd(phy, PHY_CTRL_0) | PHY_CTRL_0_PLL);
	link_wr(phy, PHY_PLL_MUXES, linkSleep.muxes);
	delay(1);
	link_wr(phy, PHY_RBUF_CTRL, linkSleep.rbuf);
	link_wr(phy, PHY_PLL_CNTRL, 1);
	if (!link_wait(phy, PHY_PLL_STATUS, 1u, 1u, PLL_LOCK_US)) {
		linkSleep.lost++;
		IOLog("MiniIOMobileFramebuffer: link: the PLL does not lock (%08x)\n", link_rd(phy, PHY_PLL_STATUS));
	}
	link_wr(phy, PHY_CTRL_3, 0x04);
	link_wr(phy, PHY_CLK_CFG1, linkSleep.clk_cfg1 | PHY_CLK_CFG1_ON);
	for (unsigned i = 0; i < sizeof(linkBranch) / sizeof(linkBranch[0]); i++) {
		link_wr(cc, linkBranch[i], link_rd(cc, linkBranch[i]) | 1u);
		(void)link_wait(cc, linkBranch[i], 1u << 31, 0, 200);
	}
	dcs_wr(LINK_DSI_CLK_STATUS, LINK_PLL_UNLOCKED);
}
