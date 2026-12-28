/*
 * The cellular data path's interrupt: part of annibale_ipa_data.inc.
 *
 * GSI says by its own line (gsi-irq of qcom,ipa: SPI 432, level) that the event ring has something: a packet
 * from the modem or a sent one's completion ("interrupt on end of block"). As in Linux's drivers/net/ipa/gsi.c
 * the handler masks it and leaves the ring to the worker, which unmasks it when it has emptied the ring; what
 * comes in between is latched and interrupts at once. Registers: gsi_reg-v5.0.c; the neighbouring ones there
 * are those of this phone's gsim.ko (annibale_ipa_gsi.inc).
 */
#define IPA_GSI_INTID                   (32u + 432u)
#define GSI_REG_CNTXT_TYPE_IRQ_MSK      0x25088u
#define GSI_TYPE_IEOB                   (1u << 3)
#define GSI_REG_SRC_IEOB_IRQ            0x250a8u        /* a bit per event ring in each of the three */
#define GSI_REG_SRC_IEOB_IRQ_MSK        0x250acu
#define GSI_REG_SRC_IEOB_IRQ_CLR        0x250b0u

extern kern_return_t gic_v3_spi_attach(uint32_t intid, bool edge, void (*handler)(void *context, uint32_t intid), void *context);
extern void gic_v3_spi_detach(uint32_t intid);
extern void annibale_modem_kick(void);  /* the worker calls annibale_ipa_modem_step() now */

static bool ipa_irq_on;                 /* under ipa_bringup_lock */
static uint64_t ipa_irq_count;

static uint32_t
ipa_irq_ring_mask(void)
{
	return (1u << IPA_GSI_WAN_EVT_RING) | (ipa_lan_owned ? 1u << IPA_GSI_LAN_EVT_RING : 0u);
}

/* Interrupt context. */
static void
ipa_gsi_interrupt(__unused void *context, __unused uint32_t intid)
{
	uint32_t rings = ipa_gsi_rd(GSI_REG_SRC_IEOB_IRQ) & ipa_gsi_rd(GSI_REG_SRC_IEOB_IRQ_MSK);

	ipa_gsi_wr(GSI_REG_SRC_IEOB_IRQ_MSK, 0u);
	ipa_gsi_wr(GSI_REG_SRC_IEOB_IRQ_CLR, rings);
	ipa_irq_count++;
	annibale_modem_kick();
}

static void
ipa_irq_start(void)
{
	ipa_gsi_wr(GSI_REG_SRC_IEOB_IRQ_MSK, 0u);
	ipa_gsi_wr(GSI_REG_SRC_IEOB_IRQ_CLR, ipa_irq_ring_mask());
	ipa_gsi_wr(GSI_REG_CNTXT_TYPE_IRQ_MSK, GSI_TYPE_IEOB);
	ipa_irq_on = gic_v3_spi_attach(IPA_GSI_INTID, false, ipa_gsi_interrupt, NULL) == KERN_SUCCESS;
	/* The modem keeps the hardware's clock going for its own packets, and one of them interrupts. */
	annibale_busy(ANNIBALE_BUSY_IPA, !ipa_irq_on);
	annibale_modem_kick();          /* its next pass unmasks the ring */
	printf("annibale-ipa: %s\n", ipa_irq_on ? "the rings interrupt" : "no interrupt: the rings are looked at every tick");
}

/* Before the rings are stopped: nothing of them may arrive any more. */
static void
ipa_irq_stop(void)
{
	if (!ipa_irq_on) {
		return;
	}
	ipa_irq_on = false;
	annibale_busy(ANNIBALE_BUSY_IPA, true);
	ipa_gsi_wr(GSI_REG_SRC_IEOB_IRQ_MSK, 0u);
	ipa_gsi_wr(GSI_REG_CNTXT_TYPE_IRQ_MSK, 0u);
	gic_v3_spi_detach(IPA_GSI_INTID);
}

/* The worker has emptied the ring, or left some of it for the next pass. */
static void
ipa_irq_rearm(bool emptied)
{
	if (!ipa_irq_on) {
		return;
	}
	if (emptied) {
		ipa_gsi_wr(GSI_REG_SRC_IEOB_IRQ_MSK, ipa_irq_ring_mask());
	} else {
		annibale_modem_kick();
	}
}
