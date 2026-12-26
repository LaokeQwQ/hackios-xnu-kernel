/*
 * Microphone capture driver for REDMI K90 (annibale):
 * Implements the SM8750 LPASS VA Macro / DMIC / AudioReach capture path
 * (K90 hardware disables WCD9395 via qcom,wcd-disabled and wires DMIC0..5):
 *   - Q6PRM LPASS core vote (PARAM_ID_RSC_HW_CORE=1) & VA/TX MCLK (19.2 MHz)
 *   - DMIC power/enable TLMM GPIOs 182/183 & LPI TLMM pins 6/7, 8/9, 12/13 (func 1)
 *   - LPASS VA Macro (0x07660000) MCLK, FS broadcast, DMIC0 clock & DEC0 path
 *   - AudioReach capture subgraphs (upstream audioreach-topology capture chain):
 *       SG_MIC (0x4007):     MOD_CODEC_DMA_SOURCE (0x07001024, IID 0x6071) on LPASS VA0
 *       SG_CAPTURE (0x4003): MOD_MFC (0x07001015, IID 0x6025) ->
 *                            MOD_PCM_CNV (0x07001003, IID 0x6023) ->
 *                            MOD_PCM_ENC (0x07001004, IID 0x6022) ->
 *                            MOD_RD_SHMEM (0x07001001, IID 0x6021)
 *   - Shared DMA capture window at reach_buffer + 0x8000 (4 slots of 960 frames @ 48 kHz)
 *   - Exposes 48 kHz 16-bit PCM capture on both /dev/annibale-mic and /dev/annibale-audio read()
 */

#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <miscfs/devfs/devfs.h>
#include <pexpert/pexpert.h>
#include <sys/conf.h>
#include <sys/errno.h>
#include <sys/fcntl.h>
#include <sys/param.h>
#include <sys/proc.h>
#include <sys/annibale_audio.h>
#include <sys/annibale_rest.h>
#include <sys/systm.h>
#include <sys/uio.h>
#include <sys/vnode.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern bool annibale_adsp_is_hw_up(void);
extern bool annibale_adsp_gpr_send(const void *pkt, uint32_t len, uint32_t wait_ms,
    uint32_t *rsp_opcode, uint32_t *rsp_words, uint32_t max_words);
extern bool annibale_audio_reach_dma_info(volatile uint8_t **va_out, uint64_t *pa_out,
    uint64_t *dsp_addr_out, uint32_t *map_handle_out);
extern bool annibale_audio_reach_init_pending(void);
extern bool annibale_audio_reach_send_cmd(const void *raw_pkt, uint32_t raw_len, const char *descr,
    uint32_t *rsp_opcode, uint32_t *rsp_words, uint32_t max_words);

bool annibale_mic_gpr_event(uint32_t src_port, uint32_t dst_port, uint32_t opcode,
    const void *payload, uint32_t len);

#define say(...) printf("dmic: " __VA_ARGS__)

/* Hardware physical addresses on SM8750 (annibale) */
#define TLMM_PHYS               0x0f100000UL
#define TLMM_SIZE               0x00150000UL
#define PIN_DMIC23_EN           182u
#define PIN_DMIC01_EN           183u

#define VA_MACRO_PHYS           0x07660000UL
#define VA_MACRO_SIZE           0x00002000UL
#define LPI_TLMM_PHYS           0x07760000UL
#define LPI_TLMM_SIZE           0x00030000UL
#define TX_MACRO_PHYS           0x06AE0000UL
#define TX_MACRO_SIZE           0x00020000UL
#define VA_SWRM_PHYS            0x07630000UL  /* va-macro's own SoundWire master (swr2) */
#define VA_SWRM_SIZE            0x00008000UL

/* AudioReach capture constants */
#define GPR_DOMAIN_ADSP         2u
#define GPR_DOMAIN_APPS         3u
#define OUR_MIC_PORT            0x2002u
#define APM_IID                 1u
#define PRM_IID                 2u

#define OP_GRAPH_OPEN           0x01001000u
#define OP_GRAPH_PREPARE        0x01001001u
#define OP_GRAPH_START          0x01001002u
#define OP_GRAPH_STOP           0x01001003u
#define OP_GRAPH_CLOSE          0x01001004u
#define OP_SET_CFG              0x01001006u
#define OP_READ_BUF             0x0400100bu
#define OP_READ_BUF_DONE        0x05001005u
#define GPR_BASIC_RSP_RESULT    0x02001005u
#define PRM_CMD_REQUEST_HW_RSC      0x0100100fu
#define PRM_CMD_RSP_REQUEST_HW_RSC  0x02001002u
#define PRM_CMD_RELEASE_HW_RSC      0x01001010u
#define PRM_CMD_RSP_RELEASE_HW_RSC  0x02001003u
#define PARAM_ID_RSC_AUDIO_HW_CLK   0x0800102cu
#define PARAM_ID_RSC_HW_CORE        0x08001032u
#define Q6PRM_HW_CORE_ID_LPASS      1u
#define Q6PRM_HW_CORE_ID_DCODEC     2u
#define Q6PRM_LPASS_CLK_ID_VA_MCLK  0x307u
#define Q6PRM_LPASS_CLK_ID_VA_2XMCLK 0x308u /* Q6PRM_LPASS_CLK_ID_VA_CORE_2X_MCLK */
#define Q6PRM_LPASS_CLK_ID_TX_MCLK  0x30cu /* Q6PRM_LPASS_CLK_ID_TX_CORE_MCLK */
#define Q6PRM_LPASS_CLK_SRC_INT     1u
#define Q6PRM_LPASS_CLK_ROOT_DEF    0u
#define VA_MACRO_MCLK_HZ            19200000u

#define MIC_PRM_LPASS_CORE          (1u << 0)
#define MIC_PRM_DCODEC_CORE         (1u << 1)
#define MIC_PRM_VA_MCLK             (1u << 2)
#define MIC_PRM_VA_2XMCLK           (1u << 3)
#define MIC_PRM_TX_MCLK             (1u << 4)

#define PARAM_ID_HW_EP_POWER_MODE_CFG 0x08001176u
#define PARAM_ID_HW_EP_DMA_DATA_ALIGN 0x08001233u
#define HW_EP_POWER_MODE_KEEPCLOCKS   2u   /* XO shutdown not allowed while capturing */
#define HW_EP_DMA_DATA_ALIGN_LSB      1u

#define MOD_RD_SHMEM            0x07001001u
#define MOD_PCM_CNV             0x07001003u
#define MOD_PCM_ENC             0x07001004u
#define MOD_MFC                 0x07001015u
#define MOD_LOG                 0x0700101Au
#define MOD_CODEC_DMA_SOURCE    0x07001024u

#define SG_CAPTURE              0x4003u
#define SG_MIC                  0x4007u

#define IID_CAP_SHMEM           0x6021u
#define IID_CAP_ENC             0x6022u
#define IID_CAP_CNV             0x6023u
#define IID_CAP_LOG             0x6024u
#define IID_CAP_MFC             0x6025u
#define IID_MIC_SOURCE          0x6071u
#define IID_MIC_LOG             0x6072u

#define MIC_RATE                48000u
#define MIC_PERIOD_FRAMES       960u            /* 20 ms @ 48 kHz */
#define MIC_PERIOD_BYTES        (MIC_PERIOD_FRAMES * sizeof(int16_t)) /* 1920 bytes mono */
#define MIC_OFFSET              0x8000u
#define MIC_SLOTS               4u
#define MIC_RING_SAMPLES        65536u          /* ~1.36 s at 48 kHz */
#define MIC_RING_MASK           (MIC_RING_SAMPLES - 1u)

static LCK_GRP_DECLARE(amic_lck_grp, "annibale-mic");
static LCK_MTX_DECLARE(amic_lock, &amic_lck_grp);
static lck_spin_t *amic_ring_lock;

static vm_offset_t tlmm_base;
static vm_offset_t lpi_tlmm_base;
static vm_offset_t va_swrm_base;
static vm_offset_t va_macro_base;
static vm_offset_t tx_macro_base;
static int16_t *mic_ring;
static uint32_t mic_ring_head;
static uint32_t mic_ring_tail;

static uint32_t mic_open_clients;
static uint32_t mic_graphs_opened; /* bit 0 SG_MIC, bit 1 SG_CAPTURE */
static bool mic_graphs_started;
static int mic_capture_error;
static bool mic_hw_prepared;
static uint32_t mic_prm_held;
static uint32_t mic_token = 500;
static uint32_t mic_intf_index = 4;   /* codec-DMA RXTX TX_CDC_DMA_TX_3; mic_intf= overrides */
static uint32_t mic_lpaif_type = 1;   /* LPAIF block: 1 RXTX, 2 WSA, 3 VA; mic_lpaif= overrides */
static uint32_t mic_ch_mask = 2;      /* AIF slot bitmask: decimator i feeds slot i upstream */
static uint32_t mic_v41 = 1;          /* LPASS codec v4.1 register sequence; mic_v41=0 forces legacy */
static uint32_t mic_dmic_sel = 1;     /* TX DEC1 input-mux index (shift 4 of 0x0108); mic_dmic= overrides */
static uint32_t mic_pmode = 0;        /* HW_EP power mode, as upstream sends; mic_pmode= overrides */
static uint32_t mic_noalign = 1;      /* upstream omits DMA_DATA_ALIGN on codec-DMA; mic_noalign=0 keeps it */

/* mic_sweep=1 walks these (lpaif,intf,dec,dmic,swr) combos: on each capture
 * stall, flat or empty stream and failed graph start the next combo is tried,
 * so one round covers the whole binding space instead of one boot per guess.
 * dec selects which VA decimator gets programmed (the TX DMA channel binds a
 * decimator; intf selects the channel). swr=1 selects SWR_MIC mux mode with
 * sel in CFG0[3:0]; the K90 dts routes DMICs over the SoundWire pins, so the
 * SWR_MIC5..10 channels are tried before the pin-DMIC space again. */
static const struct mic_combo { uint8_t lpaif, intf, dec, dmic, swr, mac; } mic_combos[] = {
	/* TX_CDC_DMA_TX_3..5 (intf 4..6 on the RXTX LPAIF): redwood's proven mic
	 * port is TX_CDC_DMA_TX_3 + decimator 1, and K90's own sound card routes
	 * "TX DMIC0..5" into "RX_TX DECx_INP" -> "TX DECx MUX". These lead since
	 * every booted sweep starts at index 0. */
	{1,4,1,1,0,1},{1,4,1,2,0,1},{1,4,1,3,0,1},{1,4,1,4,0,1},
	{1,4,1,5,0,1},{1,4,1,6,0,1},
	{1,4,0,1,0,1},{1,4,2,1,0,1},{1,4,3,1,0,1},{1,4,4,1,0,1},{1,4,5,1,0,1},
	{1,4,0,3,0,1},{1,4,2,3,0,1},{1,4,3,3,0,1},{1,4,4,3,0,1},{1,4,5,3,0,1},
	{1,4,0,5,0,1},{1,4,2,5,0,1},{1,4,3,5,0,1},{1,4,4,5,0,1},{1,4,5,5,0,1},
	{1,5,1,1,0,1},{1,5,1,3,0,1},{1,5,1,5,0,1},
	{1,6,1,1,0,1},{1,6,1,3,0,1},{1,6,1,5,0,1},
	/* is-used-swr-gpio=1 on the K90 va-macro: its DMICs ride the SoundWire
	 * pins, decoded by the SWR_MIC5..10 taps (three pairs -> CTL0..2). With
	 * the master now up these are the dts-prescribed path. */
	{3,1,0,5,1,0},{3,1,0,7,1,0},{3,1,0,9,1,0},
	{3,1,1,5,1,0},{3,1,1,7,1,0},{3,1,1,9,1,0},
	{3,1,2,5,1,0},{3,1,2,7,1,0},{3,1,2,9,1,0},
	{3,2,0,5,1,0},{3,2,0,7,1,0},{3,2,0,9,1,0},
	{3,3,0,5,1,0},{3,3,0,7,1,0},{3,3,0,9,1,0},
	/* Pin probes show live PDM on all three populated DMIC pairs, so the
	 * missing link is which VA TX interface carries which decimator. Walk
	 * the full (intf, dec) cross product on the live channel space; the
	 * diagonal is first since 1:1 mapping is the most likely. */
	{3,1,0,1,0,0},{3,2,1,3,0,0},{3,3,2,5,0,0},
	{3,1,0,2,0,0},{3,1,0,3,0,0},{3,1,0,4,0,0},{3,1,0,5,0,0},{3,1,0,6,0,0},
	{3,1,1,1,0,0},{3,1,1,2,0,0},{3,1,1,3,0,0},{3,1,1,4,0,0},{3,1,1,5,0,0},{3,1,1,6,0,0},
	{3,1,2,1,0,0},{3,1,2,2,0,0},{3,1,2,3,0,0},{3,1,2,4,0,0},{3,1,2,5,0,0},{3,1,2,6,0,0},
	{3,1,3,1,0,0},{3,1,3,2,0,0},{3,1,3,3,0,0},{3,1,3,4,0,0},{3,1,3,5,0,0},{3,1,3,6,0,0},
	{3,2,0,1,0,0},{3,2,0,2,0,0},{3,2,0,3,0,0},{3,2,0,4,0,0},{3,2,0,5,0,0},{3,2,0,6,0,0},
	{3,2,1,1,0,0},{3,2,1,2,0,0},{3,2,1,4,0,0},{3,2,1,5,0,0},{3,2,1,6,0,0},
	{3,2,2,1,0,0},{3,2,2,2,0,0},{3,2,2,3,0,0},{3,2,2,4,0,0},{3,2,2,5,0,0},{3,2,2,6,0,0},
	{3,2,3,1,0,0},{3,2,3,2,0,0},{3,2,3,3,0,0},{3,2,3,4,0,0},{3,2,3,5,0,0},{3,2,3,6,0,0},
	{3,3,0,1,0,0},{3,3,0,2,0,0},{3,3,0,3,0,0},{3,3,0,4,0,0},{3,3,0,5,0,0},{3,3,0,6,0,0},
	{3,3,1,1,0,0},{3,3,1,2,0,0},{3,3,1,3,0,0},{3,3,1,4,0,0},{3,3,1,5,0,0},{3,3,1,6,0,0},
	{3,3,2,1,0,0},{3,3,2,2,0,0},{3,3,2,3,0,0},{3,3,2,4,0,0},{3,3,2,6,0,0},
	{3,3,3,1,0,0},{3,3,3,2,0,0},{3,3,3,3,0,0},{3,3,3,4,0,0},{3,3,3,5,0,0},{3,3,3,6,0,0},
	/* TX macro (mac=1): the K90 sound card also routes "TX DMIC0..5" and its
	 * is-used-swr-gpio=0, so the LPI DMIC lanes may feed tx-macro decimators
	 * instead of the VA block. Its codec-DMA side is the RXTX LPAIF (type 1);
	 * AIF1..3 surface as intf 1..3, eight decimators, same mux fields. The
	 * DMIC lane clock is shared — the VA DMIC_CTL writes above already drive
	 * the pads, so the TX side only needs its mux + decimator + AIF binding. */
	{1,1,0,1,0,1},{1,1,0,2,0,1},{1,1,0,3,0,1},{1,1,0,4,0,1},
	{1,1,0,5,0,1},{1,1,0,6,0,1},{1,1,0,7,0,1},{1,1,0,8,0,1},
	{1,2,0,1,0,1},{1,2,0,5,0,1},{1,2,1,1,0,1},{1,2,1,5,0,1},
	{1,2,2,1,0,1},{1,2,2,5,0,1},{1,2,3,1,0,1},{1,2,3,5,0,1},
	{1,3,0,1,0,1},{1,3,0,5,0,1},{1,3,1,1,0,1},{1,3,1,5,0,1},
	{1,3,2,1,0,1},{1,3,2,5,0,1},{1,3,3,1,0,1},{1,3,3,5,0,1},
	{1,1,1,5,0,1},{1,1,2,5,0,1},{1,1,3,5,0,1},
	{2,1,0,1,0,0},{4,1,0,1,0,0},                           /* WSA / AXI */
};
static uint32_t mic_sweep;
static uint32_t mic_combo_idx;
static uint32_t mic_combo_fails;
static int32_t mic_win_min, mic_win_max;  /* min/max sample seen since the current combo */
static uint32_t mic_win_seen;             /* samples harvested under the current combo */
static uint32_t mic_win_sig;              /* samples strictly inside the rail values */
static uint64_t last_blocking_read_ns;
/* Only /dev/annibale-audio needs a read timestamp. The mic node has a last close. */
static volatile uint64_t mic_last_read_ns;
static volatile uint32_t mic_inflight_mask;
static uint32_t mic_slot_map_handle;
static uint64_t mic_slot_dsp_base;
static volatile uint8_t *mic_slot_dma_va;
static volatile bool mic_async_failed;
static uint32_t mic_sent_count;
static uint32_t mic_done_count;
static uint32_t mic_last_bytes, mic_peak;

/* ---- Packet builder helpers ------------------------------------------------------------------ */

struct mic_pkt {
	uint8_t  buf[1024];
	uint32_t len;
};

static void
mpkt_put32(struct mic_pkt *p, uint32_t val)
{
	if (p->len + 4 <= sizeof(p->buf)) {
		memcpy(p->buf + p->len, &val, 4);
		p->len += 4;
	}
}

static void
mpkt_put16(struct mic_pkt *p, uint16_t val)
{
	if (p->len + 2 <= sizeof(p->buf)) {
		memcpy(p->buf + p->len, &val, 2);
		p->len += 2;
	}
}

static void
mpkt_put8(struct mic_pkt *p, uint8_t val)
{
	if (p->len < sizeof(p->buf)) {
		p->buf[p->len++] = val;
	}
}

static void
mpkt_set32(struct mic_pkt *p, uint32_t off, uint32_t val)
{
	if (off + 4 <= sizeof(p->buf)) {
		memcpy(p->buf + off, &val, 4);
	}
}

static void
mpkt_pad_to(struct mic_pkt *p, uint32_t target)
{
	while (p->len < target && p->len < sizeof(p->buf)) {
		p->buf[p->len++] = 0;
	}
}

static void
mpkt_begin(struct mic_pkt *p, uint32_t src, uint32_t dst, uint32_t opcode)
{
	uint32_t tok = __atomic_add_fetch(&mic_token, 1u, __ATOMIC_RELAXED);
	p->len = 0;
	mpkt_put32(p, 0);
	mpkt_put32(p, GPR_DOMAIN_ADSP | (GPR_DOMAIN_APPS << 8));
	mpkt_put32(p, src);
	mpkt_put32(p, dst);
	mpkt_put32(p, tok);
	mpkt_put32(p, opcode);
}

static void
mpkt_finish(struct mic_pkt *p)
{
	mpkt_set32(p, 0, (6u << 4) | (p->len << 8));
}

static uint32_t
mpkt_cmd_begin(struct mic_pkt *p)
{
	uint32_t at = p->len;
	mpkt_put32(p, 0);
	mpkt_put32(p, 0);
	mpkt_put32(p, 0);
	mpkt_put32(p, 0);
	return at;
}

static void
mpkt_cmd_end(struct mic_pkt *p, uint32_t at)
{
	mpkt_set32(p, at + 12, p->len - at - 16);
}

static uint32_t
mpkt_param_begin(struct mic_pkt *p, uint32_t iid, uint32_t id)
{
	uint32_t at = p->len;
	mpkt_put32(p, iid);
	mpkt_put32(p, id);
	mpkt_put32(p, 0);
	mpkt_put32(p, 0);
	return at;
}

static void
mpkt_param_end(struct mic_pkt *p, uint32_t at)
{
	mpkt_pad_to(p, at + ((p->len - at + 7u) & ~7u));
	mpkt_set32(p, at + 8, p->len - at - 16);
}

struct mic_mod {
	uint32_t module;
	uint32_t iid;
	uint32_t inputs;
	uint32_t outputs;
};

struct mic_link {
	uint32_t from;
	uint32_t to;
};

static void
mpkt_graph_open(struct mic_pkt *p, uint32_t sg, uint32_t dir, const struct mic_mod *m,
    unsigned num_mods, const struct mic_link *links, unsigned num_links)
{
	mpkt_begin(p, OUR_MIC_PORT, APM_IID, OP_GRAPH_OPEN);
	uint32_t cmd = mpkt_cmd_begin(p);

	uint32_t at = mpkt_param_begin(p, APM_IID, 0x08001001); /* SUB_GRAPH_CONFIG */
	mpkt_put32(p, 1);
	mpkt_put32(p, sg);
	mpkt_put32(p, 3);
	mpkt_put32(p, 0x0800100e); mpkt_put32(p, 4); mpkt_put32(p, 2);  /* PERF_MODE low-latency */
	mpkt_put32(p, 0x0800100f); mpkt_put32(p, 4); mpkt_put32(p, dir);
	mpkt_put32(p, 0x08001010); mpkt_put32(p, 4); mpkt_put32(p, 2); /* SCENARIO_ID record */
	mpkt_param_end(p, at);

	at = mpkt_param_begin(p, APM_IID, 0x08001000); /* CONTAINER_CONFIG */
	mpkt_put32(p, 1);
	mpkt_put32(p, sg);
	mpkt_put32(p, 4);
	mpkt_put32(p, 0x08001011); mpkt_put32(p, 8); mpkt_put32(p, 1); mpkt_put32(p, 0x0b001001); /* GC */
	mpkt_put32(p, 0x08001012); mpkt_put32(p, 4); mpkt_put32(p, 4); /* GRAPH_POS global-dev */
	mpkt_put32(p, 0x08001013); mpkt_put32(p, 4); mpkt_put32(p, 8192);
	mpkt_put32(p, 0x08001014); mpkt_put32(p, 4); mpkt_put32(p, 2); /* PROC_DOMAIN ADSP */
	mpkt_param_end(p, at);

	at = mpkt_param_begin(p, APM_IID, 0x08001002);
	mpkt_put32(p, 1);
	mpkt_put32(p, sg);
	mpkt_put32(p, sg);
	mpkt_put32(p, num_mods);
	for (unsigned i = 0; i < num_mods; i++) {
		mpkt_put32(p, m[i].module);
		mpkt_put32(p, m[i].iid);
	}
	mpkt_param_end(p, at);

	at = mpkt_param_begin(p, APM_IID, 0x08001003);
	mpkt_put32(p, num_mods);
	for (unsigned i = 0; i < num_mods; i++) {
		mpkt_put32(p, m[i].iid);
		mpkt_put32(p, 1);
		mpkt_put32(p, 0x08001015);
		mpkt_put32(p, 8);
		mpkt_put32(p, m[i].inputs);
		mpkt_put32(p, m[i].outputs);
	}
	mpkt_param_end(p, at);

	if (num_links > 0) {
		at = mpkt_param_begin(p, APM_IID, 0x08001004);
		mpkt_put32(p, num_links);
		for (unsigned i = 0; i < num_links; i++) {
			mpkt_put32(p, links[i].from);
			mpkt_put32(p, 1);
			mpkt_put32(p, links[i].to);
			mpkt_put32(p, 2);
		}
		mpkt_param_end(p, at);
	}

	mpkt_cmd_end(p, cmd);
	mpkt_finish(p);
}

static bool
mic_graph_cmd(uint32_t opcode, uint32_t sg, const char *descr)
{
	struct mic_pkt p;
	mpkt_begin(&p, OUR_MIC_PORT, APM_IID, opcode);
	uint32_t cmd = mpkt_cmd_begin(&p);
	uint32_t at = mpkt_param_begin(&p, APM_IID, 0x08001005);
	mpkt_put32(&p, 1);
	mpkt_put32(&p, sg);
	mpkt_param_end(&p, at);
	mpkt_cmd_end(&p, cmd);
	mpkt_finish(&p);
	return annibale_audio_reach_send_cmd(p.buf, p.len, descr, NULL, NULL, 0);
}

/* A graph command issued while the DSP still drains the previous transition
 * answers with a non-zero status; the same command succeeds on retry. */
static bool
mic_graph_cmd_retry(uint32_t opcode, uint32_t sg, const char *descr)
{
	for (unsigned attempt = 0; attempt < 3; attempt++) {
		if (mic_graph_cmd(opcode, sg, descr)) {
			return true;
		}
		delay_for_interval(60, NSEC_PER_MSEC);
	}
	return false;
}

#include "annibale_mic_hw.inc"

/* Stop capture subgraphs and clear stale ring/inflight state; caller holds amic_lock. */
static void
stop_capture_graphs(void)
{
	if (mic_graphs_started) {
		say("capture stops: %u reads asked, %u done, the last of %u bytes, loudest sample %u\n",
		    mic_sent_count, mic_done_count, mic_last_bytes, mic_peak);
		mic_peak = 0;
		(void)mic_graph_cmd(OP_GRAPH_STOP, SG_CAPTURE, "STOP SG_CAPTURE");
		(void)mic_graph_cmd(OP_GRAPH_STOP, SG_MIC, "STOP SG_MIC");
		__atomic_store_n(&mic_graphs_started, false, __ATOMIC_RELEASE);
	}
	mic_hw_release();
	annibale_busy(ANNIBALE_BUSY_MICROPHONE, false);
	lck_spin_lock(amic_ring_lock);
	mic_inflight_mask = 0;
	mic_ring_head = 0;
	mic_ring_tail = 0;
	lck_spin_unlock(amic_ring_lock);
	__atomic_store_n(&mic_async_failed, false, __ATOMIC_RELEASE);
	__atomic_store_n(&mic_last_read_ns, 0, __ATOMIC_RELEASE);
	last_blocking_read_ns = 0;
	thread_wakeup((event_t)__DEVOLATILE(void *, &mic_inflight_mask));
}

static bool
queue_capture_slot_async(uint32_t slot, volatile uint8_t *dma_va, uint64_t dsp_base, uint32_t map_handle)
{
	struct mic_pkt p;
	uint64_t slot_addr = dsp_base + MIC_OFFSET + (uint64_t)slot * MIC_PERIOD_BYTES;

	__builtin_arm_dsb(0xf);
	mpkt_begin(&p, OUR_MIC_PORT, IID_CAP_SHMEM, OP_READ_BUF);
	mpkt_put32(&p, (uint32_t)slot_addr);
	mpkt_put32(&p, (uint32_t)(slot_addr >> 32));
	mpkt_put32(&p, map_handle);
	mpkt_put32(&p, MIC_PERIOD_BYTES);
	mpkt_put32(&p, 0); /* metadata address */
	mpkt_put32(&p, 0); /* metadata address MSW */
	mpkt_put32(&p, 0); /* metadata map handle */
	mpkt_put32(&p, 0); /* metadata size */
	mpkt_finish(&p);

	lck_spin_lock(amic_ring_lock);
	mic_slot_dma_va = dma_va;
	mic_slot_dsp_base = dsp_base;
	mic_slot_map_handle = map_handle;
	mic_inflight_mask |= (1u << slot);
	lck_spin_unlock(amic_ring_lock);

	if (!annibale_adsp_gpr_send(p.buf, p.len, 0, NULL, NULL, 0)) {
		lck_spin_lock(amic_ring_lock);
		mic_inflight_mask &= ~(1u << slot);
		lck_spin_unlock(amic_ring_lock);
		return false;
	}
	lck_spin_lock(amic_ring_lock);
	mic_sent_count++;
	lck_spin_unlock(amic_ring_lock);
	return true;
}

/* ---- Continuous 48 kHz Capture Ring --------------------------------------------------------- */

static void
harvest_capture_period(uint32_t slot, volatile uint8_t *dma_va, uint32_t valid_bytes)
{
	int16_t period_mono[MIC_PERIOD_FRAMES];
	uint32_t valid_samples = valid_bytes / sizeof(int16_t);
	if (dma_va == NULL || valid_samples > MIC_PERIOD_FRAMES) return;
	int16_t period_stereo[MIC_PERIOD_FRAMES * 2];
	if (dma_va != NULL) {
		volatile int16_t *hw = (volatile int16_t *)(volatile void *)(dma_va + MIC_OFFSET + slot * MIC_PERIOD_BYTES);
		for (uint32_t i = 0; i < valid_samples; i++) {
			period_mono[i] = hw[i];
			uint32_t level = period_mono[i] < 0 ? (uint32_t)-(int32_t)period_mono[i] : (uint32_t)period_mono[i];
			if (level > mic_peak) {
				mic_peak = level;
			}
			if (period_mono[i] < mic_win_min) {
				mic_win_min = period_mono[i];
			}
			if (period_mono[i] > mic_win_max) {
				mic_win_max = period_mono[i];
			}
			if (period_mono[i] > -32767 && period_mono[i] < 32767) {
				mic_win_sig++;
			}
			mic_win_seen++;
		}
		mic_last_bytes = valid_bytes;
	}

	lck_spin_lock(amic_ring_lock);
	for (uint32_t i = 0; i < valid_samples; i++) {
		if ((mic_ring_head - mic_ring_tail) >= MIC_RING_SAMPLES) {
			mic_ring_tail++;
		}
		mic_ring[mic_ring_head & MIC_RING_MASK] = period_mono[i];
		mic_ring_head++;
	}
	lck_spin_unlock(amic_ring_lock);

	if (annibale_audio_recording_mic()) {
		for (uint32_t i = 0; i < valid_samples; i++) {
			period_stereo[2 * i] = period_mono[i];
			period_stereo[2 * i + 1] = period_mono[i];
		}
		annibale_audio_record_fed(period_stereo, valid_samples);
	}
}

bool
annibale_mic_gpr_event(uint32_t src_port, uint32_t dst_port, uint32_t opcode,
    const void *payload, uint32_t len)
{
	if (src_port != IID_CAP_SHMEM || dst_port != OUR_MIC_PORT || opcode != OP_READ_BUF_DONE) {
		static int stray_logged;
		/* While capture slots are in flight, every unmatched packet is suspect:
		 * the DSP may answer READ_BUF from another port or opcode, and the
		 * command's own basic response carries its accept/reject status. */
		if (mic_inflight_mask != 0 && stray_logged < 24) {
			uint32_t w0 = 0, w1 = 0;
			if (payload != NULL && len >= 8) {
				memcpy(&w0, payload, 4);
				memcpy(&w1, payload + 4, 4);
			}
			stray_logged++;
			say("capture stray packet: src %#x dst %#x opcode %#x len %u w0 %#x w1 %#x\n",
			    src_port, dst_port, opcode, len, w0, w1);
		}
		return false;
	}
	if (payload == NULL || len < 56u) {
		__atomic_store_n(&mic_async_failed, true, __ATOMIC_RELEASE);
		thread_wakeup((event_t)__DEVOLATILE(void *, &mic_inflight_mask));
		return true;
	}

	uint32_t words[14];
	memcpy(words, payload, sizeof(words));

	lck_spin_lock(amic_ring_lock);
	uint64_t dsp_base = mic_slot_dsp_base;
	uint32_t map_handle = mic_slot_map_handle;
	volatile uint8_t *dma_va = mic_slot_dma_va;
	uint32_t mask = mic_inflight_mask;
	lck_spin_unlock(amic_ring_lock);

	uint64_t cap_base = dsp_base + MIC_OFFSET;
	uint64_t done_addr = ((uint64_t)words[2] << 32) | words[1];
	bool addr_ok = (done_addr >= cap_base) &&
	    (done_addr < cap_base + (uint64_t)MIC_SLOTS * MIC_PERIOD_BYTES) &&
	    (((done_addr - cap_base) % MIC_PERIOD_BYTES) == 0);
	uint32_t slot = addr_ok ? (uint32_t)((done_addr - cap_base) / MIC_PERIOD_BYTES) : 0u;

	if (!addr_ok || (mask & (1u << slot)) == 0 || words[0] != 0 ||
	    words[3] != map_handle || words[4] > MIC_PERIOD_BYTES ||
	    (words[4] % sizeof(int16_t)) != 0 || words[13] != 0) {
		static bool refused_logged;
		if (!refused_logged) {
			refused_logged = true;
			say("read done refused: status %#x addr %#x:%#x handle %#x (ours %#x) size %u w5 %#x flags %#x "
			    "w9 %#x w13 %#x inflight %#x\n", words[0], words[2], words[1], words[3], map_handle,
			    words[4], words[5], words[8], words[9], words[13], mask);
		}
		__atomic_store_n(&mic_async_failed, true, __ATOMIC_RELEASE);
		if (addr_ok) {
			lck_spin_lock(amic_ring_lock);
			mic_inflight_mask &= ~(1u << slot);
			lck_spin_unlock(amic_ring_lock);
		}
		thread_wakeup((event_t)__DEVOLATILE(void *, &mic_inflight_mask));
		return true;
	}

	/* Harvest DMA period before releasing slot bit so feeder cannot overwrite it. */
	harvest_capture_period(slot, dma_va, words[4]);

	lck_spin_lock(amic_ring_lock);
	mic_inflight_mask &= ~(1u << slot);
	mic_done_count++;
	lck_spin_unlock(amic_ring_lock);
	thread_wakeup((event_t)__DEVOLATILE(void *, &mic_inflight_mask));
	return true;
}

/* Capture runs while a client holds the mic node, while the kernel records, or
 * while reads keep arriving — audiomxd polls /dev/annibale-audio (which never
 * opens the mic node) when the dedicated fd was refused. */
static bool
mic_capture_active(void)
{
	uint64_t last, now_ns = 0;

	if (__atomic_load_n(&mic_open_clients, __ATOMIC_ACQUIRE) != 0 || annibale_audio_recording_mic()) {
		return true;
	}
	last = __atomic_load_n(&mic_last_read_ns, __ATOMIC_ACQUIRE);
	if (last == 0) {
		return false;
	}
	absolutetime_to_nanoseconds(mach_absolute_time(), &now_ns);
	return now_ns >= last && now_ns - last < 3u * NSEC_PER_SEC;
}

/* True while AudioReach is still bringing up ADSP GPR and OP_MEM_MAP_DONE. */
static bool
mic_reach_waiting(void)
{
	volatile uint8_t *dma_va = NULL;
	uint64_t dma_pa = 0, dsp_addr = 0;
	uint32_t handle = 0;

	if (!annibale_audio_reach_init_pending()) {
		return false;
	}
	return !annibale_adsp_is_hw_up() ||
	    !annibale_audio_reach_dma_info(&dma_va, &dma_pa, &dsp_addr, &handle) ||
	    handle == 0;
}

__dead2
static void
mic_capture_thread(void *arg __unused, wait_result_t w __unused)
{
	uint32_t slot = 0, last_done = 0, stall_ticks = 0, flat_ticks = 0;

	say("capture feeder thread running\n");
	for (;;) {
		/* A last close must not race the decision to start the graphs. */
		lck_mtx_lock(&amic_lock);
		if (mic_capture_active()) {
			if (mic_capture_error == 0 && !mic_graphs_started && mic_reach_waiting()) {
				lck_mtx_unlock(&amic_lock);
				delay_for_interval(20, NSEC_PER_MSEC);
				continue;
			}
			if (mic_capture_error != 0 || (!mic_graphs_started && !start_capture_graphs())) {
				/* A combo the DSP refuses to start gets three attempts
				 * before the sweep moves on. */
				if (mic_sweep && mic_combo_idx + 1 < (uint32_t)(sizeof(mic_combos) / sizeof(mic_combos[0]))
				    && ++mic_combo_fails >= 3u) {
					say("mic sweep: combo %u refused to start, advancing\n", mic_combo_idx);
					mic_combo_idx++;
					mic_combo_fails = 0;
					mic_win_min = 0x7fffffff;
					mic_win_max = (int32_t)0x80000000;
					mic_win_seen = 0;
					mic_win_sig = 0;
					flat_ticks = 0;
					stall_ticks = 0;
					close_capture_graphs();
					lck_mtx_unlock(&amic_lock);
					continue;
				}
				if (!mic_sweep && mic_capture_error == 0 && !mic_graphs_started) {
					mic_capture_error = EIO;
					say("deferred mic capture start failed; capture stopped\n");
				}
				lck_mtx_unlock(&amic_lock);
				delay_for_interval(20, NSEC_PER_MSEC);
				continue;
			}
			mic_combo_fails = 0;
			if (__atomic_load_n(&mic_async_failed, __ATOMIC_ACQUIRE)) {
				stop_capture_graphs();
				mic_capture_error = EIO;
				lck_mtx_unlock(&amic_lock);
				say("capture DMA completion failed; capture stopped\n");
				continue;
			}

			volatile uint8_t *dma_va = NULL;
			uint64_t dma_pa = 0, dsp_addr = 0;
			uint32_t map_handle = 0;
			if (!annibale_audio_reach_dma_info(&dma_va, &dma_pa, &dsp_addr, &map_handle)) {
				stop_capture_graphs();
				mic_capture_error = EIO;
				lck_mtx_unlock(&amic_lock);
				say("capture DMA info unavailable; capture stopped\n");
				continue;
			}

			lck_spin_lock(amic_ring_lock);
			uint32_t mask = mic_inflight_mask;
			uint32_t done = mic_done_count;
			lck_spin_unlock(amic_ring_lock);
			uint32_t next_slot = slot;
			bool failed = false;
			static int queue_logged;
			if (queue_logged < 12) {
				queue_logged++;
				say("capture queue probe: mask %#x done %u err %d clients %u rec %d\n",
				    mask, done, mic_capture_error, mic_open_clients,
				    annibale_audio_recording_mic() ? 1 : 0);
			}

			for (uint32_t i = 0; i < MIC_SLOTS && mic_graphs_started; i++) {
				uint32_t s = (slot + i) % MIC_SLOTS;
				if ((mask & (1u << s)) != 0) {
					continue;
				}
				if (!queue_capture_slot_async(s, dma_va, dsp_addr, map_handle)) {
					stop_capture_graphs();
					mic_capture_error = EIO;
					say("capture DMA submission failed; capture stopped\n");
					failed = true;
					break;
				}
				next_slot = (s + 1u) % MIC_SLOTS;
				lck_spin_lock(amic_ring_lock);
				mask = mic_inflight_mask;
				lck_spin_unlock(amic_ring_lock);
			}
			slot = next_slot;
			uint32_t inflight = (uint32_t)__builtin_popcount(mask);
			/* A combo that answers reads but returns a constant sample
			 * stream counts as failed too: the decimator is reading a
			 * dead or floating DMIC line. All-zero is constant too —
			 * 0 sits between the rails, so it is not caught by the
			 * interior counter; compare min/max instead. */
			bool stalled = inflight > 0 && done == last_done && ++stall_ticks >= 25u;
			/* A stream that is constant, or that ever touches a rail
			 * value, is a dead/floating input — a live DMIC gives
			 * mid-scale samples only. Zero is inside the rails, so
			 * the interior counter alone can't tell rail mixes like
			 * {-32768, 0} from audio. */
			bool flat = mic_sweep && mic_win_seen > 200u &&
			    (mic_win_max == mic_win_min || mic_win_min <= -32768 ||
			     mic_win_max >= 32767) && ++flat_ticks >= 40u;
			bool empty = mic_sweep && mic_win_seen == 0 && done > 0 && ++flat_ticks >= 40u;
			if (!failed && (stalled || flat || empty)) {
				if (mic_sweep && mic_combo_idx + 1 < (uint32_t)(sizeof(mic_combos) / sizeof(mic_combos[0]))) {
					say("mic sweep: combo %u %s, advancing\n", mic_combo_idx,
					    stalled ? "stalled" : (empty ? "empty" : "flat"));
					mic_combo_idx++;
					mic_win_min = 0x7fffffff;
					mic_win_max = (int32_t)0x80000000;
					mic_win_seen = 0;
					mic_win_sig = 0;
					flat_ticks = 0;
					stop_capture_graphs();
					close_capture_graphs();
					lck_mtx_unlock(&amic_lock);
					stall_ticks = 0;
					continue;
				}
				stop_capture_graphs();
				mic_capture_error = EIO;
				lck_mtx_unlock(&amic_lock);
				say("capture DMA completion stalled; capture stopped\n");
				stall_ticks = 0;
				continue;
			}
			if (mic_sweep && mic_win_sig > 64u && mic_win_min > -32768 &&
			    mic_win_max < 32767 && mic_win_max - mic_win_min > 100) {
				mic_sweep = 0;
				say("mic sweep: combo %u live (sample range %d..%d, %u interior), locking\n",
				    mic_combo_idx, mic_win_min, mic_win_max, mic_win_sig);
			}
			lck_mtx_unlock(&amic_lock);
			if (failed) {
				continue;
			}
			if (inflight == 0 || done != last_done) {
				if (mic_sweep && done != last_done && mic_win_seen == 0) {
					say("mic sweep: combo %u first done %u\n", mic_combo_idx, done);
				}
				last_done = done;
				stall_ticks = 0;
			}

			assert_wait_timeout((event_t)__DEVOLATILE(void *, &mic_inflight_mask),
			    THREAD_INTERRUPTIBLE, 25, NSEC_PER_MSEC);
			lck_spin_lock(amic_ring_lock);
			bool can_step = (__builtin_popcount(mic_inflight_mask) < (int)MIC_SLOTS) ||
			    __atomic_load_n(&mic_async_failed, __ATOMIC_ACQUIRE);
			lck_spin_unlock(amic_ring_lock);
			if (!can_step) {
				can_step = !mic_capture_active();
			}
			if (can_step) {
				clear_wait(current_thread(), THREAD_AWAKENED);
			} else {
				thread_block(THREAD_CONTINUE_NULL);
			}
		} else {
			if (mic_graphs_started) {
				stop_capture_graphs();
			}
			lck_mtx_unlock(&amic_lock);
			last_done = 0;
			stall_ticks = 0;
			/* At rest, park strictly on open/read wakeups with no periodic polling timer. */
			assert_wait((event_t)&mic_open_clients, THREAD_INTERRUPTIBLE);
			if (mic_capture_active() || __atomic_load_n(&mic_graphs_started, __ATOMIC_ACQUIRE)) {
				clear_wait(current_thread(), THREAD_AWAKENED);
			} else {
				thread_block(THREAD_CONTINUE_NULL);
			}
		}
	}
}

/* ---- /dev/annibale-mic and /dev/annibale-audio read() implementation --------------------------- */

int annibale_mic_read(struct uio *uio, int ioflag);
void annibale_mic_init(void);

static int
mic_read_samples(struct uio *uio, int ioflag, bool via_audio)
{
	int16_t chunk[1024];
	int error = 0;
	bool nonblock = (ioflag & IO_NDELAY) != 0;
	bool moved_any = false;

	if (mic_ring == NULL) {
		return ENXIO;
	}

	lck_mtx_lock(&amic_lock);
	bool starting = !mic_graphs_started;
	bool waiting = starting && mic_capture_error == 0 && mic_reach_waiting();
	if (mic_capture_error != 0 || (starting && !waiting && !start_capture_graphs())) {
		lck_mtx_unlock(&amic_lock);
		return EIO;
	}
	if (via_audio) {
		uint64_t read_at_ns = 0;
		absolutetime_to_nanoseconds(mach_absolute_time(), &read_at_ns);
		__atomic_store_n(&mic_last_read_ns, read_at_ns, __ATOMIC_RELEASE);
	}
	lck_mtx_unlock(&amic_lock);
	if (starting) {
		thread_wakeup((event_t)&mic_open_clients);
	}

	/*
	 * For blocking callers (not O_NONBLOCK), pace reads at 48 kHz wall-clock rate so
	 * direct readers (cat / dd / test tools) receive samples at 48,000 frames/s.
	 * For O_NONBLOCK callers (audiomxd CoreAudio IO thread), return only available
	 * samples without zero-padding so short reads surface to the HAL accurately.
	 */
	user_ssize_t total_req_bytes = uio_resid(uio);
	if (!nonblock && total_req_bytes >= 2) {
		uint64_t now_ns = 0;
		absolutetime_to_nanoseconds(mach_absolute_time(), &now_ns);
		uint64_t req_samples = (uint64_t)total_req_bytes / sizeof(int16_t);
		uint64_t need_ns = (req_samples * NSEC_PER_SEC) / MIC_RATE;
		uint64_t prev_ns = last_blocking_read_ns;
		if (prev_ns != 0 && now_ns < prev_ns + need_ns) {
			uint64_t wait_ns = (prev_ns + need_ns) - now_ns;
			if (wait_ns > 100 * NSEC_PER_MSEC) {
				wait_ns = 20 * NSEC_PER_MSEC;
			}
			delay_for_interval((uint32_t)(wait_ns / 1000ULL), NSEC_PER_USEC);
			absolutetime_to_nanoseconds(mach_absolute_time(), &now_ns);
		}
		last_blocking_read_ns = now_ns;
	}

	while (uio_resid(uio) >= (user_ssize_t)sizeof(int16_t)) {
		user_ssize_t bytes = uio_resid(uio);
		if (bytes > (user_ssize_t)sizeof(chunk)) {
			bytes = sizeof(chunk);
		}
		bytes -= bytes % (user_ssize_t)sizeof(int16_t);
		uint32_t want = (uint32_t)(bytes / (user_ssize_t)sizeof(int16_t));
		uint32_t take = 0;

		lck_spin_lock(amic_ring_lock);
		uint32_t avail = mic_ring_head - mic_ring_tail;
		if (nonblock) {
			take = avail < want ? avail : want;
			for (uint32_t i = 0; i < take; i++) {
				chunk[i] = mic_ring[mic_ring_tail & MIC_RING_MASK];
				mic_ring_tail++;
			}
		} else {
			take = want;
			for (uint32_t i = 0; i < want; i++) {
				if (mic_ring_tail != mic_ring_head) {
					chunk[i] = mic_ring[mic_ring_tail & MIC_RING_MASK];
					mic_ring_tail++;
				} else {
					chunk[i] = 0;
				}
			}
		}
		lck_spin_unlock(amic_ring_lock);

		if (nonblock && take == 0) {
			if (!moved_any) {
				error = EAGAIN;
			}
			break;
		}
		error = uiomove((caddr_t)chunk, (int)(take * (uint32_t)sizeof(int16_t)), uio);
		if (error != 0) {
			break;
		}
		moved_any = true;
		if (nonblock && take < want) {
			break;
		}
	}
	return error;
}

int
annibale_mic_read(struct uio *uio, int ioflag)
{
	return mic_read_samples(uio, ioflag, true);
}

static int
mic_cdev_open(__unused dev_t dev, __unused int flags, __unused int devtype, struct proc *p)
{
	static int open_logged;
	char who[32] = "?";

	if (p != NULL) {
		proc_name(proc_selfpid(), who, sizeof(who));
	}
	lck_mtx_lock(&amic_lock);
	if (mic_ring == NULL) {
		lck_mtx_unlock(&amic_lock);
		return ENXIO;
	}
	if (mic_open_clients == 0 && mic_capture_error != 0) {
		stop_capture_graphs();
		mic_capture_error = 0;
	}
	bool deferred = false;
	if (mic_capture_error != 0) {
		if (open_logged < 12) {
			open_logged++;
			say("mic open refused: pid %d (%s) err %d\n",
			    proc_selfpid(), who, mic_capture_error);
		}
		lck_mtx_unlock(&amic_lock);
		return EIO;
	}
	if (!mic_graphs_started) {
		if (mic_reach_waiting()) {
			deferred = true;
		} else if (!start_capture_graphs()) {
			if (open_logged < 12) {
				open_logged++;
				say("mic open refused: pid %d (%s) err %d\n",
				    proc_selfpid(), who, mic_capture_error);
			}
			lck_mtx_unlock(&amic_lock);
			return EIO;
		}
	}
	__atomic_add_fetch(&mic_open_clients, 1u, __ATOMIC_RELEASE);
	if (open_logged < 12) {
		open_logged++;
		say("mic open%s: pid %d (%s) clients %u\n",
		    deferred ? " deferred (AudioReach init pending)" : "",
		    proc_selfpid(), who, mic_open_clients);
	}
	lck_mtx_unlock(&amic_lock);
	thread_wakeup((event_t)&mic_open_clients);
	return 0;
}

static int
mic_cdev_close(__unused dev_t dev, __unused int flags, __unused int devtype, __unused struct proc *p)
{
	static int close_logged;
	char who[32] = "?";

	if (p != NULL) {
		proc_name(proc_selfpid(), who, sizeof(who));
	}
	lck_mtx_lock(&amic_lock);
	__atomic_store_n(&mic_open_clients, 0u, __ATOMIC_RELEASE);  /* Only the last close comes here. */
	if (close_logged < 12) {
		close_logged++;
		say("mic close: pid %d (%s) clients %u rec %d\n",
		    proc_selfpid(), who,
		    mic_open_clients, annibale_audio_recording_mic() ? 1 : 0);
	}
	if (!mic_capture_active()) {
		stop_capture_graphs();
		mic_capture_error = 0;
	}
	lck_mtx_unlock(&amic_lock);
	thread_wakeup((event_t)&mic_open_clients);
	return 0;
}

static int
mic_cdev_read(__unused dev_t dev, struct uio *uio, int ioflag)
{
	return mic_read_samples(uio, ioflag, false);
}

static const struct cdevsw mic_cdevsw = {
	.d_open = mic_cdev_open,
	.d_close = mic_cdev_close,
	.d_read = mic_cdev_read,
	.d_write = eno_rdwrt,
	.d_ioctl = eno_ioctl,
	.d_stop = eno_stop,
	.d_reset = eno_reset,
	.d_select = eno_select,
	.d_mmap = eno_mmap,
	.d_strategy = eno_strat,
	.d_type = 0
};

void
annibale_mic_init(void)
{
	say("initializing LPASS DMIC / VA Macro / AudioReach microphone subsystem...\n");

	if (amic_ring_lock == NULL) {
		amic_ring_lock = lck_spin_alloc_init(&amic_lck_grp, LCK_ATTR_NULL);
	}
	if (mic_ring == NULL) {
		mic_ring = kalloc_data(MIC_RING_SAMPLES * sizeof(int16_t), Z_WAITOK | Z_ZERO);
	}

	int major = cdevsw_add(-1, &mic_cdevsw);
	if (major < 0 || devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "annibale-mic") == NULL) {
		say("warning: could not create /dev/annibale-mic node\n");
	} else {
		say("registered /dev/annibale-mic (major %d)\n", major);
	}

	uint32_t mic_boot = 0;
	if (PE_parse_boot_argn("mic", &mic_boot, sizeof(mic_boot)) && mic_boot > 0) {
		mic_open_clients = 1;
	}
	if (PE_parse_boot_argn("mic_intf", &mic_boot, sizeof(mic_boot))) {
		mic_intf_index = mic_boot;
		say("codec-DMA interface index forced to %u (mic_intf)\n", mic_intf_index);
	}
	if (PE_parse_boot_argn("mic_lpaif", &mic_boot, sizeof(mic_boot))) {
		mic_lpaif_type = mic_boot;
		say("codec-DMA LPAIF type forced to %u (mic_lpaif)\n", mic_lpaif_type);
	}
	if (PE_parse_boot_argn("mic_v41", &mic_boot, sizeof(mic_boot))) {
		mic_v41 = mic_boot;
		say("VA macro v4.1 register sequence forced to %u (mic_v41)\n", mic_v41);
	}
	if (PE_parse_boot_argn("mic_dmic", &mic_boot, sizeof(mic_boot))) {
		mic_dmic_sel = mic_boot;
		say("TX DEC1 input-mux index forced to %u (mic_dmic)\n", mic_dmic_sel);
	}
	if (PE_parse_boot_argn("mic_pmode", &mic_boot, sizeof(mic_boot))) {
		mic_pmode = mic_boot;
		say("codec-DMA power mode forced to %u (mic_pmode)\n", mic_pmode);
	}
	if (PE_parse_boot_argn("mic_noalign", &mic_boot, sizeof(mic_boot))) {
		mic_noalign = mic_boot;
		say("codec-DMA DMA_DATA_ALIGN param %s (mic_noalign)\n", mic_noalign ? "omitted" : "kept");
	}
	if (PE_parse_boot_argn("mic_sweep", &mic_boot, sizeof(mic_boot))) {
		mic_sweep = mic_boot;
		say("codec-DMA binding sweep %s (mic_sweep)\n", mic_sweep ? "enabled" : "disabled");
	}
	if (PE_parse_boot_argn("mic_combo", &mic_boot, sizeof(mic_boot))) {
		mic_combo_idx = mic_boot;
		say("codec-DMA sweep start combo %u (mic_combo)\n", mic_combo_idx);
	}

	thread_t th;
	if (kernel_thread_start(mic_capture_thread, NULL, &th) == KERN_SUCCESS) {
		thread_set_thread_name(th, "annibale-mic-feeder");
		thread_deallocate(th);
	}
}
