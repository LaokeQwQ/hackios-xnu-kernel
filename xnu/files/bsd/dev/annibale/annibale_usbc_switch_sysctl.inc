/*
 * Included by annibale_battery.c under #ifdef KERNEL.
 * GH #31: On-demand, strictly read-only SE3 probe for fsa4480@42 (GPIO44/45)
 * exposed via read-only sysctl kern.annibale.usbc_switch_probe.
 *
 * Safety guarantees:
 *   - Never runs at boot or from any background thread/timer; executes only when
 *     explicitly queried via sysctl on K90 (annibale).
 *   - Emits zero I2C writes; reads only registers 0x00, 0x04, 0x05, 0x06, 0x07
 *     through annibale_usbc_sw_probe_readonly().
 *   - Saves and unconditionally restores both GPIO_CFG and GPIO_IO for GPIO44/45.
 *   - Does not touch hub_i2c0 (GPIO64/65), ldob15, I2S1, or DWC3.
 */
#ifndef ANNIBALE_USBC_SWITCH_SYSCTL_INC
#define ANNIBALE_USBC_SWITCH_SYSCTL_INC

#ifdef KERNEL
#include "annibale_usbc_switch.h"

#define USBC_SW_TLMM_OUT_BIT    (1u << 9)
#define USBC_SW_TLMM_IN_MASK    0x3fu

static LCK_GRP_DECLARE(usbc_sw_lck_grp, "annibale-usbc-sw");
static LCK_MTX_DECLARE(usbc_sw_lock, &usbc_sw_lck_grp);
static vm_offset_t usbc_sw_tlmm_sda;
static vm_offset_t usbc_sw_tlmm_scl;
static void (*usbc_s8_status_fn)(char *buf, size_t cap);

/* S8 UCSI & telemetry bridges (zero-overhead when unused; never hold pmic_glink_lock across TX). */
void annibale_usbc_set_ucsi_rx(void (*cb)(const void *data, uint32_t len));
bool annibale_usbc_glink_ready(uint32_t *gen_out);
int  annibale_usbc_glink_send(const void *data, uint32_t len);
void annibale_usbc_set_s8_status_fn(void (*fn)(char *buf, size_t cap));

void
annibale_usbc_set_ucsi_rx(void (*cb)(const void *data, uint32_t len))
{
	lck_mtx_lock(&pmic_glink_lock);
	pmic_glink_state.usbc_obs.ucsi_rx_cb = cb;
	lck_mtx_unlock(&pmic_glink_lock);
}

bool
annibale_usbc_glink_ready(uint32_t *gen_out)
{
	bool ready;
	uint32_t gen;

	lck_mtx_lock(&pmic_glink_lock);
	ready = pmic_glink_state.tx_fn != NULL;
	gen = pmic_glink_state.glink_gen;
	lck_mtx_unlock(&pmic_glink_lock);
	if (gen_out != NULL) {
		*gen_out = gen;
	}
	return ready;
}

int
annibale_usbc_glink_send(const void *data, uint32_t len)
{
	int (*tx_fn)(const void *, uint32_t);

	if (data == NULL || len == 0u || len > 512u) {
		return -1;
	}
	lck_mtx_lock(&pmic_glink_lock);
	tx_fn = pmic_glink_state.tx_fn;
	lck_mtx_unlock(&pmic_glink_lock);
	if (tx_fn == NULL) {
		return -1;
	}
	return tx_fn(data, len);
}

void
annibale_usbc_set_s8_status_fn(void (*fn)(char *buf, size_t cap))
{
	lck_mtx_lock(&usbc_sw_lock);
	usbc_s8_status_fn = fn;
	lck_mtx_unlock(&usbc_sw_lock);
}

struct usbc_sw_hw_ctx {
	vm_offset_t sda_base;
	vm_offset_t scl_base;
	uint32_t    in_cfg[2];
};

static inline vm_offset_t
usbc_sw_pin_base(const struct usbc_sw_hw_ctx *ctx, uint32_t gpio)
{
	return gpio == ANNIBALE_USBC_SW_SDA_GPIO ? ctx->sda_base : ctx->scl_base;
}

static uint32_t
usbc_sw_tlmm_read_cfg(void *vctx, uint32_t gpio)
{
	const struct usbc_sw_hw_ctx *ctx = (const struct usbc_sw_hw_ctx *)vctx;
	vm_offset_t base = usbc_sw_pin_base(ctx, gpio);
	return base != 0 ? *(volatile uint32_t *)(base + 0) : 0u;
}

static void
usbc_sw_tlmm_write_cfg(void *vctx, uint32_t gpio, uint32_t val)
{
	const struct usbc_sw_hw_ctx *ctx = (const struct usbc_sw_hw_ctx *)vctx;
	vm_offset_t base = usbc_sw_pin_base(ctx, gpio);
	if (base != 0) {
		*(volatile uint32_t *)(base + 0) = val;
		__asm__ volatile("dsb sy" ::: "memory");
	}
}

static inline void
usbc_sw_pause(void)
{
	delay_for_interval(5, NSEC_PER_USEC);
}

static inline uint32_t
usbc_sw_pin_in(const struct usbc_sw_hw_ctx *ctx, unsigned idx)
{
	vm_offset_t base = idx == 0u ? ctx->sda_base : ctx->scl_base;
	return (*(volatile uint32_t *)(base + 4)) & 1u;
}

static inline void
usbc_sw_pin_drive(const struct usbc_sw_hw_ctx *ctx, unsigned idx, bool high)
{
	vm_offset_t base = idx == 0u ? ctx->sda_base : ctx->scl_base;
	*(volatile uint32_t *)(base + 0) = ctx->in_cfg[idx] | (high ? 0u : USBC_SW_TLMM_OUT_BIT);
	__asm__ volatile("dsb sy" ::: "memory");
	usbc_sw_pause();
}

static bool
usbc_sw_scl_high(const struct usbc_sw_hw_ctx *ctx)
{
	usbc_sw_pin_drive(ctx, 1u, true);
	for (unsigned i = 0; i < 400u; i++) {
		if (usbc_sw_pin_in(ctx, 1u) != 0u) {
			return true;
		}
		usbc_sw_pause();
	}
	return false;
}

static bool
usbc_sw_start(const struct usbc_sw_hw_ctx *ctx)
{
	usbc_sw_pin_drive(ctx, 0u, true);
	if (!usbc_sw_scl_high(ctx) || usbc_sw_pin_in(ctx, 0u) == 0u) {
		return false;
	}
	usbc_sw_pin_drive(ctx, 0u, false);
	usbc_sw_pin_drive(ctx, 1u, false);
	return true;
}

static void
usbc_sw_stop(const struct usbc_sw_hw_ctx *ctx)
{
	usbc_sw_pin_drive(ctx, 1u, false);
	usbc_sw_pin_drive(ctx, 0u, false);
	(void)usbc_sw_scl_high(ctx);
	usbc_sw_pin_drive(ctx, 0u, true);
}

static bool
usbc_sw_send_byte(const struct usbc_sw_hw_ctx *ctx, uint8_t value)
{
	for (unsigned bit = 0; bit < 8u; bit++) {
		usbc_sw_pin_drive(ctx, 0u, (value & 0x80u) != 0u);
		if (!usbc_sw_scl_high(ctx)) {
			return false;
		}
		usbc_sw_pin_drive(ctx, 1u, false);
		value <<= 1;
	}
	usbc_sw_pin_drive(ctx, 0u, true);
	if (!usbc_sw_scl_high(ctx)) {
		return false;
	}
	bool ack = (usbc_sw_pin_in(ctx, 0u) == 0u);
	usbc_sw_pin_drive(ctx, 1u, false);
	return ack;
}

static bool
usbc_sw_read_byte(const struct usbc_sw_hw_ctx *ctx, uint8_t *out)
{
	uint8_t value = 0u;
	usbc_sw_pin_drive(ctx, 0u, true);
	for (unsigned bit = 0; bit < 8u; bit++) {
		if (!usbc_sw_scl_high(ctx)) {
			return false;
		}
		value = (uint8_t)((value << 1) | usbc_sw_pin_in(ctx, 0u));
		usbc_sw_pin_drive(ctx, 1u, false);
	}
	/* Single-byte read always ends with NACK. */
	usbc_sw_pin_drive(ctx, 0u, true);
	if (!usbc_sw_scl_high(ctx)) {
		return false;
	}
	usbc_sw_pin_drive(ctx, 1u, false);
	usbc_sw_pin_drive(ctx, 0u, true);
	*out = value;
	return true;
}

static bool
usbc_sw_i2c_read_reg8(void *vctx, uint32_t sda __unused, uint32_t scl __unused,
    uint8_t addr7, uint8_t reg, uint8_t *val_out)
{
	struct usbc_sw_hw_ctx *ctx = (struct usbc_sw_hw_ctx *)vctx;
	uint32_t sw_saved_cfg[2], sw_saved_io[2];
	uint8_t byte = 0u;
	bool ok = false;

	sw_saved_cfg[0] = *(volatile uint32_t *)(ctx->sda_base + 0);
	sw_saved_cfg[1] = *(volatile uint32_t *)(ctx->scl_base + 0);
	sw_saved_io[0] = (*(volatile uint32_t *)(ctx->sda_base + 4)) & 2u;
	sw_saved_io[1] = (*(volatile uint32_t *)(ctx->scl_base + 4)) & 2u;
	ctx->in_cfg[0] = (sw_saved_cfg[0] & ~(USBC_SW_TLMM_IN_MASK | USBC_SW_TLMM_OUT_BIT)) | 3u;
	ctx->in_cfg[1] = (sw_saved_cfg[1] & ~(USBC_SW_TLMM_IN_MASK | USBC_SW_TLMM_OUT_BIT)) | 3u;
	if ((ctx->in_cfg[0] & (1u << 11)) != 0u) {
		ctx->in_cfg[0] |= (1u << 12);
	}
	if ((ctx->in_cfg[1] & (1u << 11)) != 0u) {
		ctx->in_cfg[1] |= (1u << 12);
	}

	*(volatile uint32_t *)(ctx->sda_base + 0) = ctx->in_cfg[0];
	*(volatile uint32_t *)(ctx->scl_base + 0) = ctx->in_cfg[1];
	*(volatile uint32_t *)(ctx->sda_base + 4) = 0u;
	*(volatile uint32_t *)(ctx->scl_base + 4) = 0u;
	__asm__ volatile("dsb sy" ::: "memory");
	usbc_sw_pause();

	if (usbc_sw_pin_in(ctx, 0u) != 0u && usbc_sw_pin_in(ctx, 1u) != 0u) {
		ok = usbc_sw_start(ctx) &&
		    usbc_sw_send_byte(ctx, (uint8_t)(addr7 << 1)) &&
		    usbc_sw_send_byte(ctx, reg) &&
		    usbc_sw_start(ctx) &&
		    usbc_sw_send_byte(ctx, (uint8_t)((addr7 << 1) | 1u)) &&
		    usbc_sw_read_byte(ctx, &byte);
		usbc_sw_stop(ctx);
	}

	*(volatile uint32_t *)(ctx->sda_base + 4) = sw_saved_io[0];
	*(volatile uint32_t *)(ctx->scl_base + 4) = sw_saved_io[1];
	*(volatile uint32_t *)(ctx->sda_base + 0) = sw_saved_cfg[0];
	*(volatile uint32_t *)(ctx->scl_base + 0) = sw_saved_cfg[1];
	__asm__ volatile("dsb sy" ::: "memory");

	if (ok && val_out != NULL) {
		*val_out = byte;
	}
	return ok;
}

static int
usbc_switch_probe_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
    struct sysctl_req *req)
{
	char text[256];
	size_t used;

	if (!annibale_platform_is_annibale()) {
		used = (size_t)scnprintf(text, sizeof(text), "unsupported\n");
		return SYSCTL_OUT(req, text, used + 1u);
	}

	lck_mtx_lock(&usbc_sw_lock);
	if (usbc_sw_tlmm_sda == 0) {
		usbc_sw_tlmm_sda = ml_io_map(TLMM_PIN_PHYS(ANNIBALE_USBC_SW_SDA_GPIO), 0x1000);
	}
	if (usbc_sw_tlmm_scl == 0) {
		usbc_sw_tlmm_scl = ml_io_map(TLMM_PIN_PHYS(ANNIBALE_USBC_SW_SCL_GPIO), 0x1000);
	}
	if (usbc_sw_tlmm_sda == 0 || usbc_sw_tlmm_scl == 0) {
		lck_mtx_unlock(&usbc_sw_lock);
		used = (size_t)scnprintf(text, sizeof(text), "err=map_failed\n");
		return SYSCTL_OUT(req, text, used + 1u);
	}

	struct usbc_sw_hw_ctx ctx = {
		.sda_base = usbc_sw_tlmm_sda,
		.scl_base = usbc_sw_tlmm_scl,
	};
	struct annibale_usbc_probe_ops ops = {
		.ctx = &ctx,
		.tlmm_read_cfg = usbc_sw_tlmm_read_cfg,
		.tlmm_write_cfg = usbc_sw_tlmm_write_cfg,
		.i2c_read_reg8 = usbc_sw_i2c_read_reg8,
	};
	struct annibale_usbc_sw_snapshot snap;
	bzero(&snap, sizeof(snap));
	int rc = annibale_usbc_sw_probe_readonly(&ops, false, false, &snap);
	lck_mtx_unlock(&usbc_sw_lock);

	used = (size_t)scnprintf(text, sizeof(text),
	    "err=%d probed=%u id=%#04x chip=%u en=%#04x sel=%#04x st0=%#04x st1=%#04x "
	    "mode=%u dp_aux=%u sda_cfg=%#010x scl_cfg=%#010x\n",
	    rc, snap.probed ? 1u : 0u, (unsigned)snap.device_id, (unsigned)snap.chip,
	    (unsigned)snap.switch_enable, (unsigned)snap.switch_select,
	    (unsigned)snap.status0, (unsigned)snap.status1, (unsigned)snap.mode,
	    snap.dp_aux_active ? 1u : 0u, snap.saved_sda_cfg, snap.saved_scl_cfg);
	return SYSCTL_OUT(req, text, used + 1u);
}

static int
usbc_state_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
    struct sysctl_req *req)
{
	char text[1536];
	struct annibale_usbc_glink_obs obs;
	struct annibale_otg_source_state otg_st;
	struct mca_answer otg_b, otg_g;
	bool otg_src;
	void (*s8_fn)(char *, size_t);

	lck_mtx_lock(&pmic_glink_lock);
	obs = pmic_glink_state.usbc_obs;
	otg_st = pmic_glink_state.otg_state;
	otg_b = pmic_glink_state.mca[MCA_OTG_BOOST_EN];
	otg_g = pmic_glink_state.mca[MCA_OTG_GATE_EN];
	otg_src = mca_otg_sourcing_locked(mach_absolute_time());
	lck_mtx_unlock(&pmic_glink_lock);

	size_t used = (size_t)scnprintf(text, sizeof(text),
	    "otg src=%u notify=%u cp_cfg=%u boost=%d gate=%d n_cnt=%u/%u short=%u\n"
	    "ucsi rx=%u notify=%u read=%u wr=%u bad=%u op=%#x len=%u ret=%u cci=%#x n=%#x/%#x ver=%#x\n"
	    "ucsi_conn valid=%u conn=%u pwr_src=%u usb=%u ptype=%u hs=%u chg=%#x flg=%#x\n"
	    "altmode rx=%u op=%#x len=%u w=%#x/%#x/%#x other rx=%u last=%#x\n",
	    otg_src ? 1u : 0u, otg_st.notify_enable_boost ? 1u : 0u,
	    otg_st.notify_otg_cp_cfg ? 1u : 0u,
	    otg_b.valid ? otg_b.value : -1, otg_g.valid ? otg_g.value : -1,
	    otg_st.notify_boost_count, otg_st.notify_cp_count, otg_st.short_otg_notices,
	    obs.ucsi_rx_count, obs.ucsi_notify_count, obs.ucsi_read_count, obs.ucsi_write_rsp_count,
	    obs.ucsi_bad_count, obs.ucsi_last_op, obs.ucsi_last_len, obs.ucsi_last_ret,
	    obs.ucsi_last_cci, obs.ucsi_last_notify, obs.ucsi_last_receiver, (unsigned)obs.ucsi_version,
	    obs.ucsi_conn_valid ? 1u : 0u, obs.ucsi_connected ? 1u : 0u,
	    obs.ucsi_power_source ? 1u : 0u, obs.ucsi_usb_partner ? 1u : 0u,
	    (unsigned)obs.ucsi_partner_type, (unsigned)obs.ucsi_headset_kind,
	    (unsigned)obs.ucsi_conn_change, (unsigned)obs.ucsi_conn_flags,
	    obs.altmode_rx_count, obs.altmode_last_op, obs.altmode_last_len,
	    obs.altmode_last_w3, obs.altmode_last_w4, obs.altmode_last_w5,
	    obs.other_rx_count, obs.other_last_owner);

	lck_mtx_lock(&usbc_sw_lock);
	s8_fn = usbc_s8_status_fn;
	lck_mtx_unlock(&usbc_sw_lock);
	if (s8_fn != NULL && used + 2u < sizeof(text)) {
		size_t before = used;
		text[before] = '\0';
		s8_fn(text + before, sizeof(text) - before - 1u);
		size_t added = strlen(text + before);
		if (added > 0u) {
			used += added;
			if (text[used - 1u] != '\n' && used + 1u < sizeof(text)) {
				text[used++] = '\n';
				text[used] = '\0';
			}
		}
	}
	return SYSCTL_OUT(req, text, used + 1u);
}

SYSCTL_DECL(_kern_annibale);
SYSCTL_PROC(_kern_annibale, OID_AUTO, usbc_state, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, usbc_state_sysctl, "A",
    "Read-only Type-C OTG source state and passive PMIC GLINK UCSI/Altmode telemetry");
SYSCTL_PROC(_kern_annibale, OID_AUTO, usbc_switch_probe, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, usbc_switch_probe_sysctl, "A",
    "On-demand read-only fsa4480@42 (SE3 GPIO44/45) register probe");
#endif /* KERNEL */

#endif /* ANNIBALE_USBC_SWITCH_SYSCTL_INC */
