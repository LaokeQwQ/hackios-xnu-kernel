/*
 * annibale_ufshc_rpmb.inc - UFS RPMB W-LUN (0xC4) SCSI SPO/SPI/REQUEST SENSE
 * and read-only UFS Query Read Descriptor support for QTEE RPMB listener.
 * Included by annibale_ufshc.c after annibale_ufshc_rw.inc.
 */

#ifndef _ANNIBALE_UFSHC_RPMB_INC_
#define _ANNIBALE_UFSHC_RPMB_INC_

#define UPIU_QUERY_REQUEST      0x16u
#define UPIU_QUERY_RESPONSE     0x36u
#define UPIU_QUERY_FUNC_STD_RD  0x01u
#define UPIU_QUERY_OP_READ_DESC 0x01u
#define UPIU_QUERY_OP_READ_ATTR 0x03u

#define UFS_DESC_IDN_DEVICE     0x00u
#define UFS_DESC_IDN_UNIT       0x02u
#define UFS_DESC_IDN_GEOMETRY   0x07u
#define UFS_ATTR_IDN_CASE_ROUGH_TEMP 0x18u
#define UFS_TEMP_OFFSET_C       80
#define UFS_TEMP_MIN_RAW        40u     /* -40 C */
#define UFS_TEMP_MAX_RAW        205u    /* +125 C */
#define UFS_TEMP_CACHE_US       4000000ULL
#define UFS_TEMP_STALE_US       15000000ULL
#define UFS_TEMP_UNSUP_US       60000000ULL

#define UFS_WLUN_RPMB           0xc4u
#define UFS_RPMB_FRAME_SIZE     512u

/* Allow only single frames until the Geometry descriptor supplies bRPMB_ReadWriteSize. */
static uint32_t hc_rpmb_max_bytes = UFS_RPMB_FRAME_SIZE;

static bool
hc_rpmb_valid_length(uint32_t len)
{
	return len != 0 && len <= hc_rpmb_max_bytes && len <= hc_slot_buffer &&
	       len % UFS_RPMB_FRAME_SIZE == 0;
}

/*
 * Narrow whitelist extension for UFS RPMB (W-LUN 0xC4) and read-only
 * Query Read Descriptor (Device / RPMB Unit / Geometry).
 * Ordinary LUN READ/WRITE paths remain governed strictly by hc_refusal().
 */
static const char *
hc_refusal_rpmb_or_query(const uint8_t *upiu, uint32_t dw0)
{
	uint8_t tx = upiu[0] & 0x3fu;
	uint32_t dd = dw0 & UTRD_DD_MASK;

	if (tx == UPIU_QUERY_REQUEST) {
		uint8_t qfunc = upiu[5];
		uint8_t qop = upiu[12];
		uint8_t idn = upiu[13];
		uint8_t idx = upiu[14];
		uint8_t sel = upiu[15];
		uint16_t dlen = ((uint16_t)upiu[18] << 8) | upiu[19];

		if (dd != UTRD_DD_NONE) {
			return "QUERY REQUEST with unexpected data direction";
		}
		if (qfunc != UPIU_QUERY_FUNC_STD_RD) {
			return "QUERY REQUEST with non-read query function";
		}
		if (qop == UPIU_QUERY_OP_READ_ATTR) {
			if (dlen != 0u) {
				return "QUERY READ ATTR with non-zero length";
			}
			if (idn == UFS_ATTR_IDN_CASE_ROUGH_TEMP && idx == 0u && sel == 0u) {
				return NULL;
			}
			return "QUERY READ ATTR for unpermitted IDN/index/selector";
		}
		if (qop != UPIU_QUERY_OP_READ_DESC) {
			return "QUERY REQUEST other than standard READ DESCRIPTOR or READ ATTRIBUTE";
		}
		if (dlen == 0 || dlen > 255u) {
			return "QUERY READ DESCRIPTOR with invalid length";
		}
		if (idn == UFS_DESC_IDN_DEVICE || idn == UFS_DESC_IDN_GEOMETRY) {
			return idx == 0 ? NULL : "QUERY READ DESCRIPTOR non-zero index";
		}
		if (idn == UFS_DESC_IDN_UNIT) {
			return idx == UFS_WLUN_RPMB ? NULL : "QUERY READ UNIT DESCRIPTOR not for RPMB";
		}
		return "QUERY READ DESCRIPTOR for unpermitted IDN";
	}

	if (tx == UPIU_COMMAND && upiu[2] == UFS_WLUN_RPMB) {
		const uint8_t *cdb = upiu + 16;
		uint32_t expected = ((uint32_t)upiu[12] << 24) | ((uint32_t)upiu[13] << 16) |
		    ((uint32_t)upiu[14] << 8) | upiu[15];
		uint32_t cdb_len = ((uint32_t)cdb[6] << 24) | ((uint32_t)cdb[7] << 16) |
		    ((uint32_t)cdb[8] << 8) | cdb[9];

		if (upiu[4] & 0x0fu) {
			return "RPMB command not in SCSI command set";
		}
		if (cdb[0] == 0xa2u) { /* SECURITY PROTOCOL IN */
			if (dd != UTRD_DD_IN || (upiu[1] & UPIU_FLAG_READ) == 0 ||
			    (upiu[1] & UPIU_FLAG_WRITE) != 0) {
				return "RPMB SPI with wrong data direction or flags";
			}
			if (cdb[1] != 0xecu || cdb[2] != 0x00u || cdb[3] != 0x01u) {
				return "RPMB SPI with invalid security protocol header";
			}
			if (!hc_rpmb_valid_length(expected) || cdb_len != expected) {
				return "RPMB SPI with invalid transfer length";
			}
			return NULL;
		}
		if (cdb[0] == 0xb5u) { /* SECURITY PROTOCOL OUT */
			if (dd != UTRD_DD_OUT || (upiu[1] & UPIU_FLAG_WRITE) == 0 ||
			    (upiu[1] & UPIU_FLAG_READ) != 0) {
				return "RPMB SPO with wrong data direction or flags";
			}
			if (cdb[1] != 0xecu || cdb[2] != 0x00u || cdb[3] != 0x01u) {
				return "RPMB SPO with invalid security protocol header";
			}
			if (!hc_rpmb_valid_length(expected) || cdb_len != expected) {
				return "RPMB SPO with invalid transfer length";
			}
			return NULL;
		}
		if (cdb[0] == 0x03u) { /* REQUEST SENSE */
			if (dd != UTRD_DD_IN || (upiu[1] & UPIU_FLAG_READ) == 0 ||
			    (upiu[1] & UPIU_FLAG_WRITE) != 0 || expected == 0 || expected > 252u) {
				return "RPMB REQUEST SENSE with invalid flags or length";
			}
			return NULL;
		}
		return "unpermitted SCSI op on RPMB W-LUN";
	}

	return "unexpected RPMB or QUERY command";
}

static int
hc_wait_slot_done(struct hc_slot *s, const char *what)
{
	uint64_t started = mach_absolute_time();
	uint32_t bit = 1u << s->number;

	while ((hc_read(UFSHC_UTRLDBR) & bit) != 0 && hc_us_since(started) < hc_spin_us) {
		__builtin_arm_yield();
	}
	if ((hc_read(UFSHC_UTRLDBR) & bit) != 0) {
		lck_mtx_lock(&hc_lock);
		hc_sleeps++;
		os_atomic_inc(&hc_sync_waiters, relaxed);
		struct timespec wait_ts = { 0, 1 * 1000 * 1000 };
		while ((hc_read(UFSHC_UTRLDBR) & bit) != 0) {
			wait_result_t wr = msleep(&hc_sync_event, &hc_lock, PRIBIO, "ufshc-rpmb", &wait_ts);
			if (wr == THREAD_TIMED_OUT && hc_us_since(started) > TIMEOUT_MS * 1000ULL) {
				break;
			}
		}
		os_atomic_dec(&hc_sync_waiters, relaxed);
		lck_mtx_unlock(&hc_lock);
	}
	if ((hc_read(UFSHC_UTRLDBR) & bit) != 0) {
		hc_say("ufs: native: slot %u (%s) timed out (DBR %08x IS %08x)\n",
		    s->number, what, hc_read(UFSHC_UTRLDBR), hc_read(UFSHC_IS));
		hc_off();
		return ETIMEDOUT;
	}
	__asm__ volatile ("dsb sy" ::: "memory");
	return 0;
}

static int
ufshc_query_read_desc(uint8_t idn, uint8_t idx, uint8_t *out, uint16_t max_len, uint16_t *actual_len)
{
	struct hc_slot *s;
	struct hc_cmd c;
	volatile const uint8_t *r;
	uint16_t seg_len;
	int e;

	if (!hc_usable || !hc_in || hc_dead || hc_closed) {
		return ENXIO;
	}
	if (out == NULL || max_len == 0 || max_len > 255u) {
		return EINVAL;
	}
	s = hc_take(true);
	if (s == NULL) {
		return ENXIO;
	}

	bzero(&c, sizeof(c));
	c.upiu[0] = UPIU_QUERY_REQUEST;
	c.upiu[3] = (uint8_t)s->number;
	c.upiu[5] = UPIU_QUERY_FUNC_STD_RD;
	c.upiu[12] = UPIU_QUERY_OP_READ_DESC;
	c.upiu[13] = idn;
	c.upiu[14] = idx;
	c.upiu[18] = (uint8_t)(max_len >> 8);
	c.upiu[19] = (uint8_t)max_len;
	c.dw0 = UTRD_CT_UFS | UTRD_DD_NONE | UTRD_INT;

	e = hc_place(s, &c, 0);
	if (e == 0) {
		e = hc_ring(s);
	}
	if (e == 0) {
		e = hc_wait_slot_done(s, "QUERY READ DESC");
	}
	if (e == 0) {
		uint32_t ocs = s->utrd[2] & 0xffu;
		r = (volatile const uint8_t *)s->ucd + UCD_RESPONSE;
		if (ocs != OCS_SUCCESS || (r[0] & 0x3fu) != UPIU_QUERY_RESPONSE ||
		    r[3] != s->number || r[6] != 0) {
			hc_say("ufs: native: QUERY READ DESC idn=%u idx=%#x failed: OCS=%x rsp=%02x tag=%02x qresp=%02x\n",
			    idn, idx, ocs, r[0], r[3], r[6]);
			e = EIO;
		} else {
			seg_len = ((uint16_t)r[10] << 8) | r[11];
			if (seg_len > max_len) {
				seg_len = max_len;
			}
			for (uint16_t i = 0; i < seg_len; i++) {
				out[i] = r[32u + i];
			}
			if (actual_len != NULL) {
				*actual_len = seg_len;
			}
		}
	}
	if (e != ETIMEDOUT) {
		lck_mtx_lock(&hc_lock);
		hc_give(s);
		lck_mtx_unlock(&hc_lock);
	}
	return e;
}

static int
ufshc_rpmb_request_sense(void)
{
	struct hc_slot *s;
	struct hc_cmd c;
	uint32_t len = 18u;
	int e;

	if (!hc_usable || !hc_in || hc_dead || hc_closed) {
		return ENXIO;
	}
	s = hc_take(true);
	if (s == NULL) {
		return ENXIO;
	}

	bzero(s->data, len);
	FlushPoC_DcacheRegion((vm_offset_t)s->data, len);

	bzero(&c, sizeof(c));
	c.upiu[0] = UPIU_COMMAND;
	c.upiu[1] = UPIU_FLAG_READ;
	c.upiu[2] = UFS_WLUN_RPMB;
	c.upiu[3] = (uint8_t)s->number;
	c.upiu[15] = (uint8_t)len;
	c.upiu[16] = 0x03u; /* REQUEST SENSE */
	c.upiu[20] = (uint8_t)len;
	c.dw0 = UTRD_CT_UFS | UTRD_DD_IN | UTRD_INT;

	e = hc_place(s, &c, len);
	if (e == 0) {
		e = hc_ring(s);
	}
	if (e == 0) {
		e = hc_complete(s, "RPMB REQUEST SENSE", true);
	}
	if (e != ETIMEDOUT) {
		lck_mtx_lock(&hc_lock);
		hc_give(s);
		lck_mtx_unlock(&hc_lock);
	}
	return e;
}

int
ufshc_rpmb_get_info(uint32_t *size_mult_out, uint32_t *rel_wr_out)
{
	uint8_t dev_desc[64] = { 0 };
	uint8_t geom_desc[72] = { 0 };
	uint8_t unit_desc[36] = { 0 };
	uint16_t dev_len = 0, geom_len = 0, unit_len = 0;
	uint8_t spec_major;
	uint32_t size_mult, rel_wr;
	int e;

	if (size_mult_out == NULL || rel_wr_out == NULL) {
		return EINVAL;
	}
	e = ufshc_query_read_desc(UFS_DESC_IDN_DEVICE, 0, dev_desc, sizeof(dev_desc), &dev_len);
	if (e != 0 || dev_len < 18u) {
		return e != 0 ? e : EIO;
	}
	e = ufshc_query_read_desc(UFS_DESC_IDN_GEOMETRY, 0, geom_desc, sizeof(geom_desc), &geom_len);
	if (e != 0 || geom_len < 24u) {
		return e != 0 ? e : EIO;
	}
	e = ufshc_query_read_desc(UFS_DESC_IDN_UNIT, UFS_WLUN_RPMB, unit_desc, 35u, &unit_len);
	if (e != 0 || unit_len < 20u) {
		return e != 0 ? e : EIO;
	}

	spec_major = dev_desc[16];
	rel_wr = geom_desc[23];
	if (spec_major > 2u) {
		size_mult = (uint32_t)unit_desc[19] << 8;
	} else {
		uint32_t qblk_lo = ((uint32_t)unit_desc[15] << 24) | ((uint32_t)unit_desc[16] << 16) |
		    ((uint32_t)unit_desc[17] << 8) | unit_desc[18];
		size_mult = qblk_lo >> 1;
	}

	/* Match librpmb rpmb_ufs_init_cfi(): clear initial UNIT ATTENTION on W-LUN 0xC4. */
	(void)ufshc_rpmb_request_sense();

	hc_rpmb_max_bytes = (rel_wr ? rel_wr : 1u) * UFS_RPMB_FRAME_SIZE;
	*size_mult_out = size_mult;
	*rel_wr_out = rel_wr;
	hc_say("ufs: native: RPMB info: spec=%u.%u size_mult=%u rel_wr_sec_c=%u (desc lens %u/%u/%u)\n",
	    dev_desc[16], dev_desc[17], size_mult, rel_wr, dev_len, geom_len, unit_len);
	return 0;
}

static int
ufshc_rpmb_xfer(bool is_out, uint8_t *buf, uint32_t len)
{
	int e = EIO;

	if (!hc_usable || !hc_in || hc_dead || hc_closed) {
		return ENXIO;
	}
	if (buf == NULL || !hc_rpmb_valid_length(len)) {
		return EINVAL;
	}

	/* Allow one retry if the RPMB W-LUN reports UNIT ATTENTION (CHECK CONDITION). */
	for (int attempt = 0; attempt < 2; attempt++) {
		struct hc_slot *s = hc_take(true);
		struct hc_cmd c;
		volatile const uint8_t *r;

		if (s == NULL) {
			return ENXIO;
		}
		if (is_out) {
			memcpy(s->data, buf, len);
		} else {
			bzero(s->data, len);
		}
		FlushPoC_DcacheRegion((vm_offset_t)s->data, len);

		bzero(&c, sizeof(c));
		c.upiu[0] = UPIU_COMMAND;
		c.upiu[1] = is_out ? UPIU_FLAG_WRITE : UPIU_FLAG_READ;
		c.upiu[2] = UFS_WLUN_RPMB;
		c.upiu[3] = (uint8_t)s->number;
		c.upiu[12] = (uint8_t)(len >> 24);
		c.upiu[13] = (uint8_t)(len >> 16);
		c.upiu[14] = (uint8_t)(len >> 8);
		c.upiu[15] = (uint8_t)len;
		c.upiu[16] = is_out ? 0xb5u : 0xa2u;
		c.upiu[17] = 0xecu;
		c.upiu[18] = 0x00u;
		c.upiu[19] = 0x01u;
		c.upiu[22] = (uint8_t)(len >> 24);
		c.upiu[23] = (uint8_t)(len >> 16);
		c.upiu[24] = (uint8_t)(len >> 8);
		c.upiu[25] = (uint8_t)len;
		c.dw0 = UTRD_CT_UFS | (is_out ? UTRD_DD_OUT : UTRD_DD_IN) | UTRD_INT;

		e = hc_place(s, &c, len);
		if (e == 0) {
			e = hc_ring(s);
		}
		if (e == 0) {
			e = hc_wait_slot_done(s, is_out ? "RPMB SPO" : "RPMB SPI");
		}
		bool retry_ua = false;
		if (e == 0) {
			uint32_t ocs = s->utrd[2] & 0xffu;
			r = (volatile const uint8_t *)s->ucd + UCD_RESPONSE;
			if (ocs == OCS_SUCCESS && (r[0] & 0x3fu) == UPIU_RESPONSE &&
			    r[3] == s->number && r[6] == 0 && r[7] == 0) {
				if (!is_out) {
					FlushPoC_DcacheRegion((vm_offset_t)s->data, len);
					memcpy(buf, s->data, len);
				}
			} else if (ocs == OCS_SUCCESS && (r[0] & 0x3fu) == UPIU_RESPONSE &&
			    r[3] == s->number && r[6] == 0 && r[7] == 0x02u &&
			    (r[34 + 2] & 0x0fu) == 0x06u && attempt == 0) {
				retry_ua = true;
				e = EIO;
			} else {
				hc_say("ufs: native: %s failed: OCS=%x rsp=%02x status=%02x sk=%x asc=%02x\n",
				    is_out ? "RPMB SPO" : "RPMB SPI", ocs, r[6], r[7],
				    r[34 + 2] & 0x0fu, r[34 + 12]);
				e = EIO;
			}
		}
		if (e != ETIMEDOUT) {
			lck_mtx_lock(&hc_lock);
			hc_give(s);
			lck_mtx_unlock(&hc_lock);
		}
		if (!retry_ua) {
			break;
		}
	}
	return e;
}

int
ufshc_rpmb_spo(const uint8_t *buf, uint32_t len)
{
	return ufshc_rpmb_xfer(true, __DECONST(uint8_t *, buf), len);
}

int
ufshc_rpmb_spi(uint8_t *buf, uint32_t len)
{
	return ufshc_rpmb_xfer(false, buf, len);
}

/* ---- Read-only JEDEC UFS 3.1/4.0 bCaseRoughTemp (IDN 0x18) for P10 TN0n ---- */

static LCK_MTX_DECLARE(ufs_temp_lock, &hc_lck_grp);
static bool ufs_temp_have;
static int32_t ufs_temp_deci_c;
static uint32_t ufs_temp_raw;
static uint64_t ufs_temp_at;
static uint64_t ufs_temp_unsup_at;

static inline int
ufshc_decode_case_temp(uint32_t raw_attr, int32_t *deci_c_out)
{
	if (raw_attr == 0u) {
		return ENODATA;
	}
	if (raw_attr > 0xffu || raw_attr < UFS_TEMP_MIN_RAW || raw_attr > UFS_TEMP_MAX_RAW) {
		return ERANGE;
	}
	if (deci_c_out != NULL) {
		*deci_c_out = ((int32_t)raw_attr - UFS_TEMP_OFFSET_C) * 10;
	}
	return 0;
}

static int
ufshc_query_read_attr_temp(uint32_t *raw_out)
{
	struct hc_slot *s;
	struct hc_cmd c;
	volatile const uint8_t *r;
	int e;

	if (!hc_usable || !hc_in || hc_dead || hc_closed) {
		return ENXIO;
	}
	if (raw_out == NULL) {
		return EINVAL;
	}
	/* Non-blocking slot take so temperature telemetry never stalls APFS I/O. */
	s = hc_take(false);
	if (s == NULL) {
		return EAGAIN;
	}

	bzero(&c, sizeof(c));
	c.upiu[0] = UPIU_QUERY_REQUEST;
	c.upiu[3] = (uint8_t)s->number;
	c.upiu[5] = UPIU_QUERY_FUNC_STD_RD;
	c.upiu[12] = UPIU_QUERY_OP_READ_ATTR;
	c.upiu[13] = UFS_ATTR_IDN_CASE_ROUGH_TEMP;
	c.upiu[14] = 0u;
	c.upiu[15] = 0u;
	c.dw0 = UTRD_CT_UFS | UTRD_DD_NONE | UTRD_INT;

	e = hc_place(s, &c, 0);
	if (e == 0) {
		e = hc_ring(s);
	}
	if (e == 0) {
		e = hc_wait_slot_done(s, "QUERY READ ATTR");
	}
	if (e == 0) {
		uint32_t ocs = s->utrd[2] & 0xffu;
		r = (volatile const uint8_t *)s->ucd + UCD_RESPONSE;
		if (ocs != OCS_SUCCESS || (r[0] & 0x3fu) != UPIU_QUERY_RESPONSE ||
		    r[3] != s->number || r[6] != 0) {
			e = EIO;
		} else {
			*raw_out = ((uint32_t)r[20] << 24) | ((uint32_t)r[21] << 16) |
			    ((uint32_t)r[22] << 8) | (uint32_t)r[23];
		}
	}
	if (e != ETIMEDOUT) {
		lck_mtx_lock(&hc_lock);
		hc_give(s);
		lck_mtx_unlock(&hc_lock);
	}
	return e;
}

int
ufshc_read_case_temp(int32_t *deci_c_out, uint64_t *captured_at_out,
    uint32_t *raw_out, uint32_t *flags_out)
{
	if (!hc_usable || !hc_in || hc_dead || hc_closed) {
		return ENXIO;
	}
	lck_mtx_lock(&ufs_temp_lock);
	if (ufs_temp_have && hc_us_since(ufs_temp_at) < UFS_TEMP_CACHE_US) {
		if (deci_c_out != NULL) *deci_c_out = ufs_temp_deci_c;
		if (captured_at_out != NULL) *captured_at_out = ufs_temp_at;
		if (raw_out != NULL) *raw_out = ufs_temp_raw;
		if (flags_out != NULL) *flags_out = UFSHC_TEMP_FLAG_VALID | UFSHC_TEMP_FLAG_CACHED;
		lck_mtx_unlock(&ufs_temp_lock);
		return 0;
	}
	if (ufs_temp_unsup_at != 0ULL && hc_us_since(ufs_temp_unsup_at) < UFS_TEMP_UNSUP_US) {
		if (raw_out != NULL) *raw_out = 0u;
		if (flags_out != NULL) *flags_out = 0u;
		lck_mtx_unlock(&ufs_temp_lock);
		return ENODATA;
	}
	/* Never wake UFS out of Hibern8 / screen-off rest just to poll temperature. */
	if (annibale_panel_is_off() || os_atomic_load(&ufs_gated, acquire)) {
		if (ufs_temp_have && hc_us_since(ufs_temp_at) < UFS_TEMP_STALE_US) {
			if (deci_c_out != NULL) *deci_c_out = ufs_temp_deci_c;
			if (captured_at_out != NULL) *captured_at_out = ufs_temp_at;
			if (raw_out != NULL) *raw_out = ufs_temp_raw;
			if (flags_out != NULL) *flags_out = UFSHC_TEMP_FLAG_VALID | UFSHC_TEMP_FLAG_CACHED;
			lck_mtx_unlock(&ufs_temp_lock);
			return 0;
		}
		lck_mtx_unlock(&ufs_temp_lock);
		return EAGAIN;
	}
	lck_mtx_unlock(&ufs_temp_lock);

	uint32_t raw = 0u;
	int e = ufshc_query_read_attr_temp(&raw);
	if (e != 0) {
		return e;
	}
	int32_t deci_c = 0;
	int dec_err = ufshc_decode_case_temp(raw, &deci_c);
	uint64_t now = mach_absolute_time();

	lck_mtx_lock(&ufs_temp_lock);
	if (dec_err == 0) {
		ufs_temp_have = true;
		ufs_temp_deci_c = deci_c;
		ufs_temp_raw = raw;
		ufs_temp_at = now;
		ufs_temp_unsup_at = 0ULL;
		if (deci_c_out != NULL) *deci_c_out = deci_c;
		if (captured_at_out != NULL) *captured_at_out = now;
		if (raw_out != NULL) *raw_out = raw;
		if (flags_out != NULL) *flags_out = UFSHC_TEMP_FLAG_VALID;
	} else if (dec_err == ENODATA) {
		ufs_temp_unsup_at = now;
		if (raw_out != NULL) *raw_out = 0u;
		if (flags_out != NULL) *flags_out = 0u;
	} else {
		if (raw_out != NULL) *raw_out = raw;
		if (flags_out != NULL) *flags_out = 0u;
	}
	lck_mtx_unlock(&ufs_temp_lock);
	return dec_err;
}

static int
ufs_temp_sysctl(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2,
    struct sysctl_req *req)
{
	int32_t deci_c = 0;
	uint64_t at = 0;
	uint32_t raw = 0, flags = 0;
	int err = ufshc_read_case_temp(&deci_c, &at, &raw, &flags);
	char buf[96];
	int len = snprintf(buf, sizeof(buf), "valid=%u deci_c=%d raw=%#x flags=%#x err=%d",
	    (err == 0 && (flags & UFSHC_TEMP_FLAG_VALID) != 0u) ? 1u : 0u,
	    deci_c, raw, flags, err);
	return SYSCTL_OUT(req, buf, (size_t)len + 1u);
}

SYSCTL_PROC(_kern_annibale, OID_AUTO, ufs_temp, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, ufs_temp_sysctl, "A", "Read-only UFS bCaseRoughTemp (0x18) storage temperature");

#endif /* _ANNIBALE_UFSHC_RPMB_INC_ */
