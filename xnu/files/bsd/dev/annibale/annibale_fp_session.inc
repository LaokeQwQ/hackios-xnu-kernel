/*
 * annibale_fp_session.inc - QFS4008 / fingerpr_ann TA framework bring-up
 * (rails, optional fpapp chip-id probe, open_framework_ver + PANEL_ID="P11",
 * TEAV AOI query, BGE calibration, KeyMaster shared key, SFS storage path,
 * and enrollee sync). Included by annibale_fp.c.
 */

static int
fp_ensure_session_ready(struct annibale_fp_probe_res *probe_out)
{
	int err = annibale_qtee_vfs_load_apfs();
	if (err == 0) {
		err = fp_ids_load_once();
	}
	if (err != 0) {
		return err;
	}
	err = fp_hw_power_on();
	if (err != 0) {
		return err;
	}

	if (probe_out != NULL) {
		/* Run fpapp cmd=4 (fp_read_chip_id_qcom) first when explicitly probing hardware. */
		if (fp_fw_opened) {
			fp_session_power_off();
			err = fp_hw_power_on();
			if (err != 0) {
				return err;
			}
		}
		struct annibale_qtee_compat_app fpapp = {};
		if (annibale_qtee_compat_open_split_fw("fpapp", "fpapp", &fpapp) == 0) {
			uint8_t freq[64] = { 0 }, frsp[64] = { 0 };
			fp_put_le64(freq + 8u, 4ULL); /* cmd 4 = fp_read_chip_id_qcom */
			fp_put_le32(freq + 16u, sizeof(freq));
			if (annibale_qtee_compat_send(&fpapp, freq, sizeof(freq), frsp, sizeof(frsp)) == 0) {
				probe_out->fpapp_chip_id = fp_le64(frsp + 24u);
				probe_out->fpapp_ok = fp_le32(frsp + 32u);
				if (probe_out->fpapp_ok != 0 && probe_out->fpapp_chip_id != 0) {
					fp_chip_id = probe_out->fpapp_chip_id;
				}
			}
			annibale_qtee_compat_close(&fpapp);
		}
	}

	if (!fp_fw_opened) {
		if (fp_ta.obj == 0) {
			err = annibale_qtee_compat_open_split_fw("fingerpr_ann", "fingerpr_ann", &fp_ta);
			if (err != 0) {
				return err;
			}
		}

		/* 1. Staged open_framework_ver (cmd 379 v2) + PANEL_ID="P11" (cmd 303 v1). */
		uint8_t *oreq = kalloc_data(1036u, Z_WAITOK | Z_ZERO);
		uint8_t *orsp = kalloc_data(160u, Z_WAITOK | Z_ZERO);
		if (oreq == NULL || orsp == NULL) {
			if (oreq != NULL) kfree_data(oreq, 1036u);
			if (orsp != NULL) kfree_data(orsp, 160u);
			return ENOMEM;
		}
		int32_t open_st = -1;
		err = fp_open_framework_p11(&fp_ta, orsp, &open_st);
		fp_last_ta_status = open_st;
		if (probe_out != NULL) {
			probe_out->open_fw_status = open_st;
		}
		if (err != 0) {
			kfree_data(oreq, 1036u);
			kfree_data(orsp, 160u);
			fp_klog("open_framework failed (err=%d st=%d)\n", err, open_st);
			annibale_qtee_compat_close(&fp_ta);
			return err;
		}
		fp_fw_opened = true;

		/* Query TA's configured TEAV ultrasonic AOI box ("enabled,x0,y0,x1,y1"). */
		uint8_t *tcfg_req = oreq;
		uint8_t *tcfg_rsp = kalloc_data(264u, Z_WAITOK | Z_ZERO);
		if (tcfg_rsp != NULL) {
			bzero(tcfg_req, 264u);
			tcfg_req[4] = 1u;
			memcpy(tcfg_req + 5u, "TEAV", 5u);
			int32_t tc_st = -1;
			if (fp_ta_cmd(QFP_CMD_GET_CONFIG_VALUE_VER, tcfg_req, 264u, tcfg_rsp, 264u, &tc_st) == 0 &&
			    tc_st == 0) {
				tcfg_rsp[260] = '\0';
				(void)fp_parse_teav_aoi((const char *)(tcfg_rsp + 5u));
				fp_klog("TEAV=%s aoi=(%u,%u)-(%u,%u)\n",
				    (const char *)(tcfg_rsp + 5u), fp_aoi_x0, fp_aoi_y0, fp_aoi_x1, fp_aoi_y1);
			}
			kfree_data(tcfg_rsp, 264u);
		}

		/* 2. Load 20-basis-vector BGE matrices (auto-calibrate on bare glass if factory 13-vector bins unlinked). */
		int32_t bge_st = 0;
		bool had_bge_bins = annibale_qtee_vfs_has_bge_bins();
		fp_ensure_bge_ready(&fp_ta, &fp_fod_down, &bge_st);
		if (!had_bge_bins && annibale_qtee_vfs_has_bge_bins()) {
			(void)annibale_qtee_vfs_flush_apfs();
		}
		fp_log_ta_diag(&fp_ta, "init");
		if (probe_out != NULL) {
			probe_out->bge_status = bge_st;
		}

		/* 3. Negotiate HMAC + fetch encapsulated inter-TA key now that "fingerprint" is loaded. */
		int32_t hmac_st = 0, km_key_st = 0;
		err = fp_km_ensure_shared_key(&hmac_st, &km_key_st);
		if (err != 0) {
			kfree_data(oreq, 1036u);
			kfree_data(orsp, 160u);
			fp_session_power_off();
			return err;
		}

		/* 4. set_encapsulated_key_ver (cmd 342 v1: req=1036, rsp=12). */
		bzero(oreq, 1036u);
		bzero(orsp, 160u);
		fp_put_le32(oreq + 4, 1u);
		fp_put_le32(oreq + 8, fp_km_enc_key_len);
		memcpy(oreq + 12, fp_km_enc_key, fp_km_enc_key_len);
		int32_t ek_st = -1;
		err = fp_ta_cmd(QFP_CMD_SET_ENC_KEY_VER, oreq, 1036u, orsp, 12u, &ek_st);
		kfree_data(oreq, 1036u);
		kfree_data(orsp, 160u);
		if (probe_out != NULL) {
			probe_out->enc_key_status = ek_st;
		}
		if (err != 0 || ek_st != 0) {
			printf("annibale-fp: set_encapsulated_key_ver failed (err=%d st=%d)\n", err, ek_st);
			fp_session_power_off();
			return err != 0 ? err : EPROTO;
		}

		/* 5. set_active_storage_path_ver (cmd 340 v1: req=304, rsp=12). */
		uint8_t sreq[304] = { 0 }, srsp[12] = { 0 };
		int32_t sp_st = -1;
		fp_put_le32(sreq + 4, 1u);
		strlcpy((char *)(sreq + 8), FP_ENROLLEE_ID_STR, 37u);
		strlcpy((char *)(sreq + 45), FP_ACTIVE_STORAGE_PATH, 259u);
		err = fp_ta_cmd(QFP_CMD_SET_STORAGE_PATH_VER, sreq, sizeof(sreq), srsp, sizeof(srsp), &sp_st);
		if (probe_out != NULL) {
			probe_out->storage_status = sp_st;
		}
		if (err != 0 || !fp_ta_db_status_ok(sp_st)) {
			printf("annibale-fp: set_active_storage_path_ver failed (err=%d st=%d)\n", err, sp_st);
			fp_session_power_off();
			return err != 0 ? err : EPROTO;
		}

		/* 6. set_finger_detect_mode_ver (cmd 350 v1: mode=0 selects active display-on scan mode). */
		uint8_t fdreq[12] = { 0 }, fdrsp[12] = { 0 };
		fp_put_le32(fdreq + 4, 1u);
		(void)fp_ta_cmd(QFP_CMD_SET_FD_MODE_VER, fdreq, sizeof(fdreq), fdrsp, sizeof(fdrsp), NULL);
	} else if (!annibale_qtee_vfs_has_bge_bins() && os_atomic_load(&fp_fod_down, acquire) == 0) {
		fp_ensure_bge_ready(&fp_ta, &fp_fod_down, NULL);
	}

	uint32_t ta_cnt = 0;
	int32_t ret_st = 0;
	err = fp_verify_enrollee(&fp_ids, &ta_cnt, &ret_st);
	if (probe_out != NULL) {
		probe_out->retrieve_status = ret_st;
		probe_out->authenticator_id = fp_authenticator_id;
		probe_out->ta_finger_count = ta_cnt;
		probe_out->synced_identities = fp_ids.count;
	}
	if (err != 0) {
		fp_session_power_off();
	}
	return err;
}
