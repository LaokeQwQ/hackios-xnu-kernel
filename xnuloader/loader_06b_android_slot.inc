/*
 * The next boot goes to Android: its GPT slot and the UFS Boot LUN. Included by
 * loader_06_usb_entry.inc at the place this code had there (line limit, AGENTS.md 2).
 * Qualcomm UFSDxe exposes the Boot LUN independently of the GPT slot metadata.
 */
typedef struct qcom_ufs_boot_lun {
	uint64_t revision;
	void *get_device_info;
	efi_status (EFIAPI *get)(struct qcom_ufs_boot_lun *, uint32_t *lun);
	efi_status (EFIAPI *set)(struct qcom_ufs_boot_lun *, uint32_t lun);
} qcom_ufs_boot_lun;

static const char *
slot_set_active_other(void)
{
	/* NULL tells both callers to reset. Unknown K90 images must remain in
	 * diagnostics, not report a successful hand-off back to this loader. */
	if (PLAT == &platform_annibale && !((loader_slot == 'a' && android_slot == 'b') ||
	    (loader_slot == 'b' && android_slot == 'a'))) return "Android slot pair unknown";
	if (!android_slot) return NULL;
	if (PLAT != &platform_annibale)
		return slot_apply_active(android_slot) ? NULL : "Android slot GPT update failed";

	static const efi_guid guid = { 0x85c1f7d2, 0xbce6, 0x4f31,
		{ 0x8f, 0x4d, 0xd3, 0x7e, 0x03, 0xd0, 0x5e, 0xaa } };
	qcom_ufs_boot_lun *ufs = NULL;
	if (EFI_ERROR(BS->locate_protocol(&guid, NULL, (void **)&ufs)) ||
	    !ufs || ufs->revision <= 0x10002 || !ufs->get || !ufs->set)
		return "UFS Boot LUN protocol unavailable";

	uint32_t lun = 0;
	uint32_t target = android_slot == 'a' ? 1 : 2;
	if (EFI_ERROR(ufs->get(ufs, &lun))) return "UFS Boot LUN read failed";
	if (!slot_apply_active(android_slot)) return "Android slot GPT update failed";
	/* Check actual media, not just the in-memory copy of the proposed GPT. */
	slot_snapshot_start();
	if (!slot_snapshot.valid || slot_active_from_attrs(slot_snapshot.attr[0], slot_snapshot.attr[1]) != android_slot) {
		slot_snapshot.valid = 0;
		return "Android slot GPT readback failed";
	}
	if (lun != target) {
		if (EFI_ERROR(ufs->set(ufs, target))) {
			slot_snapshot.valid = 0;
			return "UFS Boot LUN update failed";
		}
		lun = 0;
		if (EFI_ERROR(ufs->get(ufs, &lun)) || lun != target) {
			slot_snapshot.valid = 0;
			return "UFS Boot LUN verification failed";
		}
	}
	print("slot: Android Boot LUN %d verified\n", (uint64_t)lun);
	return NULL;
}
