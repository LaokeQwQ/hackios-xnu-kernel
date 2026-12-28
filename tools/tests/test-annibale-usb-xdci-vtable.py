#!/usr/bin/env python3
"""Host ASan+UBSan and real 23G90 280-slot vtable tests for AnnibaleUsbXdciVtable.h."""
import json
from pathlib import Path
import struct
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
HDR_DIR = ROOT / "xnu/files/iokit/Kernel"
BIND_PATH = ROOT / "tools/usb-bind-23G90.json"
KC_MACHO = ROOT / "out/ipsw/v57/26/kernelcache.release.v57.macho"


def load_280_slots():
    """Extract the real 280 AppleUSBXDCI slots from local 23G90 KC when present, else synthesize."""
    pure_va = 0xfffffe000aeede48
    if KC_MACHO.is_file() and BIND_PATH.is_file():
        bind = json.loads(BIND_PATH.read_text())
        data = KC_MACHO.read_bytes()
        xdci_vt_va = int(bind["abi"]["xdci_vtable_va"], 16)
        kc_base = 0xfffffe0007004000
        ncmds = struct.unpack_from("<I", data, 16)[0]
        off = 32
        segs = []
        for _ in range(ncmds):
            cmd, cmdsize = struct.unpack_from("<II", data, off)
            if cmd == 0x19:
                vmaddr, vmsize, fileoff, filesize = struct.unpack_from("<QQQQ", data, off + 24)
                segs.append((vmaddr, fileoff, filesize))
            off += cmdsize
        vt_off = None
        for vma, fo, fs in segs:
            if vma <= xdci_vt_va < vma + fs:
                vt_off = fo + (xdci_vt_va - vma)
                break
        assert vt_off is not None
        slots = []
        for i in range(280):
            raw = struct.unpack_from("<Q", data, vt_off + i * 8)[0]
            slots.append(kc_base + (raw & 0x3fffffff))
        return True, pure_va, slots

    pure_set = {179, 267, 268, 269, 270, 277, 278}
    tbase = 0xfffffe000a10ced0
    slots = [pure_va if i in pure_set else (tbase + i * 0x10) for i in range(280)]
    slots[0] = tbase + 0x1e32c
    slots[14] = tbase + 0x404c
    slots[86] = tbase + 0x32f4
    slots[87] = tbase + 0x3f34
    slots[275] = tbase + 0x1055c
    return False, pure_va, slots


TEST_TEMPLATE = r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "AnnibaleUsbXdciVtable.h"

#define CHECK(expr) do { \
	if (!(expr)) { \
		fprintf(stderr, "FAIL %s:%d: %s\n", __func__, __LINE__, #expr); \
		return 1; \
	} \
} while (0)

static const uintptr_t k_pure_va = __PURE_VA__ULL;
static uintptr_t k_src_slots[ANNIBALE_XDCI_VTABLE_SLOTS] = {
__SLOTS_INIT__
};

static struct annibale_xdci_overrides make_overrides(void)
{
	struct annibale_xdci_overrides ov;
	ov.dtor_d1 = 0x100100U;
	ov.dtor_d0 = 0x100104U;
	ov.get_meta_class = 0x100108U;
	ov.free_fn = 0x10010cU;
	ov.start_fn = 0x100110U;
	ov.stop_fn = 0x100114U;
	ov.connected_with_accessory_cable = 0x100118U;
	ov.default_power_state = 0x10011cU;
	ov.connected_to_usb_host = 0x100120U;
	ov.power_on = 0x100124U;
	ov.power_off = 0x100128U;
	ov.init_platform_settings = 0x10012cU;
	ov.controller_reset = 0x100130U;
	ov.get_periodic_bw_usage = 0x100134U;
	ov.update_system_pm = 0x100138U;
	return ov;
}

int main(void)
{
	/* Simulate __DATA_CONST,__usb_const with 0x6f0 prefix + 280 slots */
	uint8_t fake_const[0x6f0 + ANNIBALE_XDCI_VTABLE_SLOTS * sizeof(uintptr_t) + 64];
	memset(fake_const, 0, sizeof(fake_const));
	memcpy(fake_const + 0x6f0, k_src_slots, sizeof(k_src_slots));

	uintptr_t dst_vt[ANNIBALE_XDCI_VTABLE_TOTAL_WORDS];
	struct annibale_xdci_parent_slots parents;
	struct annibale_xdci_overrides ov = make_overrides();
	const uint32_t const_used = 0x6f0U + ANNIBALE_XDCI_VTABLE_SLOTS * (uint32_t)sizeof(uintptr_t);

	/* Happy path against real 23G90 280-slot vtable */
	CHECK(annibale_xdci_build_vtable((uintptr_t)fake_const, const_used, 0x6f0U,
	    k_pure_va, &ov, dst_vt, &parents) == XDCI_VT_OK);
	CHECK(dst_vt[0] == 0U && dst_vt[1] == 0U);
	CHECK(parents.free_fn == k_src_slots[14]);
	CHECK(parents.start_fn == k_src_slots[86]);
	CHECK(parents.stop_fn == k_src_slots[87]);
	CHECK(parents.default_power_state == k_src_slots[227]);
	CHECK(parents.controller_reset == k_src_slots[275]);
	CHECK(parents.periodic_traffic_active == k_src_slots[276]);

	/* Verify all 7 pure virtuals replaced, all 265 untouched slots preserved verbatim */
	uintptr_t *slots = &dst_vt[2];
	CHECK(slots[0] == ov.dtor_d1 && slots[1] == ov.dtor_d0 && slots[7] == ov.get_meta_class);
	CHECK(slots[14] == ov.free_fn && slots[86] == ov.start_fn && slots[87] == ov.stop_fn);
	CHECK(slots[179] == ov.connected_with_accessory_cable);
	CHECK(slots[227] == ov.default_power_state);
	CHECK(slots[267] == ov.connected_to_usb_host && slots[268] == ov.power_on);
	CHECK(slots[269] == ov.power_off && slots[270] == ov.init_platform_settings);
	CHECK(slots[275] == ov.controller_reset && slots[276] == k_src_slots[276]);
	CHECK(slots[277] == ov.get_periodic_bw_usage && slots[278] == ov.update_system_pm);
	for (uint32_t s = 0; s < ANNIBALE_XDCI_VTABLE_SLOTS; s++) {
		CHECK(slots[s] != 0U && slots[s] != k_pure_va);
		if (s != 0 && s != 1 && s != 7 && s != 14 && s != 86 && s != 87 &&
		    s != 179 && s != 227 && s != 267 && s != 268 && s != 269 &&
		    s != 270 && s != 275 && s != 277 && s != 278) {
			CHECK(slots[s] == k_src_slots[s]);
		}
	}

	/* Negative 1: out-of-range const_used */
	CHECK(annibale_xdci_build_vtable((uintptr_t)fake_const, const_used - 8U, 0x6f0U,
	    k_pure_va, &ov, dst_vt, &parents) == XDCI_VT_ERR_OUT_OF_RANGE);

	/* Negative 2: unaligned offset */
	CHECK(annibale_xdci_build_vtable((uintptr_t)fake_const, const_used, 0x6f4U,
	    k_pure_va, &ov, dst_vt, &parents) == XDCI_VT_ERR_BAD_ALIGN);

	/* Negative 3: missing override or override == pure_virtual_fn */
	struct annibale_xdci_overrides bad_ov = ov;
	bad_ov.power_on = 0U;
	CHECK(annibale_xdci_build_vtable((uintptr_t)fake_const, const_used, 0x6f0U,
	    k_pure_va, &bad_ov, dst_vt, &parents) == XDCI_VT_ERR_MISSING_OVERRIDE);
	bad_ov.power_on = k_pure_va;
	CHECK(annibale_xdci_build_vtable((uintptr_t)fake_const, const_used, 0x6f0U,
	    k_pure_va, &bad_ov, dst_vt, &parents) == XDCI_VT_ERR_MISSING_OVERRIDE);

	/* Negative 4: source pure slot corrupted (not pure_virtual_fn) */
	uintptr_t saved = k_src_slots[268];
	uintptr_t fake_non_pure = 0xfffffe000a111111ULL;
	memcpy(fake_const + 0x6f0 + 268 * sizeof(uintptr_t), &fake_non_pure, sizeof(uintptr_t));
	CHECK(annibale_xdci_build_vtable((uintptr_t)fake_const, const_used, 0x6f0U,
	    k_pure_va, &ov, dst_vt, &parents) == XDCI_VT_ERR_PURE_MISMATCH);
	memcpy(fake_const + 0x6f0 + 268 * sizeof(uintptr_t), &saved, sizeof(uintptr_t));

	/* Negative 5: unexpected extra pure slot at slot 200 */
	saved = k_src_slots[200];
	memcpy(fake_const + 0x6f0 + 200 * sizeof(uintptr_t), &k_pure_va, sizeof(uintptr_t));
	CHECK(annibale_xdci_build_vtable((uintptr_t)fake_const, const_used, 0x6f0U,
	    k_pure_va, &ov, dst_vt, &parents) == XDCI_VT_ERR_UNEXPECTED_PURE);
	memcpy(fake_const + 0x6f0 + 200 * sizeof(uintptr_t), &saved, sizeof(uintptr_t));

	/* Negative 6: NULL source slot */
	uintptr_t zero = 0U;
	memcpy(fake_const + 0x6f0 + 42 * sizeof(uintptr_t), &zero, sizeof(uintptr_t));
	CHECK(annibale_xdci_build_vtable((uintptr_t)fake_const, const_used, 0x6f0U,
	    k_pure_va, &ov, dst_vt, &parents) == XDCI_VT_ERR_NULL_SLOT);

	/* Object field accessors match exact 23G90 offsets (+0x430/+0x438/+0x574/+0x2610/+0x2638) */
	uint8_t fake_obj[ANNIBALE_XDCI_INSTANCE_SIZE + 64];
	memset(fake_obj, 0, sizeof(fake_obj));
	uint32_t dummy_map = 0x55U;
	annibale_xdci_store_reg_map(fake_obj, &dummy_map, 0xfffffff012340000ULL);
	uintptr_t rd_map = 0U, rd_va = 0U;
	memcpy(&rd_map, fake_obj + 0x430, sizeof(rd_map));
	memcpy(&rd_va, fake_obj + 0x438, sizeof(rd_va));
	CHECK(rd_map == (uintptr_t)&dummy_map && rd_va == 0xfffffff012340000ULL);

	annibale_xdci_store_params(fake_obj, 1U, 13U, 15U, 4U);
	uint32_t rd_p[4];
	memcpy(rd_p, fake_obj + 0x2610, sizeof(rd_p));
	CHECK(rd_p[0] == 1U && rd_p[1] == 13U && rd_p[2] == 15U && rd_p[3] == 4U);

	uint32_t pcnt = 3U;
	memcpy(fake_obj + 0x574, &pcnt, sizeof(pcnt));
	CHECK(annibale_xdci_load_periodic_cnt(fake_obj) == 3U);
	CHECK(annibale_xdci_platform_tail(fake_obj) == (void *)(fake_obj + 0x2638));

	/* 4-way cross-verified C2/D2 resolution against 23G90 XDCI __TEXT_EXEC offsets. */
	uintptr_t c2 = 0U, d2 = 0U;
	uintptr_t text_base = k_src_slots[0] - (uintptr_t)ANNIBALE_XDCI_D1_TEXT_OFF;
	CHECK(annibale_xdci_resolve_c2_d2((uintptr_t)k_src_slots, (uint32_t)sizeof(k_src_slots),
	    0U, text_base, 0x20000U, &c2, &d2) == XDCI_VT_OK);
	CHECK(c2 == text_base + (uintptr_t)ANNIBALE_XDCI_C2_TEXT_OFF);
	CHECK(d2 == text_base + (uintptr_t)ANNIBALE_XDCI_D2_TEXT_OFF);

	/* Negative mutations: shifted slot 14/86/87/275 or text range too small must fail. */
	uint32_t bad_slots[4] = { 14U, 86U, 87U, ANNIBALE_XDCI_SLOT_CTRL_RESET };
	for (size_t i = 0; i < 4U; i++) {
		uintptr_t mut[ANNIBALE_XDCI_VTABLE_SLOTS];
		memcpy(mut, k_src_slots, sizeof(mut));
		mut[bad_slots[i]] += 4U;
		CHECK(annibale_xdci_resolve_c2_d2((uintptr_t)mut, (uint32_t)sizeof(mut),
		    0U, text_base, 0x20000U, &c2, &d2) == XDCI_VT_ERR_TEXT_MISMATCH);
	}
	CHECK(annibale_xdci_resolve_c2_d2((uintptr_t)k_src_slots, (uint32_t)sizeof(k_src_slots),
	    0U, text_base, 0x2800U, &c2, &d2) == XDCI_VT_ERR_OUT_OF_RANGE);

	printf("test-annibale-usb-xdci-vtable: all checks passed (real_23G90_kc=%d)\n", __REAL_KC__);
	return 0;
}
"""


def main():
    real_kc, pure_va, slots = load_280_slots()
    slots_str = ",\n".join(f"\t0x{v:016x}ULL" for v in slots)
    src = (
        TEST_TEMPLATE
        .replace("__PURE_VA__", f"0x{pure_va:016x}")
        .replace("__SLOTS_INIT__", slots_str)
        .replace("__REAL_KC__", "1" if real_kc else "0")
    )
    with tempfile.TemporaryDirectory(prefix="annibale-xdci-vt-") as td:
        c_file = Path(td) / "test.c"
        cpp_file = Path(td) / "test.cpp"
        bin_c = Path(td) / "test_c"
        bin_cpp = Path(td) / "test_cpp"
        c_file.write_text(src)
        cpp_file.write_text(src)

        subprocess.run([
            "cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wshadow",
            "-fsanitize=address,undefined", "-I", str(HDR_DIR), str(c_file), "-o", str(bin_c),
        ], check=True)
        subprocess.run([
            "c++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-Wshadow",
            "-fsanitize=address,undefined", "-I", str(HDR_DIR), str(cpp_file), "-o", str(bin_cpp),
        ], check=True)
        subprocess.run([str(bin_c)], check=True, timeout=10)
        subprocess.run([str(bin_cpp)], check=True, timeout=10)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
