#!/usr/bin/env python3
"""Host verification suite (ASan+UBSan+TSan) for FairPlay pager, App Store parity,
Wave-66/69/73 CPU thermal/pacing, and Wave-59 timebase compat."""
from pathlib import Path
import os
import shlex
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
ANNIBALE = ROOT / "xnu/files/bsd/dev/annibale"
KERN = ROOT / "xnu/files/bsd/kern"

TEST_SRC = r'''
#include <assert.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "annibale_fairplay_core.h"
#include "kern_minimac_policy.h"
#include "annibale_cpufreq_w66.h"
#include "annibale_cpufreq_w73.h"
#include "annibale_timebase_compat.h"

static void
encrypt_cbc_ref(const uint8_t key[16], const uint8_t iv[16],
    const uint8_t *pt, uint8_t *ct, size_t len)
{
	uint8_t rk[176];
	uint8_t chain[16];
	hakios_fp_aes128_expand_key(key, rk);
	if (iv != NULL) {
		memcpy(chain, iv, 16);
	} else {
		memset(chain, 0, 16);
	}
	for (size_t off = 0; off < len; off += 16) {
		uint8_t blk[16];
		for (unsigned i = 0; i < 16; i++) {
			blk[i] = (uint8_t)(pt[off + i] ^ chain[i]);
		}
		hakios_fp_aes128_encrypt_block_rk(rk, blk, ct + off);
		memcpy(chain, ct + off, 16);
	}
}

struct mt_ctx {
	HakiosFpRegistry *reg;
	uint64_t handle;
	const uint8_t *ct;
	const uint8_t *pt;
	uint64_t page_off;
};

static void *
mt_decrypt_worker(void *arg)
{
	struct mt_ctx *c = (struct mt_ctx *)arg;
	uint8_t out[4096];
	for (int i = 0; i < 64; i++) {
		int rc = hakios_fp_pager_decrypt_handle(c->reg, c->handle, c->ct, out, c->page_off);
		assert(rc == 0);
		assert(memcmp(out, c->pt, sizeof(out)) == 0);
	}
	return NULL;
}

static void
test_fairplay_pager(void)
{
	/* FIPS-197 AES-128 NIST vector */
	static const uint8_t key[16] = {
		0x00,0x01,0x02,0x03,0x04,0x05,0x06,0x07,
		0x08,0x09,0x0a,0x0b,0x0c,0x0d,0x0e,0x0f
	};
	static const uint8_t pt[16] = {
		0x00,0x11,0x22,0x33,0x44,0x55,0x66,0x77,
		0x88,0x99,0xaa,0xbb,0xcc,0xdd,0xee,0xff
	};
	static const uint8_t exp_ct[16] = {
		0x69,0xc4,0xe0,0xd8,0x6a,0x7b,0x04,0x30,
		0xd8,0xcd,0xb7,0x80,0x70,0xb4,0xc5,0x5a
	};
	uint8_t ct[16];
	assert(hakios_fp_aes128_ecb_encrypt(key, pt, ct) == HAKIOS_FP_OK);
	assert(memcmp(ct, exp_ct, 16) == 0);

	/* Registry register -> idempotent re-register -> 4 KB in-place & MT decrypt -> unregister */
	HakiosFpRegistry reg;
	assert(hakios_fp_registry_init(&reg, NULL, NULL) == HAKIOS_FP_OK);

	uint8_t work16[16] = { 0x10,0x21,0x32,0x43,0x54,0x65,0x76,0x87,
	                       0x98,0xa9,0xba,0xcb,0xdc,0xed,0xfe,0x0f };
	HakiosFpPageRecord recs[2];
	for (unsigned i = 0; i < 16; i++) {
		recs[0].wrapped16[i] = (uint8_t)(0x33u + i);
		recs[0].page_iv[i]   = (uint8_t)(0x80u + i);
		recs[1].wrapped16[i] = (uint8_t)(0x55u + i);
		recs[1].page_iv[i]   = (uint8_t)(0xa0u + i);
	}

	uint8_t page0_pt[4096], page0_ct[4096], page0_out[4096];
	for (size_t i = 0; i < sizeof(page0_pt); i++) {
		page0_pt[i] = (uint8_t)((i * 37u + 11u) & 0xffu);
	}
	uint8_t p0_key[16];
	uint64_t p0_off = 0x4000ULL;
	assert(hakios_fp_derive_page_key(recs[0].wrapped16, p0_off, work16, p0_key) == HAKIOS_FP_OK);
	encrypt_cbc_ref(p0_key, recs[0].page_iv, page0_pt, page0_ct, sizeof(page0_pt));

	struct hakios_fp_reg_req req;
	memset(&req, 0, sizeof(req));
	req.magic = HAKIOS_FP_ABI_MAGIC;
	req.version = HAKIOS_FP_ABI_VERSION;
	req.dev = 7u;
	req.ino = 123456ULL;
	req.file_size = 0x10000ULL;
	req.slice_offset = 0ULL;
	req.cpu_type = HAKIOS_FP_CPU_TYPE_ARM64;
	req.cpu_subtype = 0u;
	req.cryptoff = 0x4000u;
	req.cryptsize = 0x2000u;
	req.page_count = 2u;
	memcpy(req.work16, work16, 16);
	req.records_user_addr = (uint64_t)(uintptr_t)recs;
	req.records_bytes = sizeof(recs);

	uint64_t h1 = 0, h2 = 0;
	assert(hakios_fp_registry_register_req(&reg, &req, recs, &h1) == HAKIOS_FP_OK && h1 != 0);
	/* Idempotent re-register keeps identical handle */
	assert(hakios_fp_registry_register_req(&reg, &req, recs, &h2) == HAKIOS_FP_OK && h2 == h1);

	/* Unencrypted header page at 0x0 passes through untouched */
	assert(hakios_fp_pager_decrypt_handle(&reg, h1, page0_pt, page0_out, 0ULL) == 0);
	assert(memcmp(page0_out, page0_pt, sizeof(page0_pt)) == 0);

	/* In-place encrypted page decrypt */
	memcpy(page0_out, page0_ct, sizeof(page0_ct));
	assert(hakios_fp_pager_decrypt_handle(&reg, h1, page0_out, page0_out, p0_off) == 0);
	assert(memcmp(page0_out, page0_pt, sizeof(page0_pt)) == 0);

	/* 4-thread concurrent decrypt under TSan */
	pthread_t th[4];
	struct mt_ctx ctx = { &reg, h1, page0_ct, page0_pt, p0_off };
	for (int i = 0; i < 4; i++) {
		assert(pthread_create(&th[i], NULL, mt_decrypt_worker, &ctx) == 0);
	}
	for (int i = 0; i < 4; i++) {
		assert(pthread_join(th[i], NULL) == 0);
	}

	/* Stale handle after unregister fails closed */
	struct hakios_fp_unreg_req ureq = {
		.magic = HAKIOS_FP_ABI_MAGIC,
		.version = HAKIOS_FP_ABI_VERSION,
		.dev = 7u,
		.cpu_type = 0u,
		.ino = 123456ULL,
	};
	uint32_t removed = 0;
	assert(hakios_fp_registry_unregister_req(&reg, &ureq, &removed) == HAKIOS_FP_OK && removed == 1u);
	assert(hakios_fp_pager_decrypt_handle(&reg, h1, page0_ct, page0_out, p0_off) == HAKIOS_FP_ERR_STALE);

	hakios_fp_registry_destroy(&reg);
}

static void
test_minimac_appstore_parity(void)
{
	struct RwMiniSandboxState st;
	rw_msbx_state_init(&st);

	/* TrollStore with platform-application entitlement keeps PLATFORM_BINARY */
	assert(rw_msbx_should_grant_platform_binary(&st, RW_MSBX_CS_ADHOC,
	    "/private/var/containers/Bundle/Application/UUID/TrollStore.app/TrollStore", true, 1u));
	/* Normal App Store app loses PLATFORM_BINARY and gets APP_STORE category */
	assert(!rw_msbx_should_grant_platform_binary(&st, RW_MSBX_CS_ADHOC,
	    "/private/var/containers/Bundle/Application/UUID/WeChat.app/WeChat", false, 1u));
	assert(rw_msbx_choose_validation_category(&st, false,
	    "/private/var/containers/Bundle/Application/UUID/WeChat.app/WeChat") == RW_MSBX_VALCAT_APP_STORE);

	/* TeamID extraction fallback */
	char tid[64];
	assert(rw_msbx_extract_teamid_from_entitlements(&st, "88L2Q4487U", NULL, tid, sizeof(tid)));
	assert(strcmp(tid, "88L2Q4487U") == 0);
	assert(rw_msbx_extract_teamid_from_entitlements(&st, NULL, "532LCLCWL8.com.tencent.xin", tid, sizeof(tid)));
	assert(strcmp(tid, "532LCLCWL8") == 0);

	/* App Store JB path hiding vs runtime library preservation */
	assert(rw_msbx_should_hide_jb_path(&st, RW_MSBX_VALCAT_APP_STORE, "/var/jb", 1u));
	assert(rw_msbx_should_hide_jb_path(&st, RW_MSBX_VALCAT_APP_STORE, "/annibale/bin/foo", 1u));
	assert(!rw_msbx_should_hide_jb_path(&st, RW_MSBX_VALCAT_APP_STORE, "/annibale/lib/libannibalemetal.dylib", 1u));
	assert(!rw_msbx_should_hide_jb_path(&st, RW_MSBX_VALCAT_PLATFORM, "/var/jb", 1u));
	assert(rw_msbx_should_hide_mount(&st, RW_MSBX_VALCAT_APP_STORE, "/annibale", "/dev/disk", "bindfs", 1u));
	assert(!rw_msbx_should_hide_mount(&st, RW_MSBX_VALCAT_APP_STORE, "/private/var", "/dev/disk1s2", "apfs", 1u));

	/* AMFI policy & loopback JB probe port & IOKit prop hiding */
	assert(rw_msbx_amfi_dyld_policy_flags(&st, RW_MSBX_VALCAT_APP_STORE, 1u) == 0x001ULL);
	assert(rw_msbx_amfi_bootarg_state(&st, RW_MSBX_VALCAT_APP_STORE, 1u) == 0ULL);
	assert(rw_msbx_amfi_dyld_policy_flags(&st, RW_MSBX_VALCAT_PLATFORM, 1u) == 0x1ffULL);
	assert(rw_msbx_should_deny_app_connect(&st, RW_MSBX_VALCAT_APP_STORE, RW_MSBX_AF_INET, 22u, 0x7f000001u, NULL, 1u));
	assert(!rw_msbx_should_deny_app_connect(&st, RW_MSBX_VALCAT_APP_STORE, RW_MSBX_AF_INET, 443u, 0x7f000001u, NULL, 1u));
	assert(rw_msbx_should_deny_iokit_prop(&st, RW_MSBX_VALCAT_APP_STORE, "debug-enabled", 1u));
	assert(!rw_msbx_should_deny_iokit_prop(&st, RW_MSBX_VALCAT_APP_STORE, "IOPlatformUUID", 1u));
}

static void
test_w66_w73_and_timebase(void)
{
	/* Wave-66 smooth 6-tier thermal + slew glider */
	struct ann_therm_smooth_state_w66 st;
	memset(&st, 0, sizeof(st));
	/* 2-sample confirm prevents single-tick spike */
	assert(ann_batt_therm_tier_w66(&st, true, 1, 415, 120u, 0u) == 0u);
	assert(ann_batt_therm_tier_w66(&st, true, 1, 415, 120u, 0u) == 2u);
	/* Emergency T6 commits immediately */
	assert(ann_batt_therm_tier_w66(&st, true, 1, 456, 120u, 2u) == 6u);
	/* Slew glider steps +/-1 OPP per call, emergency jumps immediately */
	uint32_t slew = 0u;
	bool stepped = false;
	assert(ann_therm_cap_slew_w66(&slew, true, 8u, false, 0u, 15u, &stepped) == 14u && stepped);
	assert(ann_therm_cap_slew_w66(&slew, true, 8u, false, 0u, 15u, &stepped) == 13u && stepped);
	assert(ann_therm_cap_slew_w66(&slew, true, 0u, true, 0u, 15u, &stepped) == 0u && !stepped);

	/* Wave-69 BG Prime isolation */
	assert(ann_w69_should_isolate_bg_from_prime(20, true, false, false));
	assert(!ann_w69_should_isolate_bg_from_prime(20, true, false, true)); /* UT 11..20 allowed during active burst */
	assert(ann_w69_should_isolate_bg_from_prime(4, true, false, true));   /* BG=4 always isolated */

	/* Wave-73 game pacing + DDR release */
	struct ann_game_pace_state_w73 gp;
	memset(&gp, 0, sizeof(gp));
	bool rel = false;
	uint32_t cap = ann_game_pace_update_w73(&gp, true, false, false, 200000ULL, 12ULL, 40000ULL,
	    500u, 520u, 3u, 14u, &rel);
	assert(cap == 10u && gp.fps_band == 60u && !rel);
	assert(ann_game_pace_fast_release_w73(&gp, false, 900u, 500u));
	assert(gp.cap_idx == 0u);

	/* Wave-59 timebase compat: rewrite only unscaled 19.2 MHz (625/12 -> 52/1); never corrupt 24 MHz (125/3) */
	uint32_t num = 625u, den = 12u;
	assert(annibale_tb_apply_pure(&num, &den, "LegacyGame", "WeChat, LegacyGame", 1u));
	assert(num == 52u && den == 1u);
	num = 125u; den = 3u;
	assert(!annibale_tb_apply_pure(&num, &den, "LegacyGame", "WeChat, LegacyGame", 1u));
	assert(num == 125u && den == 3u);
	num = 625u; den = 12u;
	assert(!annibale_tb_apply_pure(&num, &den, "SpringBoard", "WeChat, LegacyGame", 1u));
	assert(num == 625u && den == 12u);
}

int
main(void)
{
	test_fairplay_pager();
	test_minimac_appstore_parity();
	test_w66_w73_and_timebase();
	puts("hakios parity core: ok");
	return 0;
}
'''

with tempfile.TemporaryDirectory() as tmp:
    c = Path(tmp) / "t.c"
    exe = Path(tmp) / ("t.exe" if os.name == "nt" else "t")
    c.write_text(TEST_SRC)
    cc = shlex.split(os.environ.get("CC", "gcc" if os.name == "nt" else "cc"))
    san = [] if os.name == "nt" else shlex.split(os.environ.get("SAN_FLAGS", "-fsanitize=address,undefined -fno-sanitize-recover=all"))
    subprocess.run([
        *cc, "-std=gnu11", "-O2", "-g", "-Wall", "-Wextra", "-Werror",
        "-pthread", *san,
        "-I", str(ANNIBALE), "-I", str(KERN),
        "-o", str(exe), str(c),
    ], check=True)
    subprocess.run([str(exe)], check=True)
