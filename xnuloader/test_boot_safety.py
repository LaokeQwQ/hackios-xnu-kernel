#!/usr/bin/env python3
"""
Unit test suite for xnuloader boot safety, slot-agnostic switching, GPT CRC-32,
and standalone payload packaging.
"""

import os
import importlib.util
import struct
import subprocess
import tempfile
import unittest
import zlib
from pathlib import Path
from unittest.mock import patch

HERE = Path(__file__).resolve().parent


class TestBootSafetyGPT(unittest.TestCase):
    def test_gpt_crc32_math(self):
        """Verify UEFI GPT IEEE 802.3 CRC-32 calculation for header and partition array."""
        block_size = 4096
        num_parts = 128
        part_entry_size = 128
        part_array_size = num_parts * part_entry_size

        # Create mock partition array
        part_array = bytearray(part_array_size)
        for i in range(num_parts):
            # name offset = 56, utf-16le
            name = f"partition_{i}".encode("utf-16le")
            part_array[i * part_entry_size + 56 : i * part_entry_size + 56 + len(name)] = name

        # Compute partition array CRC-32
        part_crc = zlib.crc32(part_array) & 0xFFFFFFFF

        # Create primary GPT header (LBA 1, 4096-byte block)
        header = bytearray(block_size)
        struct.pack_into("<8s", header, 0, b"EFI PART")
        struct.pack_into("<I", header, 8, 0x00010000)   # Revision 1.0
        struct.pack_into("<I", header, 12, 92)          # HeaderSize 92
        struct.pack_into("<I", header, 16, 0)           # HeaderCRC32 initially 0
        struct.pack_into("<I", header, 20, 0)           # Reserved
        struct.pack_into("<Q", header, 24, 1)           # MyLBA = 1
        struct.pack_into("<Q", header, 32, 1000)        # AlternateLBA = 1000
        struct.pack_into("<Q", header, 40, 6)           # Four blocks of primary entries after LBA 1
        struct.pack_into("<Q", header, 48, 995)         # Four blocks of backup entries before LBA 1000
        # Disk GUID at offset 56 (16 bytes)
        struct.pack_into("<Q", header, 72, 2)           # PartitionEntryLBA = 2
        struct.pack_into("<I", header, 80, num_parts)   # NumberOfPartitionEntries
        struct.pack_into("<I", header, 84, part_entry_size) # SizeOfPartitionEntry
        struct.pack_into("<I", header, 88, part_crc)    # PartitionEntryArrayCRC32

        # Compute header CRC-32 over HeaderSize (92 bytes) with offset 16 zeroed
        head_crc = zlib.crc32(header[:92]) & 0xFFFFFFFF
        struct.pack_into("<I", header, 16, head_crc)

        # Verification: zero offset 16 and recompute
        verify_header = bytearray(header)
        struct.pack_into("<I", verify_header, 16, 0)
        self.assertEqual(zlib.crc32(verify_header[:92]) & 0xFFFFFFFF, head_crc)

        # Backup GPT generation
        backup_header = bytearray(header)
        struct.pack_into("<Q", backup_header, 24, 1000)  # MyLBA = alt_lba
        struct.pack_into("<Q", backup_header, 32, 1)     # AlternateLBA = pri_lba
        struct.pack_into("<Q", backup_header, 72, 996)   # Backup partition entry array
        struct.pack_into("<I", backup_header, 16, 0)     # Zero header CRC
        backup_crc = zlib.crc32(backup_header[:92]) & 0xFFFFFFFF
        struct.pack_into("<I", backup_header, 16, backup_crc)

        # Verify backup header CRC
        struct.pack_into("<I", backup_header, 16, 0)
        self.assertEqual(zlib.crc32(backup_header[:92]) & 0xFFFFFFFF, backup_crc)

    def test_gpt_slot_snapshot(self):
        """Exercise the real LUN lookup, table reader, writer and getvar decoder on memory disks."""
        ui = (HERE / "loader_06a_screen_ui.inc").read_text()
        helpers = ui[ui.index("static int\ngpt_match_name("):ui.index("/* The system image can be replaced")]
        harness = r"""
#include "efi.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <zlib.h>

#define BLOCK_PART_UNIT 1
static struct {
    uint32_t parts;
    struct { uint16_t flags, lun, unit; uint32_t block_size; uint64_t blocks; char name[36]; } part[4];
} block_shared;
static uint32_t block_media_ids[4];
static efi_block_io *block_bios[4];
static uint8_t ufs_buffer[65536];
static char loader_slot;
static int kernel_resources_held, firmware_fault, held_irq_masked;
static void *running_live;
static int str_eq(const char *a, const char *b) { return strcmp(a, b) == 0; }
static void print(const char *fmt, ...) { (void)fmt; }
static uint32_t ufs_crc32(const uint8_t *p, uint64_t n) { return crc32(0, p, n); }
""" + helpers + r"""
#include "loader_slots.inc"

static char android_slot;
static int platform_annibale;
static int *PLAT = &platform_annibale;
static efi_boot_services services, *BS = &services;
#include "loader_06b_android_slot.inc"
static unsigned gets_count, sets_count, locate_count;
static uint32_t boot_lun;
static int set_ignored;
static efi_status get_lun(qcom_ufs_boot_lun *u, uint32_t *lun) {
    (void)u;
    ++gets_count;
    *lun = boot_lun;
    return 0;
}
static efi_status set_lun(qcom_ufs_boot_lun *u, uint32_t lun) {
    (void)u;
    ++sets_count;
    if (!set_ignored) boot_lun = lun;
    return 0;
}
static efi_status locate(const efi_guid *guid, void *registration, void **iface) {
    static qcom_ufs_boot_lun u = {0x10003, NULL, get_lun, set_lun};
    (void)guid;
    (void)registration;
    ++locate_count;
    *iface = &u;
    return 0;
}

static efi_block_media media[2];
static efi_block_io bios[2];
static uint8_t disk[2][64 * 4096];
static unsigned reads, writes, flushes;
static int fail_read, fail_flush, ignore_write, miss_once, drift_read, drift_write;

static efi_status read_disk(efi_block_io *bio, uint32_t id, uint64_t lba, uint64_t size, void *data) {
    assert(!running_live && !kernel_resources_held && !firmware_fault && !held_irq_masked);
    unsigned bs = bio->media->block_size;
    assert(id < 2 && size % bs == 0 && lba < 64 && size / bs <= 64 - lba);
    reads++;
    if (fail_read == (int)lba) return EFI_ERROR_BIT;
    memcpy(data, disk[id] + lba * bs, size);
    if (drift_read == (int)reads) bio->media->media_id ^= 1;
    return 0;
}
static efi_status write_disk(efi_block_io *bio, uint32_t id, uint64_t lba, uint64_t size, void *data) {
    unsigned bs = bio->media->block_size;
    assert(id < 2 && size % bs == 0 && lba < 64 && size / bs <= 64 - lba);
    writes++;
    if (drift_write == (int)writes) {
        bio->media->media_id ^= 1;
        return EFI_ERROR_BIT;
    }
    if (!ignore_write && (int)writes!=miss_once) memcpy(disk[id] + lba * bs, data, size);
    return 0;
}
static efi_status flush(efi_block_io *bio) {
    (void)bio;
    return ++flushes == (unsigned)fail_flush ? EFI_ERROR_BIT : 0;
}
static void seal(uint8_t *header) {
    *(uint32_t *)(header + 16) = 0;
    *(uint32_t *)(header + 16) = ufs_crc32(header, 92);
}
static uint8_t *fixture(unsigned bs, uint8_t a, uint8_t b) {
    memset(disk, 0, sizeof(disk));
    reads = writes = flushes = fail_read = fail_flush = 0;
    block_shared.parts = 2;
    drift_read = drift_write = 0;
    for (unsigned i = 0; i < 2; i++) {
        media[i] = (efi_block_media){.media_id=i, .block_size=bs, .last_block=63};
        bios[i] = (efi_block_io){.media=&media[i], .read_blocks=read_disk, .write_blocks=write_disk, .flush_blocks=flush};
        media[i].present = 1;
        block_bios[i]=&bios[i];
        block_media_ids[i]=i;
        block_shared.part[i].block_size=bs;
        block_shared.part[i].blocks=64;
        block_shared.part[i].flags=BLOCK_PART_UNIT;
        block_shared.part[i].unit=i;
        block_shared.part[i].lun=i ? 4 : 0;
        uint8_t *head = disk[i]+bs, *parts = head+bs;
        memcpy(head,"EFI PART",8);
        *(uint32_t *)(head+8) = 0x10000;
        *(uint32_t *)(head+12) = 92;
        *(uint64_t *)(head+24) = 1;
        *(uint64_t *)(head+32) = 63;
        *(uint64_t *)(head+40) = 4;
        *(uint64_t *)(head+48) = 60;
        *(uint64_t *)(head+72) = 2;
        *(uint32_t *)(head+80) = 5;
        *(uint32_t *)(head+84) = 128;
        /* The final entry starts in the second 512-byte sector. Padding is outside the CRC. */
        if (i) {
            uint8_t *ea = parts+4*128, *eb = parts;
            ea[0] = 1; eb[0] = 2;
            ea[32] = 8; ea[40] = 15; eb[32] = 16; eb[40] = 23;
            ea[54] = a; eb[54] = b;
            memcpy(ea+56, u"boot_a", 14);
            memcpy(eb+56, u"boot_b", 14);
        }
        parts[640] = 0x9d;
        *(uint32_t *)(head+88) = ufs_crc32(parts, 640);
        seal(head);
        /* A valid secondary copy can independently confirm a torn header. */
        unsigned tail = 63 - (640 + bs - 1) / bs;
        uint8_t *alt = disk[i]+63*bs;
        memcpy(disk[i]+tail*bs,parts,(63-tail)*bs);
        memcpy(alt,head,bs);
        *(uint64_t *)(alt+24)=63; *(uint64_t *)(alt+32)=1; *(uint64_t *)(alt+72)=tail;
        seal(alt);
    }
    return disk[1]+bs;
}
static const char *query(const char *key) {
    const char *value = NULL;
    assert(slot_getvar(key, &value));
    return value;
}
static void unavailable(void) {
    slot_snapshot_start();
    assert(!query("current-slot") && !query("slot-retry-count:b") && !query("slot-successful:a"));
    assert(!writes && !flushes);
}
int main(void) {
    const char *value = NULL;
    assert(!slot_getvar("has-slot:boot", &value));
    assert(!query("current-slot"));
    loader_slot = 'a';
    fixture(4096, 0xb2, 0x6f);
    slot_snapshot_start();
    assert(reads == 2 && !writes && !flushes);
    running_live = disk;
    kernel_resources_held = 1;
    assert(str_eq(query("current-slot"), "b"));
    assert(str_eq(query("slot-retry-count:a"), "6") && str_eq(query("slot-retry-count:b"), "5"));
    assert(str_eq(query("slot-unbootable:a"), "yes") && str_eq(query("slot-unbootable:b"), "no"));
    assert(str_eq(query("slot-successful:a"), "no") && str_eq(query("slot-successful:b"), "yes"));
    slot_maintain_current();
    assert(reads == 2 && !writes && !flushes);
    unavailable();
    running_live = NULL;
    unavailable();
    kernel_resources_held = 0;
    assert(reads == 2);

    fixture(512, 0x3f, 0x42);
    slot_snapshot_start();
    assert(str_eq(query("current-slot"), "a"));
    assert(str_eq(query("slot-retry-count:a"), "7") && str_eq(query("slot-retry-count:b"), "0"));
    /* Maintaining the already-active loader slot marks it successful and is idempotent. */
    slot_maintain_current();
    assert(str_eq(query("current-slot"), "a") && str_eq(query("slot-successful:a"), "yes"));
    assert(writes == 4);
    unsigned before = writes;
    slot_maintain_current();
    assert(writes == before && str_eq(query("current-slot"), "a"));
    /* Switching to Android slot B updates GPT + snapshot; slot_maintain_current() must NOT hijack slot B back to A. */
    assert(slot_apply_active('b'));
    assert(str_eq(query("current-slot"), "b") && str_eq(query("slot-retry-count:b"), "5"));
    assert(disk[1][1024+54] == 0x6f && disk[1][1024+512+54] == 0x6a);
    assert(!memcmp(disk[1]+1024,disk[1]+61*512,1024));
    assert(writes == 8);
    slot_maintain_current();
    assert(writes == 8 && str_eq(query("current-slot"), "b") && str_eq(query("slot-retry-count:b"), "5"));
    /* W6E-2 fallback state (A unbootable 0xea, B active 0x7f): slot_maintain_current() leaves GPT and snapshot untouched. */
    fixture(4096, 0xea, 0x7f);
    slot_snapshot_start();
    assert(str_eq(query("current-slot"), "b") && str_eq(query("slot-unbootable:a"), "yes"));
    assert(str_eq(query("slot-retry-count:a"), "5") && str_eq(query("slot-retry-count:b"), "7"));
    slot_maintain_current();
    assert(writes == 0 && flushes == 0 && str_eq(query("current-slot"), "b") && str_eq(query("slot-unbootable:a"), "yes"));
    /* Torn primary GPT header CRC: snapshot fails closed, slot_maintain_current() does not write, explicit slot_apply_active() repairs and republishes. */
    {
        uint8_t *torn = fixture(512, 0x6f, 0x6a);
        torn[16] ^= 1;
        unavailable();
        slot_maintain_current();
        assert(writes == 0 && !query("current-slot"));
        assert(slot_apply_active('b'));
        assert(writes == 4 && str_eq(query("current-slot"), "b") && str_eq(query("slot-retry-count:b"), "5"));
    }

    for (int fail = 1; fail <= 3; fail++) {
        fixture(512, 0x3f, 0x42);
        slot_snapshot_start();
        fail_flush = fail;
        assert(!slot_apply_active('b'));
        assert(!query("current-slot") && !query("slot-successful:b"));
    }
    uint8_t *head = fixture(512, 0x6f, 0x6a);
    head[16] ^= 1;
    unavailable();
    assert(reads == 1);
    head = fixture(512, 0x6f, 0x6a);
    head[512+54] ^= 1;
    unavailable();
    assert(reads == 2);
    head = fixture(512, 0x6f, 0x6a);
    head[40] = 3;
    seal(head);
    unavailable();
    assert(reads == 1);
    head = fixture(512, 0x6f, 0x6a);
    *(uint32_t *)(head+80) = UINT32_MAX;
    seal(head);
    unavailable();
    assert(reads == 1);
    head = fixture(512, 0x6f, 0x6a);
    memcpy(head+512+128,head+512,128);
    *(uint32_t *)(head+88) = ufs_crc32(head+512,640);
    seal(head);
    unavailable();
    fixture(4096, 0x6f, 0x6a);
    fail_read = 2;
    unavailable();
    assert(reads == 2);
    fixture(512, 0x6f, 0x6a);
    block_shared.part[1].lun = 0xff;
    unavailable();
    assert(reads == 0);
    block_shared.parts = 4;
    block_shared.part[2].unit = block_shared.part[3].unit = 1;
    strcpy(block_shared.part[2].name, "boot_a");
    strcpy(block_shared.part[3].name, "boot_b");
    slot_snapshot_start();
    assert(str_eq(query("current-slot"), "a"));
    fixture(4096, 0x6e, 0x6f);
    slot_snapshot_start();
    assert(str_eq(query("current-slot"), "b"));
    fixture(4096, 0x6f, 0x6f);
    slot_snapshot_start();
    assert(!query("current-slot"));
    /* Unbootable active slot (0xaf) must be ignored in favor of bootable active B (0x6e), or fail closed if no bootable active slot exists. */
    fixture(4096, 0xaf, 0x6e);
    slot_snapshot_start();
    assert(str_eq(query("current-slot"), "b") && str_eq(query("slot-unbootable:a"), "yes") && str_eq(query("slot-unbootable:b"), "no"));
    fixture(4096, 0xaf, 0x6a);
    slot_snapshot_start();
    assert(!query("current-slot") && str_eq(query("slot-unbootable:a"), "yes"));
    fixture(4096, 0xef, 0xea);
    slot_snapshot_start();
    assert(!query("current-slot") && str_eq(query("slot-unbootable:a"), "yes") && str_eq(query("slot-unbootable:b"), "yes"));
    /* Active bootable slot with priority 0 (0x6c) vs inactive B (0x6a) resolves cleanly to A. */
    fixture(4096, 0x6c, 0x6a);
    slot_snapshot_start();
    assert(str_eq(query("current-slot"), "a"));

    /* A unit number is a handle index, not the LUN. No implicit LUN0
     * fallback to boot media and no first-match choice for duplicates. */
    fixture(512, 0x6f, 0x6a);
    block_shared.part[0].lun = 4;
    block_shared.part[1].lun = 0;
    assert(lun_get_bio(0, "super") == &bios[1]);
    block_shared.part[1].lun = 4;
    assert(lun_get_bio(4, "boot_a") == NULL);
    assert(!slot_apply_active('b') && !writes && !flushes);

    fixture(512, 0x6f, 0x6a);
    block_shared.part[0].lun = 0xff;
    assert(!lun_get_bio(0, "super"));
    block_shared.parts = 3;
    block_shared.part[2].unit = 0;
    strcpy(block_shared.part[2].name, "super");
    assert(lun_get_bio(0, "super") == &bios[0]);
    block_shared.part[0].lun = 3;
    assert(!lun_get_bio(0, "super"));
    assert(!slot_apply_active('b') && !writes && !flushes);

    for (int fault = 0; fault < 9; ++fault) {
        fixture(4096, 0x6f, 0x6a);
        switch (fault) {
            case 0: media[0].read_only = 1; break;
            case 1: bios[0].write_blocks = NULL; break;
            case 2: bios[1].flush_blocks = NULL; break;
            case 3: block_bios[0] = block_bios[1]; break;
            case 4: block_shared.part[0].flags |= 2; break;
            case 5: kernel_resources_held = 1; break;
            case 6: disk[0][4096 + 16] ^= 1; break;
            case 7: running_live = disk; break;
            case 8: disk[1][8192 + 54] ^= 1; break;
        }
        assert(!slot_apply_active('b') && !writes && !flushes && !slot_snapshot.valid);
        kernel_resources_held = 0;
        running_live = NULL;
    }

    /* Do not reseal unknown geometry or silently retry on another medium. */
    unsigned unsafe=0;
    for (int fault=0;fault<11;fault++) {
        uint8_t *h=fixture(fault==10 ? 512 : 4096,0x6f,0x6a);
        switch (fault) {
            case 0: media[0].present=0; break;
            case 1: media[1].logical=1; break;
            case 2: block_media_ids[0]^=1; break;
            case 3: block_shared.part[1].block_size=512; break;
            case 4: block_shared.part[0].blocks--; break;
            case 5: h[32]=62; seal(h); break;
            case 6: h[56]^=1; break; /* disk ID, not just a CRC */
            case 7: h[16]^=1; disk[1][63*4096+16]^=1; break;
            case 8: h[16]^=1; disk[1][62*4096+1]^=1; break;
            case 9: drift_read=4; break;
            case 10: drift_write=1; break;
        }
        int ok=slot_apply_active('b');
        if (ok || writes>(unsigned)(fault==10) || flushes || slot_snapshot.valid) {
            fprintf(stderr,"unexpected slot I/O fault=%d ok=%d writes=%u flushes=%u\n",fault,ok,writes,flushes);
            unsafe++;
        }
    }
    assert(!unsafe);
    /* The menu and USB both interpret NULL as permission to reboot. */
    fixture(4096, 0x6f, 0x6a);
    services.locate_protocol = locate;
    const char slots[] = {0, 'a', 'b', 'x'};
    for (unsigned l = 0; l < sizeof(slots); l++) {
        for (unsigned a = 0; a < sizeof(slots); a++) {
            if ((l == 1 && a == 2) || (l == 2 && a == 1)) continue;
            loader_slot = slots[l];
            android_slot = slots[a];
            assert(slot_set_active_other() != NULL && !locate_count && !writes && !flushes);
        }
    }
    loader_slot = 'b';
    android_slot = 'a';
    boot_lun = 2;
    assert(!slot_set_active_other() && boot_lun == 1 && gets_count == 2 && sets_count == 1);
    assert(str_eq(query("current-slot"), "a"));
    assert(!slot_set_active_other() && boot_lun == 1 && gets_count == 3 && sets_count == 1);
    loader_slot = 'a';
    android_slot = 'b';
    set_ignored = 1;
    assert(slot_set_active_other() && !slot_snapshot.valid && boot_lun == 1 && sets_count == 2);
    set_ignored = 0;
    assert(!slot_set_active_other() && boot_lun == 2 && sets_count == 3);
    assert(str_eq(query("current-slot"), "b"));
    /* Simulate a firmware write which returned success but did not stick. */
    ignore_write = 1;
    loader_slot = 'b';
    android_slot = 'a';
    assert(slot_set_active_other() && !slot_snapshot.valid && boot_lun == 2 && sets_count == 3);

    /* A successfully returned write may leave either copy unchanged. Verify
     * both LUNs, and do not touch the primary after a failed backup write. */
    unsigned unexpected=0;
    for (int failure=1;failure<=8;failure++) {
        unsigned bs=failure%2 ? 4096u : 512u;
        fixture(bs,0x6f,0x6a);
        uint8_t *header=disk[0]+bs;
        uint8_t *pa=header+bs, *pb=pa+128;
        const uint8_t inactive[]={0xd4,0x6c,0x03,0x77,0xd5,0x03,0xbb,0x42,
                                 0x8e,0xd1,0x37,0xe5,0xa8,0x8b,0xaa,0x34};
        pa[0]=3; memcpy(pb,inactive,16);
        pa[32]=24; pa[40]=31; pb[32]=32; pb[40]=39;
        memcpy(pa+56,u"test_a",14); memcpy(pb+56,u"test_b",14);
        *(uint32_t *)(header+88)=ufs_crc32(pa,640); seal(header);
        loader_slot='a'; android_slot='b'; boot_lun=1;
        ignore_write=0; miss_once=failure;
        unsigned sets=sets_count;
        const char *error=slot_set_active_other();
        if (!error || slot_snapshot.valid || boot_lun!=1 || sets!=sets_count) {
            fprintf(stderr,"slot accepted missing write %d\n",failure);
            unexpected++;
        } else if (failure<=2 || (failure>=5 && failure<=6)) {
            assert(writes==(failure<=2 ? 2u : 6u));
        }
    }
    assert(!unexpected);
    return 0;
}
"""
        with tempfile.TemporaryDirectory() as temp:
            source = Path(temp) / "slots.c"
            source.write_text(harness)
            binary = source.with_suffix("")
            subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
                            "-I", str(HERE), str(source), "-lz", "-o", str(binary)], check=True)
            subprocess.run([str(binary)], check=True)

    def test_slot_flash_boot_image_validation(self):
        """Exercise real slot_flash_boot_image() header, gzip, bounds, and K90 os_version checks."""
        ui = (HERE / "loader_06a_screen_ui.inc").read_text()
        # Stop at the function's closing brace, not the next banner helper:
        # unrelated UI state must not enter the in-memory image fixture.
        start = ui.index("static const char *\nslot_flash_boot_image(")
        flash_fn = ui[start:ui.index("\n}\n", start) + 3]
        harness = r"""
#include "efi.h"
#include <assert.h>
#include <stdint.h>
#include <string.h>
#include "slot_choice.h"

static uint8_t payload_buf[16384];
#define PAYLOAD_BASE ((uintptr_t)payload_buf)
#define PAYLOAD_CONTAINER_MAX sizeof(payload_buf)
static char loader_slot = 'a';
static int skip_ufs_arbitration = 1;
static unsigned flash_writes, flash_flushes, maintain_calls;
static int fail_flush;
static efi_block_media boot_media = { .media_id = 0, .block_size = 4096, .last_block = 3 };
static efi_status mock_write(efi_block_io *bio, uint32_t id, uint64_t lba, uint64_t sz, void *buf) {
    (void)bio; (void)id; (void)lba; (void)sz; (void)buf; flash_writes++; return 0;
}
static efi_status mock_flush(efi_block_io *bio) { (void)bio; flash_flushes++; return fail_flush ? EFI_ERROR_BIT : 0; }
static efi_block_io boot_bio = { .media = &boot_media, .write_blocks = mock_write, .flush_blocks = mock_flush };
static efi_block_io *find_partition_named(const char16 *name, uint64_t len) {
    (void)name; (void)len; return &boot_bio;
}
static void wdt_pet(void) {}
static void slot_maintain_current(void) { maintain_calls++; }
""" + flash_fn + r"""
static void make_img(uint32_t ver, uint32_t page, uint32_t ksz, uint32_t os_ver, uint8_t m0, uint8_t m1) {
    memset(payload_buf, 0, sizeof(payload_buf));
    memcpy(payload_buf, "ANDROID!", 8);
    *(uint32_t *)(payload_buf + 8) = ksz;
    *(uint32_t *)(payload_buf + 36) = page;
    *(uint32_t *)(payload_buf + 40) = ver;
    *(uint32_t *)(payload_buf + 44) = os_ver;
    if (page + 2 <= sizeof(payload_buf)) { payload_buf[page] = m0; payload_buf[page + 1] = m1; }
}
int main(void) {
    char other = 0;
    slot_choose(SLOT_LOADER, SLOT_ANDROID, &loader_slot, &other);
    assert(loader_slot == 'a' && other == 'b');
    make_img(4, 4096, 1024, 0x1e0001a2u, 0x1f, 0x8b);
    assert(slot_flash_boot_image('a', 8192) != NULL && !flash_writes);
    make_img(1, 2048, 1024, 0x1e0001a2u, 'M', 'Z');
    assert(slot_flash_boot_image('a', 8192) != NULL && !flash_writes);
    make_img(1, 2048, 9000, 0x1e0001a2u, 0x1f, 0x8b);
    assert(slot_flash_boot_image('a', 8192) != NULL && !flash_writes);
    make_img(1, 2048, 1024, 0u, 0x1f, 0x8b);
    assert(strstr(slot_flash_boot_image('a', 8192), "os_version") != NULL && !flash_writes);
    make_img(1, 2048, 1024, 0x1e0001a2u, 0x1f, 0x8b);
    assert(slot_flash_boot_image('b', 8192) != NULL && !flash_writes);
    assert(slot_flash_boot_image('a', 8192) == NULL && flash_writes == 1 && flash_flushes == 1 && maintain_calls == 1);
    for (uint32_t ver = 3; ver <= 4; ver++) {
        make_img(ver, 4096, 1024, 0, 0x1f, 0x8b);
        *(uint32_t *)(payload_buf + 36) = 0;
        *(uint32_t *)(payload_buf + 20) = ver == 3 ? 1580 : 1584;
        *(uint32_t *)(payload_buf + 16) = 0x1e0001a2;
        payload_buf[4098] = 8;
        assert(slot_flash_boot_image('a', 8192) != NULL && flash_writes == ver - 2);
        memcpy(payload_buf + 44, "hackios.loader=xnuloader", sizeof("hackios.loader=xnuloader"));
        assert(slot_flash_boot_image('b', 8192) != NULL);
        assert(slot_flash_boot_image('a', 5096) != NULL);
        *(uint32_t *)(payload_buf + 12) = 4096;
        assert(slot_flash_boot_image('a', 8192) != NULL);
        *(uint32_t *)(payload_buf + 12) = 0;
        *(uint32_t *)(payload_buf + 16) = 0;
        assert(slot_flash_boot_image('a', 8192) != NULL && flash_writes == ver - 2);
        *(uint32_t *)(payload_buf + 16) = 0x1e0001a2;
        assert(slot_flash_boot_image('a', 8192) == NULL && flash_writes == ver - 1);
    }

    unsigned before_flush = maintain_calls;
    make_img(1, 2048, 1024, 0x1e0001a2u, 0x1f, 0x8b);
    fail_flush = 1;
    assert(slot_flash_boot_image('a', 8192) != NULL && maintain_calls == before_flush);
    unsigned before_write = flash_writes;
    boot_media.read_only = 1;
    assert(slot_flash_boot_image('a', 8192) != NULL && flash_writes == before_write);
    boot_media.read_only = 0;
    boot_bio.flush_blocks = NULL;
    assert(slot_flash_boot_image('a', 8192) != NULL && flash_writes == before_write);
    return 0;
}
"""
        with tempfile.TemporaryDirectory() as temp:
            source = Path(temp) / "flash.c"
            source.write_text(harness)
            binary = source.with_suffix("")
            subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
                            "-I", str(HERE), str(source), "-o", str(binary)], check=True)
            subprocess.run([str(binary)], check=True)

    def test_slot_choice_from_boot_images(self):
        """Build slot_choice.h on the host and classify loader and Android boot images."""
        def boot_image(version, page, kernel, marked=False):
            head = bytearray(8192)
            head[:8] = b"ANDROID!"
            struct.pack_into("<I", head, 36, page)
            struct.pack_into("<I", head, 40, version)
            struct.pack_into("<I", head, 8, 1024)
            if version != 1:
                struct.pack_into("<II", head, 16, 0x1e0001a2, 1580 if version == 3 else 1584)
                page = 4096
                if marked:
                    struct.pack_into("<24s", head, 44, b"hackios.loader=xnuloader")
            head[page:page + len(kernel)] = kernel
            if kernel == b"MZ":
                head[page + 56:page + 60] = b"ARMd"
            return bytes(head)

        images = {
            "loader": boot_image(1, 2048, b"\x1f\x8b\x08"),
            "android_v4": boot_image(4, 0, b"MZ"),
            "v1_raw_kernel": boot_image(1, 2048, b"MZ"),
            "v3": boot_image(3, 0, b"\x1f\x8b\x08", True),
            "v4": boot_image(4, 0, b"\x1f\x8b\x08", True),
            "unmarked": boot_image(4, 0, b"\x1f\x8b\x08"),
            "blank": bytes(8192),
        }
        harness = r"""
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "slot_choice.h"
int main(int argc, char **argv) {
    static uint8_t head[SLOT_HEAD_BYTES];
    int in[2];
    for (int i = 0; i < 2; i++) {
        FILE *f = fopen(argv[1 + i], "rb");
        size_t n = fread(head, 1, sizeof(head), f);
        fclose(f);
        in[i] = boot_image_kind(head, n, 96u << 20, 0);
    }
    char loader = 1, android = 1;
    slot_choose(in[0], in[1], &loader, &android);
    printf("%d %d %c %c\n", in[0], in[1], loader ? loader : '-', android ? android : '-');
    return 0;
}
"""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            for name, data in images.items():
                (root / name).write_bytes(data)
            (root / "harness.c").write_text(harness)
            binary = root / "harness"
            subprocess.run(["cc", "-std=c11", "-Wall", "-Werror", "-I", str(HERE), "-o", str(binary),
                            str(root / "harness.c")], check=True)

            def choose(a, b):
                out = subprocess.run([str(binary), str(root / a), str(root / b)], check=True,
                                     capture_output=True, text=True).stdout.split()
                return out[0] == "1", out[1] == "1", out[2], out[3]

            self.assertEqual(choose("loader", "android_v4"), (True, False, "a", "b"))
            self.assertEqual(choose("android_v4", "loader"), (False, True, "b", "a"))
            for version in ("v3", "v4"):
                self.assertEqual(choose(version, "android_v4"), (True, False, "a", "b"))
                self.assertEqual(choose("android_v4", version), (False, True, "b", "a"))
                self.assertEqual(choose(version, "loader"), (True, True, "-", "-"))
                self.assertEqual(choose(version, "unmarked"), (True, False, "-", "-"))
                self.assertEqual(choose(version, "blank"), (True, False, "-", "-"))
            # Started from RAM by LK with Android in both slots: nothing names a slot.
            self.assertEqual(choose("android_v4", "android_v4"), (False, False, "-", "-"))
            self.assertEqual(choose("loader", "loader"), (True, True, "-", "-"))
            self.assertEqual(choose("v1_raw_kernel", "blank"), (False, False, "-", "-"))


class TestLoaderScreen(unittest.TestCase):
    def test_ui_rendering_and_fault_banner_preservation(self):
        """Compile UI code on host and verify boot menu, USB progress, and fault banner layout."""
        harness = r"""
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint16_t char16;
typedef uint64_t efi_status;
#define EFIAPI
#define EFI_ERROR(x) ((x) != 0)
static struct { uint64_t base; uint32_t width, height, stride; } SCREEN;
static struct { void *con_in; } st_inst, *ST = &st_inst;
static unsigned stall_steps, stalled_us;
static efi_status test_stall(uint64_t us) {
    stall_steps++;
    stalled_us += (unsigned)us;
    return 0;
}
static struct { efi_status (*stall)(uint64_t); } bs_inst = {test_stall}, *BS = &bs_inst;
static void *running_live = NULL;
static int kernel_resources_held = 0, firmware_fault = 0, held_irq_masked = 0;
static int usb_connected = 1, skip_ufs_arbitration = 0;
static uint64_t host_last_cmd = 0, fake_cntvct = 1000;
static int boot_fallback_stay = 0;
static char log_buf[4096];
static uint32_t log_len = 0;
static char last_result[64] = "early-exception 0 0xffffffff0071a42c0";
#define CTX_LOG_PA  0
#define CTX_LOG_LEN 1
static uint64_t loader_ctx[2];
#define READ_SYSREG(reg) (strcmp(#reg, "CNTFRQ_EL0") == 0 ? 19200000ULL : fake_cntvct)
static uint8_t mock_payload[4096];
#define PAYLOAD_BASE ((uintptr_t)mock_payload)
#define PAYLOAD_CONTAINER_MAX sizeof(mock_payload)
static struct { uintptr_t fb_base; } platform_annibale = { 0xdeadbeefULL };
static int str_eq(const char *a, const char *b) { return strcmp(a, b) == 0; }
static int starts_with(const char *s, const char *p) { return strncmp(s, p, strlen(p)) == 0; }
static void print(const char *fmt, ...) { (void)fmt; }
static void wdt_pet(void) {}
static int reboots;
static void reboot(void) { reboots++; }
static void clean_dcache(uint64_t s, uint64_t e) { (void)s; (void)e; }
typedef struct { uint32_t media_id; uint32_t block_size; uint64_t last_block; uint8_t read_only, present, logical; } efi_media;
typedef struct efi_block_io {
    efi_media *media;
    efi_status (*read_blocks)(struct efi_block_io *, uint32_t, uint64_t, uint64_t, void *);
    efi_status (*write_blocks)(struct efi_block_io *, uint32_t, uint64_t, uint64_t, void *);
    efi_status (*flush_blocks)(struct efi_block_io *);
} efi_block_io;
#define BLOCK_PART_UNIT 1
static struct {
    uint32_t parts;
    struct { uint32_t flags; uint16_t lun, unit; uint32_t block_size; uint64_t blocks; char name[36]; } part[4];
} block_shared;
static uint32_t block_media_ids[4];
static efi_block_io *block_bios[4];
static uint8_t ufs_buffer[65536];
#define IOS_MENU_LABEL "iOS 99.1 (T1)"
#define IOS_MENU_CHECKS {{0,4096,11},{8192,4096,22}}
static uint8_t menu_disk[12288];
static efi_media menu_media = {4, 512, 23, 0, 1, 1};
static efi_status read_menu_disk(efi_block_io *bio, uint32_t id, uint64_t lba,
                                 uint64_t bytes, void *out) {
    uint64_t offset = lba * bio->media->block_size;
    if (id != 4 || offset + bytes > sizeof(menu_disk)) return 1;
    memcpy(out, menu_disk + offset, bytes);
    return 0;
}
static efi_block_io menu_bio = {&menu_media, read_menu_disk, NULL, NULL};
static uint32_t ufs_crc32(const void *d, uint64_t n) {
    return n ? *(const uint8_t *)d : 0;
}
static efi_block_io *find_partition_named(const char16 *n, uint64_t l) {
    return l == 7 && memcmp(n, u"darwin", 7 * sizeof(char16)) == 0 ? &menu_bio : NULL;
}
static const char *loader_version(void) { return "v9.8.7"; }

#include "loader_06a_screen_ui.inc"
#ifdef K90_M3E_MENU
static void usb_poll_command(void) { fake_cntvct += 600ULL; }
static const char *test_keys = "";
static efi_status idle_console(efi_simple_text_input *in, efi_input_key *key) {
    (void)in;
    if (!*test_keys) return 1;
    key->scan_code = 0;
    key->unicode_char = *test_keys++;
    return 0;
}
static int note_pixels(const uint32_t *fb, int top) {
    int count = 0;
    for (int y = top; y < top + 36; ++y)
        for (int x = 0; x < 1156; ++x)
            if ((fb[y * 1156 + x] & 0xffffff) != MY_BG) ++count;
    return count;
}
#else
static void usb_poll_command(void) { fake_cntvct += 1920000ULL; }
#endif

static int count_nonzero_in_band(const uint32_t *fb, int y0, int y1) {
    int nz = 0;
    for (int y = y0; y < y1; y++) {
        for (int x = 0; x < 1156; x++) {
            if ((fb[y * 1156 + x] & 0x00ffffffu) != 0) nz++;
        }
    }
    return nz;
}

int main(void) {
    uint32_t *fb = calloc(1156 * 2510, sizeof(uint32_t));
    SCREEN.base = (uint64_t)(uintptr_t)fb;
    SCREEN.width = 1156;
    SCREEN.height = 2510;
    SCREEN.stride = 1156 * 4;

    /* Both the normal menu and the host hand-off use the same bridge.
     * This exercise has no slot writer or physical reset. */
    UI.ready = 1;
    firmware_fault = 1;
    ui_android_transition();
    firmware_fault = 0;
    boot_menu_active = 1;
    ui_android_transition();
    boot_menu_active = 0;
    kernel_resources_held = 1;
    ui_android_transition();
    kernel_resources_held = 0;
    if (stall_steps || reboots) return 30;
    ui_reboot_android();
    if (stall_steps != 16 || stalled_us != 256000 || reboots != 1) return 31;
    if (fb[(2510 / 2 + 21) * 1156 + 1156 / 2 + 286] != UI_WHITE) return 32;
    reboots = 0;
    BS = NULL;
    ui_android_transition();
    if (stall_steps != 16 || reboots) return 33;
    BS = &bs_inst;
    UI.ready = 0;
    menu_disk[0] = 11;
    menu_disk[8192] = 22;
    if (strcmp(menu_read_ios_title(), IOS_MENU_LABEL)) return 16;
    menu_disk[8192] = 23;
    if (strcmp(menu_read_ios_title(), menu_ios_unknown)) return 17;
    menu_disk[8192] = 22;
    menu_media.last_block = 22;
    if (strcmp(menu_read_ios_title(), menu_ios_unknown)) return 18;
    menu_media.last_block = 23;
    menu_media.media_id = 5;
    if (strcmp(menu_read_ios_title(), menu_ios_unknown)) return 19;
    menu_media.media_id = 4;
    menu_media.block_size = 4096;
    menu_media.last_block = 2;
    menu_ios_title = menu_read_ios_title();
    loader_slot = 'a';
    android_slot = 'b';
    slot_update_menu_text();
    if (strcmp(menu_item_ios, IOS_MENU_LABEL " (SLOT A)")) return 20;
    ui_draw_menu(MENU_CHOICE_IOS, 5, 0);
    if (count_nonzero_in_band(fb, 200, 1520) < 50000) return 1;
    /* under the countdown: the loader's version and the kernel's, two dim lines */
    if (count_nonzero_in_band(fb, 1556, 1600) < 1000 || count_nonzero_in_band(fb, 1604, 1648) < 1000) return 11;

    /* the kernel's own version string: a format string is passed over, the builder field kept */
    static const char ours[] = "xx\0Darwin Kernel Version %s\0..Darwin Kernel Version 25.6.0: Mon Oct 26 12:50:44 "
        "CST 2026; builder:xnu12377[xnu-12377.121.6-1-gaec10a9-dirty]/BUILD/obj/DEVELOPMENT_ARM64_BCM2837\0tail";
    menu_kernel_version((const uint8_t *)ours, sizeof(ours));
    if (strcmp(menu_kernel_text, "Kernel Darwin 25.6.0  xnu12377[xnu-12377.121.6-1-gaec10a9-dirty]") != 0) return 12;
    static const char apple[] = "Darwin Kernel Version 25.6.0: Thu Aug 14 21:39:27 PDT 2026; "
        "root:xnu-12377.121.6~1/RELEASE_ARM64_T8140";
    menu_kernel_version((const uint8_t *)apple, sizeof(apple) - 1);
    if (strcmp(menu_kernel_text, "Kernel Darwin 25.6.0  xnu-12377.121.6~1") != 0) return 13;
    static const char cut[] = "....Darwin Kernel Version 25.6";
    menu_kernel_version((const uint8_t *)cut, sizeof(cut) - 1);
    if (strcmp(menu_kernel_text, "Kernel Darwin 25.6") != 0) return 14;
    strcpy(menu_kernel_text, "Kernel unknown");
    menu_kernel_version((const uint8_t *)"Darwin Kernel Version x", 23);
    menu_kernel_version(NULL, 1u << 20);
    if (strcmp(menu_kernel_text, "Kernel unknown") != 0) return 15;

    ui_draw_ios_boot_splash();
    if (count_nonzero_in_band(fb, 450, 2380) < 10000) return 2;
    const char *boot_log =
        "Darwin Kernel Version 25.6.0\n"
        "vm_page_bootstrap: 774811 free pages\n"
        "adreno8: step 14: configure gpu SMMU context 0\n"
        "[ ok ] mount the persistent data volume on /private/var\n"
        "2026-11-09 20:38:36.810879+0800 backboardd[41:276]  IOMobileFramebufferOpen:  success, return 0\n";
    ui_boot_watch_step(boot_log, (uint32_t)strlen(boot_log));
    if (UI_BOOT.pct != 100 || UI_BOOT.done != 1) return 5;
    if (count_nonzero_in_band(fb, 900, 1450) < 5000) return 6;

    const char *klog = "panic(cpu 0): kernel trap\nhalting cpu 0 and returning to xnuloader stub\n";
    loader_ctx[CTX_LOG_PA] = (uint64_t)(uintptr_t)klog;
    loader_ctx[CTX_LOG_LEN] = strlen(klog);
    UI.ready = 1;
    boot_fallback_enter();
    /* Subsequent ui_init() from usb_command_loop() must preserve the fault banner below y=1250 */
    ui_init();
    if (count_nonzero_in_band(fb, 240, 670) < 10000) return 3;
    if (count_nonzero_in_band(fb, 1250, 2450) < 20000) return 4;

    /* Returned power calls are not kernel panics, even if resources remain held. */
    if (!str_eq(ui_fallback_title(last_result), "KERNEL FAULT / HUNG - FASTBOOT RECOVERY")) return 24;
    if (!str_eq(ui_fallback_title("poweroff-failed 0 0"), "POWER OFF FAILED - PSCI RETURNED")) return 25;
    if (!str_eq(ui_fallback_title("returned 120 0"), "XNU RETURNED - CHECK KERNEL LOG")) return 26;
    kernel_resources_held = 1;
    if (!str_eq(ui_fallback_title("poweroff-failed 1 0"), "POWER OFF FAILED - RESOURCES HELD")) return 27;
    if (!str_eq(ui_fallback_title("returned-held 120 0"), "XNU RETURNED HELD - CHECK KERNEL LOG")) return 28;
    boot_fallback_stay = 1;
    if (!str_eq(ui_fallback_title("returned-held 120 0"), "BACK FROM IOS - STATUS AND KERNEL LOG")) return 29;
    kernel_resources_held = boot_fallback_stay = 0;

#ifdef K90_M3E_MENU
    if (!k90_supported()) return 34;
    SCREEN.stride = 1156 * 4 - 4;
    if (k90_supported()) return 35;
    SCREEN.stride = 1156 * 4;
    k90_heading();
    k90_footer();
    if (!note_pixels(fb, 2290) || !note_pixels(fb, 2334) || !note_pixels(fb, 2378)) return 36;
    android_slot = 'a';
    loader_slot = 'b';
    if (!k90_slots_known()) return 37;
    if (k90_pick(MENU_CHOICE_ANDROID, 1) != MENU_CHOICE_IOS) return 38;
    if (k90_pick(MENU_CHOICE_IOS, 1) != MENU_CHOICE_FASTBOOT) return 39;
    /* Known A/B layout and an idle console: selection is HyperOS after 5s
     * with or without a passive USB connection. No slot/firmware I/O here. */
    static efi_simple_text_input input = {NULL, idle_console, NULL};
    ST->con_in = &input;
    for (int cable = 0; cable < 2; cable++) {
        usb_connected = cable;
        uint64_t t0 = fake_cntvct;
        if (ui_boot_menu() != MENU_CHOICE_ANDROID) return 7;
        uint64_t ms = (fake_cntvct - t0) / 19200ULL;
        if (ms < 5000 || ms > 5010) return 8;
        if (k90_watch || boot_menu_active) return 9;
    }
    test_keys = "-\r";
    if (ui_boot_menu() != MENU_CHOICE_IOS || !k90_watch || boot_menu_active) return 40;
    ui_init();
    if (k90_watch) return 41;
    test_keys = "3\r";
    if (ui_boot_menu() != MENU_CHOICE_FASTBOOT || k90_watch || boot_menu_active) return 42;
    android_slot = 'b';
    if (k90_slots_known()) return 43;
    ST->con_in = NULL;
#else
    /* Unplugged menu expires in ~5 s (including 1.5 s pre-poll); USB-connected menu waits ~15 s. */
    usb_connected = 0;
    uint64_t t0 = fake_cntvct;
    if (ui_boot_menu() != MENU_CHOICE_IOS) return 7;
    uint64_t unplugged_secs = (fake_cntvct - t0) / 19200000ULL;
    if (unplugged_secs < 6 || unplugged_secs > 8) return 8;

    usb_connected = 1;
    t0 = fake_cntvct;
    if (ui_boot_menu() != MENU_CHOICE_IOS) return 9;
    uint64_t plugged_secs = (fake_cntvct - t0) / 19200000ULL;
    if (plugged_secs < 15 || plugged_secs > 17) return 10;
#endif

    /* Host silence restarts the fallback after 120 s, except after the five-finger gesture,
     * where a person is there and the loader waits with no time limit. */
    const uint64_t sec = 19200000ULL;
    boot_fallback_stay = 0;
    boot_fallback_enter();
    reboots = 0;
    fake_cntvct += 119 * sec;
    boot_fallback_check();
    if (reboots != 0) return 21;
    fake_cntvct += 2 * sec;
    boot_fallback_check();
    if (reboots != 1) return 22;

    boot_fallback_stay = 1;
    boot_fallback_enter();
    reboots = 0;
    fake_cntvct += 3600 * sec;
    boot_fallback_check();
    if (reboots != 0) return 23;

    free(fb);
    return 0;
}
"""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "harness.c").write_text(harness)
            variants = {"stock": [], "m3e": ["-DK90_M3E_MENU", "-DK90_REQUIRE_POWER=0", "-DK90_USE_AITO=1"]}
            for name, options in variants.items():
                with self.subTest(menu=name):
                    binary = root / name
                    subprocess.run(["cc", "-std=c11", "-O1", "-Wall", "-Wextra", "-Wno-unused-function",
                                    "-Werror", *options, "-I", str(HERE), "-o", str(binary),
                                    str(root / "harness.c")], check=True)
                    subprocess.run([str(binary)], check=True, timeout=60)


class TestStandalonePackager(unittest.TestCase):
    def test_imported_factory_address(self):
        import struct
        pack = self.packager()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            for name in ("kernel", "root", "boot"):
                (root / name).write_bytes(b"test image")
            # Synthetic identifiers from the documentation address block.
            addresses = ["00:00:5e:00:53:01", "00:00:5e:00:53:02"]
            for n, address in enumerate(addresses):
                source, out = root / "mac", root / f"payload-{n}"
                source.write_text(address.upper() + "\n")
                pack.build_standalone_payload(root/"kernel", root/"root", out, boot_image=root/"boot",
                                              wifi_mac_file=source, lz4=False)
                data = out.read_bytes()
                pos = 8
                while data[pos:pos+7] != b"cmdline":
                    length = struct.unpack_from("<I", data, pos+16)[0]
                    pos += 24 + ((length+15)//16)*16
                length = struct.unpack_from("<I", data, pos+16)[0]
                tokens = data[pos+24:pos+24+length-1].decode().split()
                self.assertEqual([t for t in tokens if t.startswith("wifi_mac=")], ["wifi_mac=" + address])
                self.assertEqual(out.stat().st_mode & 0o777, 0o600)
            self.assertNotEqual((root/"payload-0").read_bytes(), (root/"payload-1").read_bytes())

    def packager(self):
        spec = importlib.util.spec_from_file_location('standalone_under_test', HERE / 'mkstandalone.py')
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module

    def test_resident_boot_bytes_and_ufs_command(self):
        module = self.packager()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            kernel, helper, boot = (root / name for name in ('kernel', 'helper', 'boot'))
            kernel.write_bytes(b'kernel fixture')
            helper.write_bytes(b'helper volume')
            boot.write_bytes(b'NXSB' + bytes(range(256)) * 17)
            output = root / 'payload.bin'
            # Compression has its own CLI self-test; inspect the real mkpayload output here.
            with patch.object(module, 'compress_lz4'):
                module.build_standalone_payload(kernel, helper, output, boot_image=boot)
            data = output.read_bytes()
            magic, length = struct.unpack_from('<II', data)
            self.assertEqual((magic, length), (0x50554E58, len(data) - 8))
            entries, offset = {}, 8
            while data[offset]:
                name, size, reserved = struct.unpack_from('<16sII', data, offset)
                name = name.rstrip(b'\0').decode('ascii')
                self.assertNotIn(name, entries)
                self.assertEqual(reserved, 0)
                entries[name] = data[offset + 24:offset + 24 + size]
                self.assertEqual(len(entries[name]), size)
                offset += 24 + ((size + 15) & ~15)
            self.assertEqual(data[offset:], bytes(24))
            self.assertEqual(entries['rdimage'], boot.read_bytes())
            self.assertEqual(entries['ramdisk'], helper.read_bytes())
            self.assertEqual(entries['kernel'], kernel.read_bytes())
            self.assertEqual(entries['memsize'], b'340000000\0')
            self.assertNotIn('rdfile', entries)
            self.assertNotIn('rdres', entries)
            self.assertTrue(entries['cmdline'].endswith(b'\0'))
            args = entries['cmdline'][:-1].decode().split()
            for expected in ('rootdev=md0', 'root_apfs=ufs_darwin', 'ufs=2', 'ufs_native=1',
                             'battery=1', 'pcie=10', 'wifi=1', 'wifi_awdl=1', 'dl_max=1', 'cam=5', 'torch=1',
                             'modem=3', 'bb=1', 'ipa_data=1', 'modem_no_wds=0',
                             'bb_sim_activation=1', 'modem_nas_usage=2'):
                key = expected.split('=', 1)[0]
                self.assertEqual([arg for arg in args if arg.split('=', 1)[0] == key], [expected])
            self.assertEqual([arg for arg in args if arg.split('=', 1)[0] == 'rd'], [])
            # the rest of the release comes from the kernel's defaults, never from both places
            defaults = module.kernel_boot_defaults().decode().split()
            for expected in ('touchscreen=2', 'buttons=1', 'metal=1', 'cpufreq=1', 'wifi_mlo=1',
                             'wifi_station=1', 'wifi_ba=1', 'bt=4', 'ufs_native_auto_hibern8=2'):
                self.assertIn(expected, defaults)
            self.assertFalse({a.split('=', 1)[0] for a in args} & {a.split('=', 1)[0] for a in defaults})

    def test_invalid_boot_size_refused_before_output_or_subprocess(self):
        module = self.packager()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            kernel, helper, boot = (root / name for name in ('kernel', 'helper', 'boot'))
            kernel.write_bytes(b'kernel fixture')
            helper.write_bytes(b'helper volume')
            output = root / 'new-directory' / 'payload.bin'
            for size in (0, 64 * 1024 * 1024 + 1):
                with self.subTest(size=size):
                    with boot.open('wb') as stream:
                        stream.truncate(size)
                    with patch.object(module.subprocess, 'run') as run, patch.object(module, 'compress_lz4') as compress:
                        with self.assertRaises(ValueError):
                            module.build_standalone_payload(kernel, helper, output, boot_image=boot)
                        run.assert_not_called()
                        compress.assert_not_called()
                    self.assertFalse(output.parent.exists())

    def test_full_container_limit_preserves_existing_output(self):
        module = self.packager()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            kernel, helper, boot = (root / name for name in ('kernel', 'helper', 'boot'))
            # Each entry fits separately; the complete uncompressed container exceeds 128 MiB.
            for path, mib in ((kernel, 60), (helper, 60), (boot, 16)):
                with path.open('wb') as stream:
                    stream.truncate(mib * 1024 * 1024)
            output = root / 'payload.bin'
            output.write_bytes(b'existing payload')
            with patch.object(module, 'compress_lz4') as compress:
                with self.assertRaisesRegex(RuntimeError, 'loader container limit'):
                    module.build_standalone_payload(kernel, helper, output, boot_image=boot)
                compress.assert_not_called()
            self.assertEqual(output.read_bytes(), b'existing payload')

    def test_duplicate_root_and_ufs_arguments_rejected_before_build(self):
        module = self.packager()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            fixture = root / 'fixture'
            fixture.write_bytes(b'fixture')
            output = root / 'new-directory' / 'payload.bin'
            with patch.object(module.subprocess, 'run') as run, patch.object(module, 'compress_lz4') as compress:
                for argument in ('rd=md0', 'rootdev=md0', 'root_apfs=ufs_darwin', 'ufs=2', 'ufs_native=1'):
                    with self.subTest(argument=argument), self.assertRaises(ValueError):
                        module.build_standalone_payload(fixture, fixture, output, boot_image=fixture,
                                                       cmdline=module.DEFAULT_CMDLINE + ' ' + argument)
                run.assert_not_called()
                compress.assert_not_called()
            self.assertFalse(output.parent.exists())

    def test_standalone_rejects_enrollment_before_creating_output(self):
        module = self.packager()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            fixture = root / 'input'
            fixture.write_bytes(b'fixture')
            output = root / 'new-directory' / 'payload.bin'
            with patch.object(module.subprocess, 'run') as run:
                for argument in ('modem_enroll', 'modem_enroll=0', 'modem_enroll=1'):
                    with self.subTest(argument=argument), self.assertRaisesRegex(ValueError, 'modem_enroll'):
                        module.build_standalone_payload(fixture, fixture, output, boot_image=fixture,
                                                        cmdline=module.DEFAULT_CMDLINE + ' ' + argument)
                run.assert_not_called()
            self.assertFalse(output.parent.exists())

    def test_stale_macho_kernel_without_return_quiesce_rejected(self):
        module = self.packager()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            kernel, helper, boot = (root / name for name in ('kernel', 'helper', 'boot'))
            kernel.write_bytes(b'\xcf\xfa\xed\xfe' + b'\x00' * (1048576 + 64))
            helper.write_bytes(b'NXSB' + b'\x00' * 1024)
            boot.write_bytes(b'NXSB' + b'\x00' * 1024)
            output = root / 'new-directory' / 'payload.bin'
            with patch.object(module.subprocess, 'run') as run, patch.object(module, 'compress_lz4') as compress:
                with self.assertRaisesRegex(ValueError, '_adreno8_return_quiesce'):
                    module.build_standalone_payload(kernel, helper, output, boot_image=boot)
                run.assert_not_called()
                compress.assert_not_called()
            self.assertFalse(output.parent.exists())

    def test_macho_kernel_without_boot_defaults_rejected(self):
        module = self.packager()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            kernel, helper, boot = (root / name for name in ('kernel', 'helper', 'boot'))
            kernel.write_bytes(b'\xcf\xfa\xed\xfe' + b'_adreno8_return_quiesce' + b'\x00' * 1048576)
            helper.write_bytes(b'NXSB' + b'\x00' * 1024)
            boot.write_bytes(b'NXSB' + b'\x00' * 1024)
            output = root / 'new-directory' / 'payload.bin'
            with patch.object(module.subprocess, 'run') as run:
                with self.assertRaisesRegex(ValueError, 'ANNIBALE_BOOT_DEFAULTS'):
                    module.build_standalone_payload(kernel, helper, output, boot_image=boot)
                run.assert_not_called()
            self.assertFalse(output.parent.exists())

    def test_cmdline_the_loader_would_cut_refused(self):
        # 1023 bytes for the kernel less the 174 the loader can add (mkpayload.py LOADER_WORDS)
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / 'kernel').write_bytes(b'kernel fixture')
            for limit in (849, 3921):
                if limit == 3921:
                    (root / 'kernel').write_bytes(b'annibale.bootargs.v3:4096')
                for length in sorted({849, 850, limit, limit + 1}):
                    output = root / f'line-{limit}-{length}'
                    line = 'x=' + 'y' * (length - 9) + ' last=7'
                    result = subprocess.run(['python3', str(HERE / 'mkpayload.py'), '-o', str(output),
                                             'kernel=' + str(root / 'kernel'), '--cmdline', line],
                                            capture_output=True, text=True)
                    if length > limit:
                        self.assertNotEqual(result.returncode, 0)
                        self.assertIn(f'the kernel takes {limit}', result.stderr)
                        self.assertFalse(output.exists())
                    else:
                        self.assertEqual(result.returncode, 0, result.stderr)
                        image = output.read_bytes()
                        self.assertEqual(image[8:24].rstrip(b'\0'), b'kernel4k' if length > 849 else b'kernel')
                        self.assertIn(line.encode() + b'\0', image)

    def test_mkstandalone_script(self):
        script = HERE / "mkstandalone.py"
        res = subprocess.run(["python3", str(script), "--test"], capture_output=True, text=True)
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        self.assertIn("mkstandalone self-test: PASS", res.stdout)

    def test_loader_default_root_bootarg_is_rootdev_not_rd(self):
        source = (HERE / "loader_05_layout_run_kernel.inc").read_text()
        self.assertIn('"rootdev=md0 "', source)
        self.assertNotIn('"rd=md0 "', source)


if __name__ == "__main__":
    unittest.main()
