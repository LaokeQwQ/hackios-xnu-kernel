#!/usr/bin/env python3
"""Run the loader inventory and mailbox against RAM-only EFI protocol fixtures."""
from pathlib import Path
import os
import shlex
import subprocess
import tempfile

LOADER = Path(__file__).resolve().parents[2] / "xnuloader"

PRE = r"""
#include <stdbool.h>
#include <stdint.h>
#include <assert.h>
#include <string.h>
#include <stdio.h>
#include "efi.h"
static void print(const char *fmt, ...) { (void)fmt; }
"""

EFI = r"""
#define BLOCK_BUFFER_SIZE 4096
static uint8_t block_buffer[BLOCK_BUFFER_SIZE], written[BLOCK_BUFFER_SIZE];
static unsigned writes, flushes, reads;
static bool reject_flush, bad_read, missing_info, no_inventory, busy;
static const efi_guid bio_guid=EFI_BLOCK_IO_GUID, info_guid=EFI_PARTITION_INFO_GUID, path_guid=EFI_DEVICE_PATH_GUID;
enum { UNIT, USERDATA, VAR, NVRAM, COUNT };
static efi_block_media media[COUNT];
static efi_block_io bios[COUNT];
static efi_partition_info info[COUNT];
static efi_handle handles[COUNT];
static uint8_t paths[COUNT][14];
static efi_status locate(int type, const efi_guid *guid, void *key, uint64_t *count, efi_handle **buf) {
    assert(type == ByProtocol && !key);
    bool parts=guid->a == info_guid.a;
    if (parts && no_inventory) return EFI_ERROR_BIT;
    assert(parts || guid->a == bio_guid.a);
    *count=COUNT-parts; *buf=handles+parts;
    return 0;
}
static efi_status protocol(efi_handle h, const efi_guid *guid, void **out) {
    ptrdiff_t i=(efi_block_io *)h-bios;
    assert(i>=0 && i<COUNT);
    if (guid->a==bio_guid.a) *out=&bios[i];
    else if (guid->a==info_guid.a) {
        if (i==NVRAM && missing_info) return EFI_ERROR_BIT;
        *out=&info[i];
    } else {
        assert(guid->a==path_guid.a);
        *out=paths[i];
    }
    return 0;
}
static efi_boot_services services={.locate_handle_buffer=locate,.handle_protocol=protocol};
static efi_boot_services *BS=&services;
static efi_status put(efi_block_io *bio,uint32_t id,uint64_t lba,uint64_t size,void *p) {
    assert(bio==&bios[VAR] && id==VAR && !lba && size==sizeof(written));
    ++writes; memcpy(written,p,size); return 0;
}
static efi_status get(efi_block_io *bio,uint32_t id,uint64_t lba,uint64_t size,void *p) {
    assert(bio==&bios[VAR] && id==VAR && !lba && size==sizeof(written));
    ++reads; memcpy(p,written,size); ((uint8_t *)p)[6]^=bad_read; return 0;
}
static efi_status flush(efi_block_io *bio) {
    assert(bio==&bios[VAR]); ++flushes; return reject_flush ? EFI_ERROR_BIT : 0;
}
static void init(void) {
    const char *names[COUNT]={"","userdata","darwin_var","darwin_nvram"};
    const uint64_t blocks[COUNT]={268435456,10000000,33554432,8192};
    uint64_t start=1000;
    memset(info,0,sizeof(info));
    for (unsigned i=0; i<COUNT; ++i) {
        media[i]=(efi_block_media){.media_id=i,.present=1,.logical=i!=UNIT,.block_size=4096,
            .last_block=blocks[i]-1,.write_caching=1};
        bios[i]=(efi_block_io){.media=&media[i],.read_blocks=get,.write_blocks=put,.flush_blocks=flush};
        handles[i]=&bios[i];
        info[i].type=2; info[i].start_lba=start; info[i].end_lba=start+blocks[i]-1;
        if (i) start+=blocks[i];
        for (unsigned j=0; names[i][j]; ++j) info[i].name[j]=(char16)names[i][j];
        const uint8_t dp[14]={3,0x19,6,0,0,0,4,1,4,0,0x7f,0xff,4,0};
        memcpy(paths[i],dp,sizeof(dp));
        if (!i) memcpy(paths[i]+6,dp+10,4);
    }
    writes=flushes=reads=0;
    reject_flush=bad_read=missing_info=no_inventory=busy=false;
    memset(block_buffer,0x55,sizeof(block_buffer));
}
static int hc_requested, hc_known, hc_refused_reads, hc_log_skips;
static uint8_t hc_area[4];
enum { HC_PA=1, HC_UCD_OFFSET, HC_UCD_SIZE, HC_SLOTS, HC_UTRLDBR, HC_UTMRLDBR, HC_HCE };
static uint32_t hc_uefi_lo, hc_uefi_hi;
static bool hc_list_is_uefis(void) { return !busy; }
static int hc_rd(int n) { (void)n; assert(false); return 0; }
static void block_io2_probe(efi_handle h, efi_block_io *b) { (void)h; (void)b; assert(false); }
static void block_tables(void) {}
static void clean_dcache(uint64_t a, uint64_t b) { assert(b>a); }
#define flush_dcache clean_dcache
#define READ_SYSREG(r) 1u
static uint32_t ufs_crc32(const uint8_t *p,uint64_t n) {
    /* The loader uses an ARM intrinsic. This host test only needs equality. */
    uint32_t sum=0;
    while (n--) sum+=*p++;
    return sum;
}
"""

CHECK = r"""
static int64_t request(unsigned op) {
    block_shared.ask.part=VAR-1;
    block_shared.ask.op=op;
    block_shared.ask.count=1;
    block_shared.ask.request++;
    block_poll();
    assert(block_shared.answer.answered==block_shared.ask.request);
    return block_shared.answer.status;
}
static bool allowed(unsigned index) {
    return annibale_ufs_verify_writable_part(block_shared.part,block_shared.parts,index-1);
}
int main(void) {
    init(); block_start();
    assert(block_enabled && block_darwin_var_part==VAR-1 && block_darwin_nvram_part==NVRAM-1);
    assert(allowed(VAR) && allowed(NVRAM));
    assert(!request(BLOCK_OP_WRITE) && writes==1 && flushes==1 && reads==1);
    assert(!request(BLOCK_OP_READ) && reads==2);
    assert(request(7)!=0 && writes==1 && reads==2);
    reject_flush=true;
    assert(request(BLOCK_OP_WRITE)!=0 && writes==2 && reads==2);
    reject_flush=false; bad_read=true;
    assert(request(BLOCK_OP_WRITE)!=0 && writes==3 && reads==3);
    busy=true; assert(request(BLOCK_OP_WRITE)!=0 && writes==3);
    no_inventory=true; block_start();
    assert(!block_enabled && block_darwin_var_part==-1 && block_darwin_nvram_part==-1);

    /* Uncached media need not provide a flush callback. */
    init(); media[VAR].write_caching=0; bios[VAR].flush_blocks=NULL; block_start();
    assert(!request(BLOCK_OP_WRITE) && writes==1 && !flushes && reads==1);

    unsigned failures=0;
    for (int fault=0;fault<11;fault++) {
        init();
        switch (fault) {
        case 0: media[UNIT].read_only=1; break;
        case 1: media[VAR].read_only=1; break;
        case 2: missing_info=true; break;
        case 3: info[VAR].end_lba--; break;
        case 4: info[USERDATA].end_lba+=200; break;
        case 5: bios[VAR].flush_blocks=NULL; break;
        case 6: bios[VAR].write_blocks=NULL; break;
        case 7: bios[VAR].read_blocks=NULL; break;
        case 8: media[VAR].present=0; break;
        case 9: media[UNIT].present=0; break;
        case 10: paths[VAR][5]=3; break;
        }
        block_start();
        if (allowed(VAR) || block_darwin_var_part>=0) {
            fprintf(stderr,"unexpected write approval, fixture %d\n",fault);
            failures++;
            continue;
        }
        assert(request(BLOCK_OP_WRITE)!=0 && !writes);
    }
    /* A callback or media geometry may be lost after enumeration. */
    if (failures) return 1;
    for (int fault=0;fault<7;fault++) {
        init(); block_start();
        switch (fault) {
        case 0: bios[VAR].write_blocks=NULL; break;
        case 1: bios[VAR].read_blocks=NULL; break;
        case 2: bios[VAR].flush_blocks=NULL; break;
        case 3: media[VAR].block_size=512; break;
        case 4: media[VAR].last_block--; break;
        case 5: media[VAR].present=0; break;
        case 6: media[VAR].media_id++; break;
        }
        assert(request(BLOCK_OP_WRITE)!=0 && !writes && !reads);
        if (fault==1 || fault>=3) assert(request(BLOCK_OP_READ)!=0 && !reads);
    }
    puts("PASS: RAM-only EFI inventory, media, late callback loss, controller, flush, readback");
    return 0;
}
"""


def function(text, name):
    pos = text.index("\n" + name + "(")
    return text[text.rindex("\n", 0, pos) + 1:text.index("\n}\n", pos) + 3]


def main():
    loader = (LOADER / "loader_03_ufs_block_watch.inc").read_text()
    survey = (LOADER / "loader_02_platform_cpu_ufs_survey.inc").read_text()
    code = PRE + loader[loader.index("#define BLOCK_MAGIC"):loader.index("/*\n * The UFS host controller,")]
    code += EFI + function(survey, "ufs_name")
    code += loader[loader.index("static bool\nblock_write_ready("):loader.index("/*\n * Whether the storage")]
    code += function(loader, "block_poll").replace('__asm__ volatile ("dmb sy");', '(void)0;') + CHECK
    with tempfile.TemporaryDirectory(prefix="loader-mailbox-") as td:
        source, exe = Path(td)/"test.c", Path(td)/"test"
        source.write_text(code)
        cc = shlex.split(os.environ.get("CC", "clang"))
        subprocess.run([*cc, "-I", str(LOADER), "-std=c11", "-Wall", "-Wextra", "-Werror",
                        "-fsanitize=address,undefined", "-fno-sanitize-recover=all", str(source),
                        "-o", str(exe)], check=True)
        subprocess.run([str(exe)], cwd=td, check=True, timeout=10)


if __name__ == "__main__":
    main()

