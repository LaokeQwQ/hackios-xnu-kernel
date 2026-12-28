#!/usr/bin/env python3
"""Host ASan+UBSan tests for MiniAKSWrapStats.h (S23 Phase 0B 0x0a/0x0b counters)."""
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
INC_DIR = ROOT / "xnu/files/iokit/Kernel"

HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "MiniAKSWrapStats.h"

int
main(void)
{
    MiniAKSWrapStats st;
    memset(&st, 0, sizeof(st));

    char buf[1536];
    size_t len = mini_aks_wrap_stats_format(&st, buf, sizeof(buf));
    assert(len > 0u && len < sizeof(buf));
    assert(strcmp(buf,
        "wrap=0/0 unwrap=0/0 create_bag=0 non_sys=0 non_32b=0 non_secd=0 "
        "hi_cls=0 miss_sc=0 desc=0 cls_mask=0x0 ovf=0 buckets=0") == 0);

    /* 1. Standard securityd 32-byte wrap (0x0a) and 40-byte unwrap (0x0b) deduplicate cleanly. */
    mini_aks_wrap_stats_record(&st, MINI_AKS_WRAP_OP_WRAP, "securityd", true, 0, true, 6u, 32u, false, true);
    mini_aks_wrap_stats_record(&st, MINI_AKS_WRAP_OP_WRAP, "securityd", true, 0, true, 6u, 32u, false, true);
    mini_aks_wrap_stats_record(&st, MINI_AKS_WRAP_OP_WRAP, "securityd", true, 0, true, 6u, 32u, false, false);
    mini_aks_wrap_stats_record(&st, MINI_AKS_WRAP_OP_UNWRAP, "securityd", true, 0, true, 7u, 40u, false, true);
    assert(st.wrap_ok == 2u && st.wrap_err == 1u);
    assert(st.unwrap_ok == 1u && st.unwrap_err == 0u);
    assert(st.non_sys_handle_calls == 0u);
    assert(st.non_32b_key_calls == 0u);
    assert(st.non_securityd_calls == 0u);
    assert(st.high_class_calls == 0u);
    assert(st.missing_scalar_calls == 0u);
    assert(st.desc_calls == 0u);
    assert(st.class_mask == ((1u << 6u) | (1u << 7u)));
    assert(st.bucket_count == 2u);
    assert(st.buckets[0].ok_calls == 2u && st.buckets[0].err_calls == 1u);
    assert(st.buckets[1].ok_calls == 1u && st.buckets[1].err_calls == 0u);

    /* 2. Metadata class+0x20 retry, non-system handle, non-32B length, non-securityd, descriptor, create_bag. */
    mini_aks_wrap_stats_record_create_bag(&st);
    mini_aks_wrap_stats_record(&st, MINI_AKS_WRAP_OP_UNWRAP, "securityd", true, 0, true, 0x26u, 40u, false, true);
    mini_aks_wrap_stats_record(&st, MINI_AKS_WRAP_OP_WRAP, "keybag\nd test\x01", true, 2, true, 12u, 16u, true, false);
    mini_aks_wrap_stats_record(&st, MINI_AKS_WRAP_OP_UNWRAP, NULL, false, 0, false, 0u, 8u, false, false);
    mini_aks_wrap_stats_record(&st, MINI_AKS_WRAP_OP_WRAP, "", true, 0, true, 8u, 32u, false, true);

    assert(st.create_bag_calls == 1u);
    assert(st.high_class_calls == 1u);
    assert(st.non_sys_handle_calls == 2u); /* handle=2 + missing handle */
    assert(st.non_32b_key_calls == 2u);    /* wrap 16B + unwrap 8B */
    assert(st.non_securityd_calls == 3u);  /* keybag_d_test_, ?, ? */
    assert(st.missing_scalar_calls == 1u);
    assert(st.desc_calls == 1u);
    assert(st.bucket_count == 6u);
    assert(strcmp(st.buckets[3].proc, "keybag_d_test_") == 0);
    assert(st.buckets[3].used_desc == 1u);
    assert(strcmp(st.buckets[4].proc, "?") == 0);
    assert(st.buckets[4].handle == MINI_AKS_WRAP_NO_HANDLE);
    assert(st.buckets[4].key_class == MINI_AKS_WRAP_NO_CLASS);

    len = mini_aks_wrap_stats_format(&st, buf, sizeof(buf));
    assert(len > 0u && len < sizeof(buf));
    assert(strstr(buf, "wrap=3/2 unwrap=2/1 create_bag=1 non_sys=2 non_32b=2 non_secd=3 hi_cls=1 miss_sc=1 desc=1") != NULL);
    assert(strstr(buf, "\n0:w securityd h=0 c=6 l=32 ok=2 err=1") != NULL);
    assert(strstr(buf, "\n2:u securityd h=0 c=38 l=40 ok=1 err=0") != NULL);
    assert(strstr(buf, "\n3:w keybag_d_test_ h=2 c=12 l=16 d=1 ok=0 err=1") != NULL);

    /* 3. Saturation beyond MINI_AKS_WRAP_STATS_SLOTS counts overflow without OOB writes. */
    for (uint32_t i = 0u; i < 40u; i++) {
        char pname[32];
        snprintf(pname, sizeof(pname), "very-long-caller-process-name-%u", (unsigned)i);
        mini_aks_wrap_stats_record(&st, MINI_AKS_WRAP_OP_WRAP, pname, true, (int32_t)i, true, 6u, 32u, false, true);
    }
    assert(st.bucket_count == MINI_AKS_WRAP_STATS_SLOTS);
    assert(st.overflow_calls == 40u - (MINI_AKS_WRAP_STATS_SLOTS - 6u));

    /* 4. Format truncation safety across small buffer capacities (checked under ASan). */
    static const size_t caps[] = { 1u, 2u, 8u, 32u, 96u, 160u, 300u, 1536u };
    for (size_t i = 0; i < sizeof(caps) / sizeof(caps[0]); i++) {
        size_t cap = caps[i];
        char *small = (char *)malloc(cap);
        assert(small != NULL);
        memset(small, 0xaa, cap);
        size_t out_len = mini_aks_wrap_stats_format(&st, small, cap);
        assert(out_len < cap);
        assert(small[out_len] == '\0');
        assert(strlen(small) == out_len);
        free(small);
    }
    assert(mini_aks_wrap_stats_format(&st, NULL, 16u) == 0u);
    assert(mini_aks_wrap_stats_format(&st, buf, 0u) == 0u);
    assert(mini_aks_wrap_stats_format(NULL, buf, sizeof(buf)) == 0u && buf[0] == '\0');

    puts("MiniAKSWrapStats ASan+UBSan checks passed");
    return 0;
}
"""


def main() -> None:
    with tempfile.TemporaryDirectory() as tmp:
        # Verify both C11 and C++17 compilation (header is included by C++ MiniAppleKeyStore.cpp).
        for ext, compiler, std in [
            (".c", os.environ.get("CC", "cc"), "-std=c11"),
            (".cpp", os.environ.get("CXX", "c++"), "-std=c++17"),
        ]:
            src = Path(tmp) / f"test_aks_wrap_stats{ext}"
            exe = Path(tmp) / f"test_aks_wrap_stats_{ext.lstrip('.')}"
            src.write_text(HARNESS)
            subprocess.run([
                compiler, std, "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
                "-Wall", "-Wextra", "-Werror",
                f"-I{INC_DIR}", str(src), "-o", str(exe),
            ], check=True)
            subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    main()
