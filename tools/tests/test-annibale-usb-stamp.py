#!/usr/bin/env python3
"""Host tests for S8 K1 AnnibaleUsbStamp.h, annibale_usb_reserve.s, and AnnibaleUsbInit.cpp.

1. Compiles AnnibaleUsbStamp.h in C11 with ASan+UBSan and tests every validation guard.
2. Assembles osfmk/arm64/annibale_usb_reserve.s for arm64 and verifies all 4 file-backed
   S_REGULAR 16 KiB-aligned sections (96+352+64+32 = 544 KiB) and 8 exported symbols.
3. Compiles AnnibaleUsbInit.cpp with mock XNU headers under -Wall -Wextra -Werror
   -Wshorten-64-to-32 -Wimplicit-int-conversion, verifies ZERO __mod_init_func entries
   in the Mach-O object file, and runs an end-to-end mock registration scenario.
"""
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
IOKIT = ROOT / "xnu/files/iokit/Kernel"
ASM = ROOT / "xnu/files/osfmk/arm64/annibale_usb_reserve.s"


STAMP_C_TEST = r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "AnnibaleUsbStamp.h"

static uint8_t ro_sec[ANNIBALE_USB_RO_CAP];
static uint8_t const_sec[ANNIBALE_USB_CONST_CAP];

static const uint64_t RO_VA    = 0xfffffff007100000ULL;
static const uint64_t TEXT_VA  = 0xfffffff007800000ULL;
static const uint64_t CONST_VA = 0xfffffff007300000ULL;
static const uint64_t DATA_VA  = 0xfffffff007f00000ULL;

static void write_u64(uint8_t *p, uint64_t v) { memcpy(p, &v, sizeof(v)); }
static void write_u32(uint8_t *p, uint32_t v) { memcpy(p, &v, sizeof(v)); }
static void write_u16(uint8_t *p, uint16_t v) { memcpy(p, &v, sizeof(v)); }

static void build_valid(struct annibale_usb_stamp *st) {
    memset(ro_sec, 0, sizeof(ro_sec));
    memset(const_sec, 0, sizeof(const_sec));
    memset(st, 0, sizeof(*st));

    const char *xml = "<array><dict><key>IOClass</key><string>AppleUSBDeviceMux</string></dict></array>";
    uint32_t xml_off = 0x2000;
    uint32_t xml_len = (uint32_t)strlen(xml);
    memcpy(ro_sec + xml_off, xml, xml_len + 1);

    st->magic = ANNIBALE_USB_STAMP_MAGIC;
    st->version = ANNIBALE_USB_STAMP_VERSION;
    st->stamp_size = sizeof(*st);
    strcpy(st->ios_build, "23G90");
    st->ro_base_va = RO_VA;
    st->text_base_va = TEXT_VA;
    st->const_base_va = CONST_VA;
    st->data_base_va = DATA_VA;
    st->ro_used = xml_off + xml_len + 1;
    st->text_used = 0x4000;
    st->const_used = 0x4000;
    st->data_used = 0x1000;
    st->xml_off = xml_off;
    st->xml_len = xml_len;

    const uint32_t mi[4] = {1, 2, 1, 1};
    const uint32_t kt[4] = {2, 1, 1, 1};
    const uint32_t kv[4] = {1, 1, 1, 0};
    uint32_t cur = 0x100;
    for (uint32_t k = 0; k < 4; k++) {
        st->mod_init_off[k] = cur;
        st->mod_init_cnt[k] = mi[k];
        for (uint32_t i = 0; i < mi[k]; i++) {
            write_u64(const_sec + cur + i * 8, TEXT_VA + 0x100 + (k * 16 + i) * 4);
        }
        cur += mi[k] * 8;
        cur = (cur + 7) & ~7u;

        st->kalloc_type_off[k] = cur;
        st->kalloc_type_cnt[k] = kt[k];
        for (uint32_t i = 0; i < kt[k]; i++) {
            write_u32(const_sec + cur + i * ANNIBALE_USB_KT_VIEW_SIZE + 0x28, 0x61u);
        }
        cur += kt[k] * ANNIBALE_USB_KT_VIEW_SIZE;

        st->kalloc_var_off[k] = cur;
        st->kalloc_var_cnt[k] = kv[k];
        for (uint32_t i = 0; i < kv[k]; i++) {
            write_u16(const_sec + cur + i * ANNIBALE_USB_KV_VIEW_SIZE + 0x00, ANNIBALE_USB_KV_VERSION_1);
            write_u32(const_sec + cur + i * ANNIBALE_USB_KV_VIEW_SIZE + 0x48, 0xe4u);
        }
        cur += kv[k] * ANNIBALE_USB_KV_VIEW_SIZE;
    }
    st->mod_init_count = 5;
    st->kalloc_type_count = 5;
    st->kalloc_var_count = 3;
    st->kext_count = 4;
    st->xdci_vtable_off = 0x80;
    st->expected_controller_sz = 0x430;
    st->expected_xdci_sz = 0x2638;
    st->expected_personalities = 1;
    st->header_crc32 = annibale_usb_crc32(st, offsetof(struct annibale_usb_stamp, header_crc32));
}

static void reseal(struct annibale_usb_stamp *st) {
    st->header_crc32 = annibale_usb_crc32(st, offsetof(struct annibale_usb_stamp, header_crc32));
}

int main(void) {
    struct annibale_usb_stamp st;
    const char *err = NULL;

    /* Uninjected zero memory is cleanly rejected. */
    memset(&st, 0, sizeof(st));
    assert(!annibale_usb_validate_stamp(&st, RO_VA, TEXT_VA, CONST_VA, DATA_VA, ro_sec, const_sec, &err));
    assert(err != NULL && strstr(err, "magic") != NULL);

    /* Valid stamp passes. */
    build_valid(&st);
    assert(annibale_usb_validate_stamp(&st, RO_VA, TEXT_VA, CONST_VA, DATA_VA, ro_sec, const_sec, &err));
    assert(err == NULL);

    /* CRC tamper fails. */
    st.ro_used += 1;
    assert(!annibale_usb_validate_stamp(&st, RO_VA, TEXT_VA, CONST_VA, DATA_VA, ro_sec, const_sec, &err));
    assert(strstr(err, "CRC") != NULL);

    /* Runtime VA / slide mismatch fails. */
    build_valid(&st);
    assert(!annibale_usb_validate_stamp(&st, RO_VA + 0x4000, TEXT_VA, CONST_VA, DATA_VA, ro_sec, const_sec, &err));
    assert(strstr(err, "VA") != NULL);

    /* Capacity overflow fails. */
    build_valid(&st);
    st.text_used = ANNIBALE_USB_TEXT_CAP + 4;
    reseal(&st);
    assert(!annibale_usb_validate_stamp(&st, RO_VA, TEXT_VA, CONST_VA, DATA_VA, ro_sec, const_sec, &err));

    /* Forbidden key in XML fails. */
    build_valid(&st);
    const char *bad_xml = "<array><dict><key>CFBundleIdentifier</key><string>x</string></dict></array>";
    memcpy(ro_sec + st.xml_off, bad_xml, strlen(bad_xml) + 1);
    st.xml_len = (uint32_t)strlen(bad_xml);
    st.ro_used = st.xml_off + st.xml_len + 1;
    reseal(&st);
    assert(!annibale_usb_validate_stamp(&st, RO_VA, TEXT_VA, CONST_VA, DATA_VA, ro_sec, const_sec, &err));
    assert(strstr(err, "forbidden") != NULL);

    /* Missing NUL terminator on XML fails. */
    build_valid(&st);
    ro_sec[st.xml_off + st.xml_len] = 'X';
    assert(!annibale_usb_validate_stamp(&st, RO_VA, TEXT_VA, CONST_VA, DATA_VA, ro_sec, const_sec, &err));

    /* mod_init_func outside __usb_text or unaligned fails. */
    build_valid(&st);
    write_u64(const_sec + st.mod_init_off[0], TEXT_VA + st.text_used);
    assert(!annibale_usb_validate_stamp(&st, RO_VA, TEXT_VA, CONST_VA, DATA_VA, ro_sec, const_sec, &err));
    build_valid(&st);
    write_u64(const_sec + st.mod_init_off[0], TEXT_VA + 2);
    assert(!annibale_usb_validate_stamp(&st, RO_VA, TEXT_VA, CONST_VA, DATA_VA, ro_sec, const_sec, &err));

    /* Dirty kalloc_type_view (zv_zone != 0 or KT_PROCESSED set) fails. */
    build_valid(&st);
    write_u64(const_sec + st.kalloc_type_off[0], 0xdeadbeefULL);
    assert(!annibale_usb_validate_stamp(&st, RO_VA, TEXT_VA, CONST_VA, DATA_VA, ro_sec, const_sec, &err));
    build_valid(&st);
    write_u32(const_sec + st.kalloc_type_off[1] + 0x28, 0x8061u);
    assert(!annibale_usb_validate_stamp(&st, RO_VA, TEXT_VA, CONST_VA, DATA_VA, ro_sec, const_sec, &err));

    /* Dirty kalloc_type_var_view (kt_heap_start != 0 or wrong version) fails. */
    build_valid(&st);
    write_u16(const_sec + st.kalloc_var_off[0] + 0x20, 7u);
    assert(!annibale_usb_validate_stamp(&st, RO_VA, TEXT_VA, CONST_VA, DATA_VA, ro_sec, const_sec, &err));
    build_valid(&st);
    write_u16(const_sec + st.kalloc_var_off[2] + 0x00, 2u);
    assert(!annibale_usb_validate_stamp(&st, RO_VA, TEXT_VA, CONST_VA, DATA_VA, ro_sec, const_sec, &err));

    puts("AnnibaleUsbStamp.h C11 ASan/UBSan checks: passed");
    return 0;
}
"""


def test_stamp_c():
    with tempfile.TemporaryDirectory(prefix="usb-stamp-c-") as td:
        cfile = Path(td) / "test.c"
        exe = Path(td) / "test"
        cfile.write_text(STAMP_C_TEST)
        subprocess.run(
            ["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-Wshorten-64-to-32",
             "-Wimplicit-int-conversion", "-fsanitize=address,undefined",
             "-I", str(IOKIT), str(cfile), "-o", str(exe)],
            check=True,
        )
        subprocess.run([str(exe)], check=True)


def test_reserve_asm():
    sys.path.insert(0, str(ROOT / "tools"))
    from usb_macho import MachOImage, S_REGULAR, SECTION_TYPE_MASK

    with tempfile.TemporaryDirectory(prefix="usb-reserve-asm-") as td:
        obj = Path(td) / "reserve.o"
        subprocess.run(["clang", "-arch", "arm64", "-c", str(ASM), "-o", str(obj)], check=True)
        img = MachOImage(obj.read_bytes())
        expected = {
            ("__TEXT", "__usb_ro"): 0x18000,
            ("__TEXT_EXEC", "__usb_text"): 0x58000,
            ("__DATA_CONST", "__usb_const"): 0x10000,
            ("__DATA", "__usb_data"): 0x08000,
        }
        seen = {}
        for seg, sec, addr, sz, off, align, flags in img.root["sects"]:
            if (seg, sec) in expected:
                assert sz == expected[(seg, sec)], (seg, sec, hex(sz))
                assert align == 14, (seg, sec, align)
                assert (flags & SECTION_TYPE_MASK) == S_REGULAR, (seg, sec, hex(flags))
                assert off > 0 and off + sz <= len(img.data), (seg, sec, off, sz)
                seen[(seg, sec)] = sz
        assert seen == expected, seen
        ext_syms, _ = img.external_symbols()
        for name in (
            "_annibale_usb_ro_start", "_annibale_usb_ro_end",
            "_annibale_usb_text_start", "_annibale_usb_text_end",
            "_annibale_usb_const_start", "_annibale_usb_const_end",
            "_annibale_usb_data_start", "_annibale_usb_data_end",
        ):
            assert name in ext_syms, f"missing symbol {name}"
        print("annibale_usb_reserve.s arm64 Mach-O layout checks: passed")


def test_init_cpp_zero_ctors_and_flow():
    """Compile AnnibaleUsbInit.cpp with mock XNU headers, verify 0 __mod_init_func entries, and test runtime flow."""
    with tempfile.TemporaryDirectory(prefix="usb-init-cpp-") as td:
        root = Path(td)
        inc = root / "inc"
        for sub in ("kern", "mach", "pexpert", "IOKit", "libkern/c++"):
            (inc / sub).mkdir(parents=True)

        (inc / "kern/thread_call.h").write_text(
            "#pragma once\n"
            "typedef void *thread_call_param_t;\n"
            "typedef void (*thread_call_func_t)(thread_call_param_t, thread_call_param_t);\n"
            "typedef struct mock_tc { thread_call_func_t fn; thread_call_param_t p0; } *thread_call_t;\n"
            "thread_call_t thread_call_allocate(thread_call_func_t fn, thread_call_param_t p0);\n"
            "int thread_call_enter(thread_call_t call);\n"
        )
        (inc / "mach/kmod.h").write_text("#pragma once\ntypedef struct { const char *name; } kmod_info_t;\n")
        (inc / "pexpert/pexpert.h").write_text(
            "#pragma once\n"
            "#include <stdbool.h>\n"
            "bool PE_parse_boot_argn(const char *arg, void *ptr, int max_len);\n"
        )
        (inc / "IOKit/IOLib.h").write_text(
            "#pragma once\n"
            "#include <stdarg.h>\n"
            "extern \"C\" void IOLog(const char *fmt, ...);\n"
        )
        (inc / "libkern/c++/OSString.h").write_text(
            "#pragma once\n"
            "class OSObject { public: virtual ~OSObject() {} virtual void release() const {} };\n"
            "#define OSSafeReleaseNULL(x) do { if (x) { (x)->release(); (x) = nullptr; } } while (0)\n"
            "class OSString : public OSObject { public: const char *getCStringNoCopy() const { return \"err\"; } };\n"
        )
        (inc / "libkern/c++/OSSymbol.h").write_text(
            "#pragma once\n"
            "#include <libkern/c++/OSString.h>\n"
            "class OSSymbol : public OSObject {\n"
            "public:\n"
            "    const char *str;\n"
            "    static const OSSymbol *withCString(const char *s);\n"
            "};\n"
        )
        (inc / "libkern/c++/OSArray.h").write_text(
            "#pragma once\n"
            "#include <libkern/c++/OSString.h>\n"
            "class OSArray : public OSObject {\n"
            "public:\n"
            "    unsigned int count;\n"
            "    unsigned int getCount() const { return count; }\n"
            "};\n"
            "#define OSDynamicCast(type, inst) ((type *)(inst))\n"
        )
        (inc / "libkern/c++/OSMetaClass.h").write_text(
            "#pragma once\n"
            "#include <libkern/c++/OSSymbol.h>\n"
            "typedef int OSReturn;\n"
            "#define kOSReturnSuccess 0\n"
            "class OSMetaClass {\n"
            "public:\n"
            "    unsigned int sz;\n"
            "    unsigned int getClassSize() const { return sz; }\n"
            "    static void *preModLoad(const char *name);\n"
            "    static bool checkModLoad(void *h);\n"
            "    static OSReturn postModLoad(void *h);\n"
            "    static const OSMetaClass *getMetaClassWithName(const OSSymbol *sym);\n"
            "};\n"
        )
        (inc / "libkern/c++/OSUnserialize.h").write_text(
            "#pragma once\n"
            "#include <stddef.h>\n"
            "#include <libkern/c++/OSString.h>\n"
            "OSObject *OSUnserializeXML(const char *buf, size_t len, OSString **err);\n"
        )
        (inc / "IOKit/IOCatalogue.h").write_text(
            "#pragma once\n"
            "#include <libkern/c++/OSArray.h>\n"
            "class IOCatalogue { public: bool addDrivers(OSArray *a, bool match); };\n"
            "extern IOCatalogue *gIOCatalogue;\n"
        )

        obj = root / "AnnibaleUsbInit.o"
        subprocess.run(
            ["clang++", "-arch", "arm64", "-std=c++17", "-DANNIBALE_USB_INIT_HOST_TEST",
             "-Wall", "-Wextra", "-Werror",
             "-Wshorten-64-to-32", "-Wimplicit-int-conversion", "-fno-exceptions", "-fno-rtti",
             "-I", str(inc), "-I", str(IOKIT), "-c", str(IOKIT / "AnnibaleUsbInit.cpp"), "-o", str(obj)],
            check=True,
        )
        # Verify ZERO __mod_init_func sections exist in AnnibaleUsbInit.o!
        sys.path.insert(0, str(ROOT / "tools"))
        from usb_macho import MachOImage
        oimg = MachOImage(obj.read_bytes())
        init_sects = [s for s in oimg.root["sects"] if s[1] == "__mod_init_func"]
        assert not init_sects, f"AnnibaleUsbInit.cpp MUST emit zero __mod_init_func entries, got {init_sects}"

        # Now link with a host harness exercising both fail-closed and full happy-path registration.
        driver = root / "driver.cpp"
        driver.write_text(r"""
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>
extern "C" {
#include <kern/thread_call.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
}
#include <IOKit/IOCatalogue.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSUnserialize.h>
#include "AnnibaleUsbStamp.h"

extern "C" {
uint8_t annibale_usb_ro_start[ANNIBALE_USB_RO_CAP];
extern const uint8_t annibale_usb_ro_end[] __asm__("_annibale_usb_ro_end");
extern const uint8_t annibale_usb_text_start[] __asm__("_annibale_usb_text_start");
extern const uint8_t annibale_usb_text_end[] __asm__("_annibale_usb_text_end");
uint8_t annibale_usb_const_start[ANNIBALE_USB_CONST_CAP];
extern const uint8_t annibale_usb_const_end[] __asm__("_annibale_usb_const_end");
uint8_t annibale_usb_data_start[ANNIBALE_USB_DATA_CAP];
extern uint8_t annibale_usb_data_end[] __asm__("_annibale_usb_data_end");
void AnnibaleUsbScheduleInit(void);
void fake_ctor_trampoline(void);
kmod_info_t g_kernel_kmod_info = { "__kernel__" };
void IOLog(const char *fmt, ...) { (void)fmt; }
}

__asm__(
    ".section __TEXT,__text,regular,pure_instructions\n"
    ".p2align 14\n"
    ".globl _annibale_usb_text_start\n"
    "_annibale_usb_text_start:\n"
    "b _fake_ctor_trampoline\n"
    ".space 0x58000 - 4, 0\n"
    ".globl _annibale_usb_text_end\n"
    "_annibale_usb_text_end:\n"
    ".globl _annibale_usb_ro_end\n.set _annibale_usb_ro_end, _annibale_usb_ro_start + 0x18000\n"
    ".globl _annibale_usb_const_end\n.set _annibale_usb_const_end, _annibale_usb_const_start + 0x10000\n"
    ".globl _annibale_usb_data_end\n.set _annibale_usb_data_end, _annibale_usb_data_start + 0x08000\n"
);

static uint32_t mock_boot_enable = 0;
static int mock_pre_calls = 0, mock_post_calls = 0, mock_add_calls = 0;
static int mock_ctor_order = 0, mock_xml_calls = 0;
static size_t mock_xml_last_len = 0;
static struct mock_tc mock_call;
static IOCatalogue mock_cat;
IOCatalogue *gIOCatalogue = &mock_cat;
static OSArray mock_arr;
static OSMetaClass mc_ctrl = { 0x430 }, mc_xdci = { 0x2638 }, mc_other = { 0x100 };

static void write_u64(uint8_t *p, uint64_t v) { memcpy(p, &v, sizeof(v)); }
static void write_u32(uint8_t *p, uint32_t v) { memcpy(p, &v, sizeof(v)); }
static void write_u16(uint8_t *p, uint16_t v) { memcpy(p, &v, sizeof(v)); }

extern "C" bool PE_parse_boot_argn(const char *arg, void *ptr, int max_len) {
    if (strcmp(arg, "annibale_usb") == 0 && max_len == 4) {
        memcpy(ptr, &mock_boot_enable, 4);
        return true;
    }
    return false;
}
extern "C" thread_call_t thread_call_allocate(thread_call_func_t fn, thread_call_param_t p0) {
    mock_call.fn = fn; mock_call.p0 = p0; return &mock_call;
}
extern "C" int thread_call_enter(thread_call_t call) {
    call->fn(call->p0, nullptr);
    return 0;
}
const OSSymbol *OSSymbol::withCString(const char *s) {
    static OSSymbol sym; sym.str = s; return &sym;
}
void *OSMetaClass::preModLoad(const char *name) {
    assert(strcmp(name, "__kernel__") == 0);
    mock_pre_calls++;
    return (void *)0x1234;
}
bool OSMetaClass::checkModLoad(void *h) { assert(h == (void *)0x1234); return true; }
OSReturn OSMetaClass::postModLoad(void *h) { assert(h == (void *)0x1234); mock_post_calls++; return 0; }
const OSMetaClass *OSMetaClass::getMetaClassWithName(const OSSymbol *sym) {
    if (strcmp(sym->str, "IOUSBDeviceController") == 0) return &mc_ctrl;
    if (strcmp(sym->str, "AppleUSBXDCI") == 0) return &mc_xdci;
    return &mc_other;
}
OSObject *OSUnserializeXML(const char *buf, size_t len, OSString **err) {
    mock_xml_calls++;
    mock_xml_last_len = len;
    if (err) *err = nullptr;
    /* Mirror XNU 12377 libkern/c++/OSUnserializeXML.y:1449-1461 contract. */
    if (buf == nullptr || len < 4 || buf[len - 1] != '\0') {
        return nullptr;
    }
    assert(strstr(buf, "<array>") != nullptr);
    mock_arr.count = 6;
    return &mock_arr;
}
bool IOCatalogue::addDrivers(OSArray *a, bool match) {
    assert(a == &mock_arr && match);
    mock_add_calls++;
    return true;
}

extern "C" void fake_ctor_trampoline(void) { mock_ctor_order++; }

static void init_stamp_base(struct annibale_usb_stamp *st, const char *xml) {
    memset(annibale_usb_ro_start, 0, sizeof(annibale_usb_ro_start));
    memset(annibale_usb_const_start, 0, sizeof(annibale_usb_const_start));
    memcpy(annibale_usb_ro_start + 0x2000, xml, strlen(xml) + 1);
    st->magic = ANNIBALE_USB_STAMP_MAGIC;
    st->version = ANNIBALE_USB_STAMP_VERSION;
    st->stamp_size = sizeof(*st);
    strcpy(st->ios_build, "23G90");
    st->ro_base_va = (uint64_t)(uintptr_t)annibale_usb_ro_start;
    st->text_base_va = (uint64_t)(uintptr_t)annibale_usb_text_start;
    st->const_base_va = (uint64_t)(uintptr_t)annibale_usb_const_start;
    st->data_base_va = (uint64_t)(uintptr_t)annibale_usb_data_start;
    st->ro_used = 0x2000 + (uint32_t)strlen(xml) + 1;
    st->text_used = 0x4000;
    st->const_used = 0x4000;
    st->data_used = 0x1000;
    st->xml_off = 0x2000;
    st->xml_len = (uint32_t)strlen(xml);
    st->kext_count = 4;
    st->xdci_vtable_off = 0x80;
    st->expected_controller_sz = 0x430;
    st->expected_xdci_sz = 0x2638;
    st->expected_personalities = 6;
}

static void run_child(void (*fn)(void)) {
    fflush(stdout);
    pid_t pid = fork();
    assert(pid >= 0);
    if (pid == 0) {
        fn();
        _exit(0);
    }
    int status = 0;
    assert(waitpid(pid, &status, 0) == pid);
    assert(WIFEXITED(status) && WEXITSTATUS(status) == 0);
}

static void test_fail_closed(void) {
    /* Case 1: boot-arg annibale_usb=0 does nothing. */
    mock_boot_enable = 0;
    AnnibaleUsbScheduleInit();
    assert(mock_pre_calls == 0 && mock_add_calls == 0);

    /* Case 2: boot-arg=1 with mod_init_count=0 fails closed before preModLoad. */
    struct annibale_usb_stamp *st = (struct annibale_usb_stamp *)(void *)annibale_usb_ro_start;
    init_stamp_base(st, "<array><dict/></array>");
    st->mod_init_count = 0;
    st->header_crc32 = annibale_usb_crc32(st, offsetof(struct annibale_usb_stamp, header_crc32));

    mock_boot_enable = 1;
    AnnibaleUsbScheduleInit();
    assert(mock_pre_calls == 0 && mock_post_calls == 0 && mock_add_calls == 0);
    /* Second call is ignored by one-shot atomic latch. */
    AnnibaleUsbScheduleInit();
    assert(mock_pre_calls == 0);
}

static void test_happy_path(void) {
    const char *xml = "<array><dict><key>IOClass</key><string>AppleUSBDeviceMux</string></dict></array>";
    struct annibale_usb_stamp *st = (struct annibale_usb_stamp *)(void *)annibale_usb_ro_start;
    init_stamp_base(st, xml);

    /* Wire 1 executable ctor pointing at _annibale_usb_text_start -> fake_ctor_trampoline. */
    st->mod_init_off[0] = 0x100;
    st->mod_init_cnt[0] = 1;
    write_u64(annibale_usb_const_start + 0x100, (uint64_t)(uintptr_t)annibale_usb_text_start);
    st->kalloc_type_off[0] = 0x200;
    st->kalloc_type_cnt[0] = 1;
    write_u32(annibale_usb_const_start + 0x200 + 0x28, 0x61u);
    st->kalloc_var_off[0] = 0x300;
    st->kalloc_var_cnt[0] = 1;
    write_u16(annibale_usb_const_start + 0x300 + 0x00, ANNIBALE_USB_KV_VERSION_1);
    write_u32(annibale_usb_const_start + 0x300 + 0x48, 0xe4u);
    st->mod_init_count = 1;
    st->kalloc_type_count = 1;
    st->kalloc_var_count = 1;
    st->header_crc32 = annibale_usb_crc32(st, offsetof(struct annibale_usb_stamp, header_crc32));

    /* Verify mock OSUnserializeXML rejects missing trailing NUL byte (matching XNU 12377). */
    OSString *err = nullptr;
    assert(OSUnserializeXML(xml, strlen(xml), &err) == nullptr);
    mock_xml_calls = 0;

    mock_boot_enable = 1;
    AnnibaleUsbScheduleInit();
    assert(mock_pre_calls == 1);
    assert(mock_ctor_order == 1);
    assert(mock_post_calls == 1);
    assert(mock_xml_calls == 1);
    assert(mock_xml_last_len == strlen(xml) + 1);
    assert(mock_add_calls == 1);
}

int main(void) {
    run_child(test_fail_closed);
    run_child(test_happy_path);
    puts("AnnibaleUsbInit.cpp zero-ctor, fail-closed, and full happy-path host checks: passed");
    return 0;
}
""")
        exe = root / "driver"
        subprocess.run(
            ["clang++", "-arch", "arm64", "-std=c++17", "-Wall", "-Wextra", "-Werror",
             "-fno-exceptions", "-fno-rtti", "-I", str(inc), "-I", str(IOKIT),
             str(obj), str(driver), "-o", str(exe)],
            check=True,
        )
        subprocess.run([str(exe)], check=True)


def main():
    test_stamp_c()
    test_reserve_asm()
    test_init_cpp_zero_ctors_and_flow()


if __name__ == "__main__":
    main()
