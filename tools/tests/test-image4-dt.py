#!/usr/bin/env python3
"""Verify libimage4 /chosen DeviceTree properties in xnuloader and GenericARMPE.

1. Compiles the production /chosen block of xnuloader/loader_05_layout_run_kernel.inc with the
   production Apple DT writer and parses the output with xnuloader/mkidentity.py: verifies
   crypto-hash-method ("sha2-384\\0"), chip-epoch (1), security-domain (1),
   mix-n-match-prevention-status (1), and child node manifest-properties.
2. Compiles the production publishImage4Properties() of GenericARMPE.cpp with host IOKit stubs:
   verifies missing properties are published as OSData with exact byte lengths and child
   /chosen/manifest-properties is attached with balanced refcounts, while loader-provided values
   and nodes are never overwritten.
3. Enforces the < 1200 line limit on both modified files.
"""
import importlib.util
from pathlib import Path
import struct
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
LOADER = ROOT / "xnuloader"
PE_PATH = ROOT / "xnu/files/iokit/Kernel/GenericARMPE.cpp"
LAYOUT_PATH = LOADER / "loader_05_layout_run_kernel.inc"
BASE_PATH = LOADER / "loader_01_base_log_dt.inc"

spec = importlib.util.spec_from_file_location("mkidentity", LOADER / "mkidentity.py")
mk = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mk)


def extract_c_function(text, name):
    start = text.index("\n" + name + "(")
    start = text.rfind("\nstatic ", 0, start) + 1
    begin = text.index("{", start)
    depth = 1
    pos = begin + 1
    while depth:
        depth += (text[pos] == "{") - (text[pos] == "}")
        pos += 1
    return text[start:pos] + "\n"


def check_line_counts():
    for p in (LAYOUT_PATH, PE_PATH):
        lines = len(p.read_text().splitlines())
        assert lines < 1200, f"{p.name} has {lines} lines (must be < 1200)"


def check_loader_chosen(directory):
    base = BASE_PATH.read_text()
    layout = LAYOUT_PATH.read_text()
    a = layout.index('\tdt_begin(&w, "chosen");')
    b = layout.index('\t/*\n\t * What iBoot\'s device tree tells the kernel')
    dt_writer_def = base[base.index("struct dt_writer {"):base.index("};", base.index("struct dt_writer {")) + 3]
    funcs = "".join(
        extract_c_function(base, n)
        for n in ("str_len", "dt_prop", "dt_prop_str", "dt_prop_u32", "dt_prop_u64", "dt_begin", "dt_end")
    )
    source = (
        "#include <stdint.h>\n"
        "#include <stdio.h>\n"
        "#include <string.h>\n"
        "#define PANIC_LOG_SIZE 0x4000u\n"
        "#define NVRAM_BANK_SIZE 0x2000u\n"
        "struct plat_s { int psci_hvc; uint32_t timeout_scale; };\n"
        "struct id_s { uint32_t chip_id, board_id; };\n"
        "struct annibale_usb_handoff_dt { uint32_t magic; };\n"
        "static int usb_handed_off;\n"
        "static void usb_handoff_fill_dt(struct annibale_usb_handoff_dt *d) { d->magic = 0; }\n"
        "static uint64_t firmware_epoch(void) { return 1700000000ULL; }\n"
        "static uint32_t nvram_load(uint8_t *img, uint32_t *banks) { memset(img, 0, NVRAM_BANK_SIZE); *banks = 4; return 0; }\n"
        + dt_writer_def + "\n" + funcs
        + "static uint8_t buf[1 << 16];\n"
        + "int main(void) {\n"
        + "\tuint8_t seed[64] = { 1 };\n"
        + "\tuint64_t phys_base = 0x80000000ULL, win_size = 0x100000000ULL;\n"
        + "\tuint64_t rd_pa = 0x90000000ULL, rd_size = 0x100000ULL, rd1_pa = 0, rd1_size = 0;\n"
        + "\tint more_cores = 1;\n"
        + "\tstruct plat_s plat_v = { 0, 2 }, *plat = &plat_v;\n"
        + "\tstruct id_s id_v = { 0x8150, 0x08 }, *id = &id_v;\n"
        + "\tstruct dt_writer w = { buf, buf, { 0 }, 0 };\n"
        + '\tdt_begin(&w, "device-tree");\n'
        + layout[a:b]
        + "\tdt_end(&w);\n"
        + "\tfwrite(buf, 1, (size_t)(w.cur - buf), stdout);\n"
        + "\treturn 0;\n"
        + "}\n"
    )
    c_path = Path(directory) / "loader_chosen.c"
    bin_path = Path(directory) / "loader_chosen"
    c_path.write_text(source)
    subprocess.run(
        ["cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function", str(c_path), "-o", str(bin_path)],
        check=True,
    )
    run = subprocess.run([str(bin_path)], capture_output=True, check=True)
    root, end = mk.parse(run.stdout)
    assert end == len(run.stdout), f"DT bytes trailing: {end} != {len(run.stdout)}"
    chosen = {mk.name_of(c): c for c in root[1]}["chosen"]
    props = dict(chosen[0])
    assert props["crypto-hash-method"] == b"sha2-384\x00", props.get("crypto-hash-method")
    assert props["chip-epoch"] == struct.pack("<I", 1), props.get("chip-epoch")
    assert props["security-domain"] == struct.pack("<I", 1), props.get("security-domain")
    assert props["mix-n-match-prevention-status"] == struct.pack("<I", 1), props.get("mix-n-match-prevention-status")
    children = {mk.name_of(c): c for c in chosen[1]}
    assert "memory-map" in children, "memory-map missing"
    assert "manifest-properties" in children, "manifest-properties missing"
    mp_props = dict(children["manifest-properties"][0])
    assert mp_props == {"name": b"manifest-properties\x00"}, mp_props


def check_generic_arm_pe(directory):
    pe_text = PE_PATH.read_text()
    fn = extract_c_function(pe_text, "publishImage4Properties")
    source = r'''
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <map>
#include <string>
#include <vector>

struct IORegistryPlane {};
static const IORegistryPlane gIODTPlaneObj;
static const IORegistryPlane * const gIODTPlane = &gIODTPlaneObj;

static int gLiveObjects = 0;

class OSObject {
public:
    int refs = 1;
    OSObject() { gLiveObjects++; }
    virtual ~OSObject() { gLiveObjects--; }
    void retain() { refs++; }
    void release() {
        assert(refs > 0);
        if (--refs == 0) delete this;
    }
};

#define OSSafeReleaseNULL(inst) do { if (inst) { (inst)->release(); (inst) = nullptr; } } while (0)

class OSData : public OSObject {
public:
    std::vector<uint8_t> bytes;
    static OSData * withBytes(const void * src, unsigned int len) {
        OSData * d = new OSData();
        d->bytes.assign(static_cast<const uint8_t *>(src), static_cast<const uint8_t *>(src) + len);
        return d;
    }
    unsigned int getLength() const { return static_cast<unsigned int>(bytes.size()); }
    const void * getBytesNoCopy() const { return bytes.data(); }
};

class IORegistryEntry;
static std::map<std::string, IORegistryEntry *> gRegistry;

class IORegistryEntry : public OSObject {
public:
    std::string dtName;
    std::string defaultName;
    IORegistryEntry * dtParent = nullptr;
    std::map<std::string, OSObject *> props;
    ~IORegistryEntry() override {
        for (auto & kv : props) kv.second->release();
    }
    bool init() { return true; }
    void setName(const char * n, const IORegistryPlane * plane) {
        assert(plane == gIODTPlane);
        dtName = n;
    }
    void setName(const char * n) { defaultName = n; }
    OSObject * getProperty(const char * key) const {
        auto it = props.find(key);
        return it == props.end() ? nullptr : it->second;
    }
    bool setProperty(const char * key, OSObject * val) {
        auto it = props.find(key);
        if (it != props.end()) it->second->release();
        val->retain();
        props[key] = val;
        return true;
    }
    bool attachToParent(IORegistryEntry * parent, const IORegistryPlane * plane) {
        assert(plane == gIODTPlane && parent != nullptr);
        dtParent = parent;
        retain();
        gRegistry["/chosen/" + dtName] = this;
        return true;
    }
    static IORegistryEntry * fromPath(const char * path, const IORegistryPlane * plane) {
        assert(plane == gIODTPlane);
        auto it = gRegistry.find(path);
        if (it == gRegistry.end()) return nullptr;
        it->second->retain();
        return it->second;
    }
};
''' + fn + r'''
static void clearRegistry() {
    for (auto & kv : gRegistry) kv.second->release();
    gRegistry.clear();
}

static void assertDataProp(IORegistryEntry * e, const char * key, const void * want, size_t len) {
    OSData * d = dynamic_cast<OSData *>(e->getProperty(key));
    assert(d != nullptr);
    assert(d->getLength() == len);
    assert(memcmp(d->getBytesNoCopy(), want, len) == 0);
}

int main() {
    // Case C: no /chosen
    publishImage4Properties();
    assert(gLiveObjects == 0);

    // Case A: resident loader without libimage4 properties or manifest-properties
    IORegistryEntry * chosen = new IORegistryEntry();
    gRegistry["/chosen"] = chosen;
    publishImage4Properties();
    const char hash[] = "sha2-384";
    uint32_t one = 1;
    assertDataProp(chosen, "crypto-hash-method", hash, sizeof(hash));
    assertDataProp(chosen, "chip-epoch", &one, sizeof(one));
    assertDataProp(chosen, "security-domain", &one, sizeof(one));
    assertDataProp(chosen, "mix-n-match-prevention-status", &one, sizeof(one));
    auto it = gRegistry.find("/chosen/manifest-properties");
    assert(it != gRegistry.end());
    IORegistryEntry * mp = it->second;
    assert(mp->dtParent == chosen);
    assert(mp->dtName == "manifest-properties" && mp->defaultName == "manifest-properties");
    const char mpName[] = "manifest-properties";
    assertDataProp(mp, "name", mpName, sizeof(mpName));
    clearRegistry();
    assert(gLiveObjects == 0);

    // Case B: loader already provided custom values and manifest-properties
    chosen = new IORegistryEntry();
    gRegistry["/chosen"] = chosen;
    const char altHash[] = "sha1";
    uint32_t two = 2;
    OSData * dHash = OSData::withBytes(altHash, sizeof(altHash));
    OSData * dEpoch = OSData::withBytes(&two, sizeof(two));
    chosen->setProperty("crypto-hash-method", dHash); dHash->release();
    chosen->setProperty("chip-epoch", dEpoch); dEpoch->release();
    IORegistryEntry * existingMp = new IORegistryEntry();
    existingMp->dtName = "manifest-properties";
    gRegistry["/chosen/manifest-properties"] = existingMp;
    publishImage4Properties();
    assertDataProp(chosen, "crypto-hash-method", altHash, sizeof(altHash));
    assertDataProp(chosen, "chip-epoch", &two, sizeof(two));
    assertDataProp(chosen, "security-domain", &one, sizeof(one));
    assertDataProp(chosen, "mix-n-match-prevention-status", &one, sizeof(one));
    assert(gRegistry["/chosen/manifest-properties"] == existingMp);
    clearRegistry();
    assert(gLiveObjects == 0);
    return 0;
}
'''
    cpp_path = Path(directory) / "pe_image4.cpp"
    bin_path = Path(directory) / "pe_image4"
    cpp_path.write_text(source)
    subprocess.run(
        ["clang++", "-std=c++17", "-Wall", "-Wextra", "-Werror", str(cpp_path), "-o", str(bin_path)],
        check=True,
    )
    subprocess.run([str(bin_path)], check=True)


def main():
    check_line_counts()
    with tempfile.TemporaryDirectory(prefix="image4-dt-") as directory:
        check_loader_chosen(directory)
        check_generic_arm_pe(directory)
    print("image4 dt: loader /chosen and GenericARMPE publishImage4Properties checks passed")


if __name__ == "__main__":
    main()
