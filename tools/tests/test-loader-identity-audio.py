#!/usr/bin/env python3
"""The iPhone's audio identity in the loader's device tree and GenericARMPE (/product/audio).

1. mkidentity.py --audio on synthetic device trees: the header gains PREFIXidentity_audio with
   acoustic-id and, when present, supports-barge-in, byte for byte as the tree has them (ignoring
   unrelated audio properties such as supports-audio-mix or supports-concurrent-hp-lp-mics);
   without --audio nothing changes; a tree without /product/audio, with an acoustic-id that is not
   four bytes, or with a supports-barge-in that is not four bytes stops the script.
2. The committed identity_v57.h carries acoustic-id 8023 and supports-barge-in 1 (the AID8023
   tunings of iOS 26 for iPhone18,3). When the firmware's tree is on this machine
   (out/ipsw/v57/26/DeviceTree.v57ap.bin) the header is made again from it with the documented
   flags and must come out identical.
3. The production /product block of xnuloader/loader_05_layout_run_kernel.inc, compiled with the
   production device-tree writer and identity table under ASan+UBSan: for v57 /product has an
   audio node holding name, acoustic-id and supports-barge-in only and the log says
   "product/audio: acoustic-id 8023", for d22 no audio node and no such line; haptics stays where
   it was.
4. The production publishAudioProperties() of xnu/files/iokit/Kernel/GenericARMPE.cpp, compiled
   with host IOKit stubs under ASan+UBSan: populates supports-barge-in = <u32 1> when
   /product/audio has acoustic-id == 8023 and lacks supports-barge-in (idempotently, with balanced
   refcounts), preserves loader-provided supports-barge-in values, and leaves absent or non-8023
   nodes untouched.
Usage: python3 tools/tests/test-loader-identity-audio.py"""
import importlib.util
from pathlib import Path
import re
import struct
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
LOADER = ROOT / "xnuloader"
PE_PATH = ROOT / "xnu/files/iokit/Kernel/GenericARMPE.cpp"
spec = importlib.util.spec_from_file_location("mkidentity", LOADER / "mkidentity.py")
mk = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mk)
fails = []


def ck(cond, name):
    if not cond:
        fails.append(name)


def node(props, children=()):
    """A flattened Apple device tree node, the layout mkidentity.parse reads."""
    out = struct.pack("<II", len(props), len(children))
    for name, value in props:
        out += name.encode().ljust(32, b"\0") + struct.pack("<I", len(value)) + value + b"\0" * (-len(value) % 4)
    return out + b"".join(children)


def tree(audio):
    product_children = [node([("name", b"haptics\0"), ("closed-loop", b"\1\0\0\0")]),
                        node([("name", b"camera\0"), ("flash", b"\1\0\0\0")])]
    if audio is not None:
        product_children.append(node([("name", b"audio\0"), ("AAPL,phandle", b"\x72\1\0\0")] + audio))
    product = node([("name", b"product\0"), ("product-name", b"Test\0")], product_children)
    buttons = node([("name", b"buttons\0"), ("home-button-type", b"\2\0\0\0")])
    return node([("name", b"device-tree\0"), ("model", b"iPhone99,9\0")], [product, buttons])


def mkidentity(directory, blob, *flags):
    path = Path(directory) / "dt.bin"
    path.write_bytes(blob)
    return subprocess.run([sys.executable, str(LOADER / "mkidentity.py"), "--prefix", "t_", *flags, str(path)],
                          capture_output=True, text=True)


def table(header, label):
    """The properties and data bytes of one emitted table, or None."""
    m = re.search(r"static const struct identity_prop %s\[\] = \{\n(.*?)\};\nstatic const unsigned char "
                  r"%s_data\[\] = \{\n(.*?)\};" % (label, label), header, re.S)
    if not m:
        return None
    props = re.findall(r'\{ "([^"]+)", (\d+), (\d+) \}', m.group(1))
    data = bytes(int(x, 16) for x in re.findall(r"0x([0-9a-f]{2})", m.group(2)))
    return [(n, data[int(o):int(o) + int(l)]) for n, o, l in props]


def check_mkidentity(directory):
    audio = [("acoustic-id", struct.pack("<I", 8023)), ("supports-barge-in", b"\1\0\0\0"),
             ("supports-audio-mix", b"\1\0\0\0"), ("supports-concurrent-hp-lp-mics", b"\1\0\0\0"),
             ("mic-trim-gains-0", b"syscfg/MiGH\0")]
    r = mkidentity(directory, tree(audio), "--buttons", "--audio")
    ck(r.returncode == 0, "mkidentity_audio_runs\n" + r.stderr)
    ck(table(r.stdout, "t_identity_audio") == [
        ("acoustic-id", b"\x57\x1f\0\0"),
        ("supports-barge-in", b"\1\0\0\0"),
    ], "mkidentity_audio_acoustic_and_barge_in")
    ck(table(r.stdout, "t_identity_haptics") == [("closed-loop", b"\1\0\0\0")], "mkidentity_haptics_unchanged")
    audio_only_aid = [("acoustic-id", struct.pack("<I", 8023)), ("supports-audio-mix", b"\1\0\0\0")]
    r_aid = mkidentity(directory, tree(audio_only_aid), "--buttons", "--audio")
    ck(r_aid.returncode == 0 and table(r_aid.stdout, "t_identity_audio") == [("acoustic-id", b"\x57\x1f\0\0")],
       "mkidentity_audio_without_barge_in")
    plain = mkidentity(directory, tree(audio), "--buttons")
    ck(plain.returncode == 0 and "identity_audio" not in plain.stdout, "mkidentity_no_audio_without_flag")
    ck(r.stdout.startswith(plain.stdout), "mkidentity_audio_appends_only")
    for tag, bad, msg in (
        ("missing", None, "acoustic-id"),
        ("short_aid", [("acoustic-id", b"\x57\x1f")], "acoustic-id"),
        ("short_barge", [("acoustic-id", struct.pack("<I", 8023)), ("supports-barge-in", b"\1\0")], "supports-barge-in"),
        ("long_barge", [("acoustic-id", struct.pack("<I", 8023)), ("supports-barge-in", b"\1\0\0\0\0")], "supports-barge-in"),
    ):
        r = mkidentity(directory, tree(bad), "--audio")
        ck(r.returncode != 0 and msg in r.stderr and "identity_audio" not in r.stdout,
           "mkidentity_rejects_" + tag)


def check_header():
    header = (LOADER / "identity_v57.h").read_text()
    ck(table(header, "v57_identity_audio") == [
        ("acoustic-id", struct.pack("<I", 8023)),
        ("supports-barge-in", struct.pack("<I", 1)),
    ], "v57_header_acoustic_id_8023_and_barge_in")
    ck(table(LOADER.joinpath("identity.h").read_text(), "identity_audio") is None, "d22_header_has_no_audio")
    firmware = ROOT / "out/ipsw/v57/26/DeviceTree.v57ap.bin"
    if firmware.is_file():
        r = subprocess.run([sys.executable, str(LOADER / "mkidentity.py"), "--prefix", "v57_", "--buttons", "--audio",
                            str(firmware)], capture_output=True, text=True)
        ck(r.returncode == 0 and r.stdout == header, "v57_header_regenerates_from_firmware")
        print("identity_v57.h made again from the firmware's device tree: " + ("same" if r.stdout == header else "DIFFERENT"))
    else:
        print("no out/ipsw/v57/26/DeviceTree.v57ap.bin here: the regeneration check is left out")


def function(text, name):
    start = text.index("\n" + name + "(")
    start = text.rfind("\nstatic ", 0, start) + 1
    begin = text.index("{", start)
    depth = 1
    pos = begin + 1
    while depth:
        depth += (text[pos] == "{") - (text[pos] == "}")
        pos += 1
    return text[start:pos] + "\n"


def check_device_tree(directory):
    base = (LOADER / "loader_01_base_log_dt.inc").read_text()
    layout = (LOADER / "loader_05_layout_run_kernel.inc").read_text()
    a = layout.index("\t/* the product: screen class")
    b = layout.index("\t/* MobileGestalt reads the home-button type")
    identity = base[base.index("struct identity_table {"):base.index("static void\ndt_identity(")]
    source = ("#include <stdint.h>\n#include <stdio.h>\n#include <string.h>\n"
              "static char said[64];\n"
              "static void print(const char *f, const char *name, uint64_t v) { snprintf(said, sizeof(said), f, name, (unsigned)v); }\n"
              + base[base.index("struct dt_writer {"):base.index("};", base.index("struct dt_writer {")) + 3]
              + "\n" + "".join(function(base, n) for n in ("str_len", "str_eq", "dt_prop", "dt_prop_str", "dt_prop_u32"))
              + (LOADER / "identity.h").read_text() + (LOADER / "identity_v57.h").read_text()
              + "static int gamut_p3;\nstatic int front_cam_rotation_isp = 0;\n" + identity
              + "".join(function(base, n) for n in ("dt_identity", "dt_identity_one", "dt_begin", "dt_end"))
              + "static uint8_t buf[1 << 16];\n"
              "int main(int argc, char **argv)\n{\n"
              "\tconst struct identity *id = &identities[argv[1][0] - '0'];\n"
              "\tint torch_requested = 1, camera_requested = 0;\n"
              "\tstruct dt_writer w = { buf, buf, { 0 }, 0 };\n"
              "\tdt_begin(&w, \"device-tree\");\n" + layout[a:b] + "\tdt_end(&w);\n"
              "\tfwrite(buf, 1, (size_t)(w.cur - buf), stdout);\n\tfputs(said, stderr);\n\t(void)argc;\n\treturn 0;\n}\n")
    c, binary = Path(directory) / "dt.c", Path(directory) / "dt"
    c.write_text(source)
    r = subprocess.run(["cc", "-std=gnu11", "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
                        "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                        str(c), "-o", str(binary)], capture_output=True, text=True)
    if r.returncode != 0:
        fails.append("dt_compile\n" + r.stderr)
        return
    for index, name in enumerate(("d22", "v57")):
        run = subprocess.run([str(binary), str(index)], capture_output=True, check=True)
        blob = run.stdout
        ck(run.stderr == (b"product/audio: acoustic-id 8023\n" if name == "v57" else b""), name + "_dt_log_line")
        root, end = mk.parse(blob)
        ck(end == len(blob), name + "_dt_consumed_whole")
        product = {mk.name_of(c): c for c in root[1]}.get("product")
        children = {mk.name_of(c): c for c in product[1]} if product else {}
        ck("haptics" in children and "camera" in children, name + "_dt_haptics_camera_kept")
        if name == "v57":
            props = children.get("audio", ([], []))[0]
            ck(props == [
                ("name", b"audio\0"),
                ("acoustic-id", struct.pack("<I", 8023)),
                ("supports-barge-in", struct.pack("<I", 1)),
            ], "v57_dt_audio_acoustic_id_and_barge_in")
        else:
            ck("audio" not in children, "d22_dt_no_audio")


def check_generic_arm_pe(directory):
    pe_text = PE_PATH.read_text()
    ck("publishAudioProperties();" in pe_text, "pe_calls_publishAudioProperties")
    for p in (PE_PATH, LOADER / "mkidentity.py", LOADER / "identity_v57.h", LOADER / "loader_05_layout_run_kernel.inc"):
        ck(len(p.read_text().splitlines()) <= 1200, f"line_limit_{p.name}")
    fn = function(pe_text, "publishAudioProperties")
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
#define OSDynamicCast(type, inst) dynamic_cast<type *>(inst)

class OSData : public OSObject {
public:
    std::vector<uint8_t> bytes;
    static OSData * withBytes(const void * src, unsigned int len) {
        OSData * d = new OSData();
        d->bytes.assign(static_cast<const uint8_t *>(src), static_cast<const uint8_t *>(src) + len);
        return d;
    }
    unsigned int getLength() const { return static_cast<unsigned int>(bytes.size()); }
    const void * getBytesNoCopy() const { return bytes.empty() ? nullptr : bytes.data(); }
};

class IORegistryEntry;
static std::map<std::string, IORegistryEntry *> gNodes;

class IORegistryEntry : public OSObject {
public:
    std::map<std::string, OSObject *> props;
    ~IORegistryEntry() override {
        for (auto & kv : props) {
            kv.second->release();
        }
    }
    static IORegistryEntry * fromPath(const char * path, const IORegistryPlane * plane) {
        assert(plane == gIODTPlane);
        auto it = gNodes.find(path);
        if (it == gNodes.end()) return nullptr;
        it->second->retain();
        return it->second;
    }
    OSObject * getProperty(const char * key) const {
        auto it = props.find(key);
        return it == props.end() ? nullptr : it->second;
    }
    bool setProperty(const char * key, OSObject * val) {
        val->retain();
        auto it = props.find(key);
        if (it != props.end()) it->second->release();
        props[key] = val;
        return true;
    }
};

static uint32_t read_u32(OSObject * obj) {
    OSData * d = dynamic_cast<OSData *>(obj);
    assert(d != nullptr && d->getLength() == 4);
    uint32_t v = 0;
    memcpy(&v, d->getBytesNoCopy(), sizeof(v));
    return v;
}

''' + fn + r'''
int main() {
    /* 1. Missing /product/audio: safe no-op. */
    publishAudioProperties();
    assert(gLiveObjects == 0);

    /* 2. acoustic-id = 8023 without supports-barge-in: populates <u32 1>, idempotent. */
    IORegistryEntry * audio = new IORegistryEntry();
    gNodes["/product/audio"] = audio;
    uint32_t aid = 8023;
    OSData * aid_data = OSData::withBytes(&aid, sizeof(aid));
    audio->setProperty("acoustic-id", aid_data);
    aid_data->release();
    publishAudioProperties();
    assert(read_u32(audio->getProperty("supports-barge-in")) == 1);
    int refs_after_first = audio->getProperty("supports-barge-in")->refs;
    publishAudioProperties();
    assert(read_u32(audio->getProperty("supports-barge-in")) == 1);
    assert(audio->getProperty("supports-barge-in")->refs == refs_after_first);
    gNodes.clear();
    audio->release();
    assert(gLiveObjects == 0);

    /* 3. Loader-provided supports-barge-in (0) is preserved without overwriting. */
    audio = new IORegistryEntry();
    gNodes["/product/audio"] = audio;
    aid_data = OSData::withBytes(&aid, sizeof(aid));
    audio->setProperty("acoustic-id", aid_data);
    aid_data->release();
    uint32_t zero = 0;
    OSData * zero_data = OSData::withBytes(&zero, sizeof(zero));
    audio->setProperty("supports-barge-in", zero_data);
    zero_data->release();
    publishAudioProperties();
    assert(read_u32(audio->getProperty("supports-barge-in")) == 0);
    gNodes.clear();
    audio->release();
    assert(gLiveObjects == 0);

    /* 4. Non-8023, short, or missing acoustic-id: supports-barge-in stays absent. */
    for (int mode = 0; mode < 3; mode++) {
        audio = new IORegistryEntry();
        gNodes["/product/audio"] = audio;
        if (mode == 0) {
            uint32_t other = 8022;
            OSData * d = OSData::withBytes(&other, sizeof(other));
            audio->setProperty("acoustic-id", d);
            d->release();
        } else if (mode == 1) {
            uint16_t short_aid = 8023;
            OSData * d = OSData::withBytes(&short_aid, sizeof(short_aid));
            audio->setProperty("acoustic-id", d);
            d->release();
        }
        publishAudioProperties();
        assert(audio->getProperty("supports-barge-in") == nullptr);
        gNodes.clear();
        audio->release();
        assert(gLiveObjects == 0);
    }
    return 0;
}
'''
    cpp, binary = Path(directory) / "pe_audio.cpp", Path(directory) / "pe_audio"
    cpp.write_text(source)
    r = subprocess.run(["c++", "-std=c++17", "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
                        "-Wall", "-Wextra", "-Werror", str(cpp), "-o", str(binary)],
                       capture_output=True, text=True)
    if r.returncode != 0:
        fails.append("pe_audio_compile\n" + r.stderr)
        return
    run = subprocess.run([str(binary)], capture_output=True, text=True)
    ck(run.returncode == 0, "pe_audio_run\n" + run.stderr)


def main():
    with tempfile.TemporaryDirectory(prefix="loader-identity-audio-") as directory:
        check_mkidentity(directory)
        check_header()
        check_device_tree(directory)
        check_generic_arm_pe(directory)
    if fails:
        print("\n".join("FAIL " + f for f in fails))
        sys.exit(1)
    print("identity audio: mkidentity, header, device tree and GenericARMPE checks passed")


if __name__ == "__main__":
    main()
