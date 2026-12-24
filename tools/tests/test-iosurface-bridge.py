#!/usr/bin/env python3
"""Exercise production bridge and values methods with native CF serialization and host object adapters."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / "xnu/files/iokit/Kernel/MiniIOSurface.cpp"
VALUES = SOURCE.with_name("MiniIOSurfaceValues.inc")

PREFIX = r'''
#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOCFSerialize.h>
#include <IOKit/IOCFUnserialize.h>
#include <assert.h>
#include <errno.h>
#include <stdint.h>
#include <string.h>
#include <atomic>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>
#include "MiniIOSurfaceABI.h"
using IOReturn = int;
constexpr IOReturn kIOReturnSuccess=0, kIOReturnBadArgument=-1, kIOReturnUnsupported=-2,
    kIOReturnNotFound=-3, kIOReturnNoMemory=-4, kIOReturnNoSpace=-5;
static std::mutex lock;
static std::mutex *gSurfaceLock = &lock;
static thread_local bool locked;
static void IOLockLock(std::mutex *p) { assert(!locked); p->lock(); locked=true; }
static void IOLockUnlock(std::mutex *p) { assert(locked); locked=false; p->unlock(); }
static int copyout(const void *src, user_addr_t dst, size_t n) {
    assert(!locked);
    if (dst < 4096) return EFAULT;
    memcpy((void *)dst, src, n); return 0;
}
static std::atomic<int> live{0};
struct OSSerialize;
struct OSObject {
    OSObject() { ++live; }
    virtual ~OSObject() { --live; }
    virtual void release() { delete this; }
    virtual bool serialize(OSSerialize *) { return false; }
};
#define OSDynamicCast(type, value) dynamic_cast<type *>(value)
#define OSSafeReleaseNULL(value) do { if(value) (value)->release(); (value)=nullptr; } while(0)
#define IODelete(p, type, count) delete[] (p)
struct OSString : OSObject {
    std::string text;
    explicit OSString(CFStringRef value) {
        std::vector<char> out(CFStringGetMaximumSizeForEncoding(CFStringGetLength(value),kCFStringEncodingUTF8)+1);
        assert(CFStringGetCString(value,out.data(),out.size(),kCFStringEncodingUTF8)); text=out.data();
    }
};
struct OSSerialize : OSObject {
    std::vector<uint8_t> bytes;
    static OSSerialize *binaryWithCapacity(unsigned) { return new OSSerialize; }
    uint32_t getLength() const { return (uint32_t)bytes.size(); }
    const void *text() const { return bytes.data(); }
};
struct OSLeaf : OSObject {
    CFTypeRef cf;
    explicit OSLeaf(CFTypeRef value) : cf(CFRetain(value)) {}
    ~OSLeaf() override { CFRelease(cf); }
    bool serialize(OSSerialize *s) override {
        CFDataRef data = IOCFSerialize(cf, 1);
        if (!data) return false;
        const uint8_t *ptr = CFDataGetBytePtr(data);
        s->bytes.assign(ptr, ptr + CFDataGetLength(data));
        CFRelease(data);
        return true;
    }
};
struct OSArray : OSObject {
    std::vector<OSObject *> values;
    explicit OSArray(CFArrayRef value) {
        for(CFIndex i=0;i<CFArrayGetCount(value);++i) {
            CFTypeRef item=CFArrayGetValueAtIndex(value,i);
            values.push_back(CFGetTypeID(item)==CFStringGetTypeID() ?
                (OSObject *)new OSString((CFStringRef)item) : (OSObject *)new OSLeaf(item));
        }
    }
    ~OSArray() { for(auto p:values) p->release(); }
    unsigned getCount() { return values.size(); }
    OSObject *getObject(unsigned i) { return values.at(i); }
};
struct OSDictionary : OSObject {
    std::set<std::string> keys;
    OSLeaf dummy{kCFBooleanTrue};
    unsigned getCount() { assert(locked); return keys.size(); }
    OSDictionary *getObject(OSString *key) { assert(locked); return keys.count(key->text)?this:nullptr; }
    OSObject *getObject(const char *key) {
        assert(locked);
        return keys.count(key) ? &dummy : nullptr;
    }
    void setObject(OSString *key, OSObject *) { assert(locked); keys.insert(key->text); }
    void merge(OSDictionary *other) {
        assert(locked);
        for (const auto &k : other->keys) keys.insert(k);
    }
    void removeObject(OSString *key) { assert(locked); keys.erase(key->text); }
    void removeObject(const char *key) { assert(locked); keys.erase(key); }
    void flushCollection() { assert(locked); keys.clear(); }
    bool serialize(OSSerialize *s) override {
        assert(locked);
        CFMutableDictionaryRef dict = CFDictionaryCreateMutable(
            nullptr, (CFIndex)keys.size(), &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
        for (const auto &k : keys) {
            CFStringRef ks = CFStringCreateWithCString(nullptr, k.c_str(), kCFStringEncodingUTF8);
            CFDictionarySetValue(dict, ks, kCFBooleanTrue);
            CFRelease(ks);
        }
        CFDataRef data = IOCFSerialize(dict, 1);
        CFRelease(dict);
        if (!data) return false;
        const uint8_t *ptr = CFDataGetBytePtr(data);
        s->bytes.assign(ptr, ptr + CFDataGetLength(data));
        CFRelease(data);
        return true;
    }
};
static OSObject *unserialize(const uint8_t *in, size_t size) {
    CFTypeRef value=IOCFUnserializeWithSize((const char *)in,size,kCFAllocatorDefault,0,nullptr);
    if(!value) return nullptr;
    OSObject *out=CFGetTypeID(value)==CFArrayGetTypeID() ? (OSObject *)new OSArray((CFArrayRef)value) : new OSObject;
    CFRelease(value); return out;
}
struct IOMemoryDescriptor {
    std::vector<uint8_t> data;
    bool prepared = false;
    explicit IOMemoryDescriptor(size_t n) : data(n, 0) {}
    uint64_t getLength() const { return data.size(); }
    IOReturn prepare() { prepared = true; return kIOReturnSuccess; }
    void complete() { prepared = false; }
    void writeBytes(uint64_t off, const void *src, uint64_t len) {
        assert(prepared && off + len <= data.size());
        memcpy(data.data() + off, src, len);
    }
};
struct IOExternalMethodArguments {
    void *structureOutput = nullptr;
    uint32_t structureOutputSize = 0;
    IOMemoryDescriptor *structureOutputDescriptor = nullptr;
    uint32_t structureOutputDescriptorSize = 0;
};
struct minisurf_shared {
    uint8_t before[0x20]; uint32_t valuesSeed; uint32_t pad; uint32_t valuesSize; uint8_t after[0xc0-0x2c];
};
struct MiniIOSurface {
    minisurf_abi sharedABI=MINISURF_ABI26;
    minisurf_shared page={}; OSDictionary dictionary; OSDictionary *values=&dictionary;
    minisurf_shared *shared() { return &page; }
    void updateValuesState();
};
struct minisurf_client_ref { MiniIOSurface *surface; };
struct IOUserClient { void free() {} };
struct IOSurfaceRootUserClient : IOUserClient {
    minisurf_abi fABI=MINISURF_ABI26; OSArray *fCoreVideoBridgedKeys=nullptr;
    OSObject *fSharedEventMap=nullptr;
    minisurf_client_ref *fRefs=nullptr, ref; unsigned fRefCount=0,fRefCapacity=0;
    explicit IOSurfaceRootUserClient(MiniIOSurface *surface) : ref{surface} {}
    minisurf_client_ref *findRef(uint32_t sid,bool) { assert(locked); return sid==17?&ref:nullptr; }
    void closeSurfaceRefs() { assert(fRefCount == 0); }
    void dropEventListeners(uint64_t, bool) { OSSafeReleaseNULL(fSharedEventMap); }
    void free();
    IOReturn methodSetValue(IOExternalMethodArguments *, const uint8_t *, size_t);
    IOReturn methodRemoveValue(IOExternalMethodArguments *, const uint8_t *, size_t);
    IOReturn methodCopyValue(IOExternalMethodArguments *, const uint8_t *, size_t);
    IOReturn methodSetCoreVideoBridgedKeys(const uint8_t *, size_t);
    IOReturn trapRemoveCoreVideoBridgedValues(void *,void *,void *,void *,void *,void *);
    IOReturn trapRemoveBulkAttachments(void *,void *,void *,void *,void *,void *);
};
'''

MAIN = r'''
static std::vector<uint8_t> wire_raw(CFTypeRef object, size_t prefix) {
    CFDataRef data=IOCFSerialize(object,1); assert(data);
    std::vector<uint8_t> out(prefix+CFDataGetLength(data),0xa5);
    memcpy(out.data()+prefix,CFDataGetBytePtr(data),CFDataGetLength(data)); CFRelease(data); return out;
}
static std::vector<uint8_t> wire(CFTypeRef object) { return wire_raw(object, 12); }
static auto keys(std::initializer_list<CFTypeRef> list) -> std::vector<uint8_t> {
    std::vector<CFTypeRef> values(list); auto array=CFArrayCreate(nullptr,values.data(),values.size(),&kCFTypeArrayCallBacks);
    auto out=wire(array); CFRelease(array); return out;
}
static IOReturn set(IOSurfaceRootUserClient &c,const std::vector<uint8_t> &in) {
    return c.methodSetCoreVideoBridgedKeys(in.data(),in.size());
}
static IOReturn remove(IOSurfaceRootUserClient &c,uint32_t *seed,uint32_t sid=17) {
    return c.trapRemoveCoreVideoBridgedValues((void *)(uintptr_t)sid,seed,nullptr,nullptr,nullptr,nullptr);
}
static IOReturn bulk(IOSurfaceRootUserClient &c,uint64_t mask) {
    return c.trapRemoveBulkAttachments((void *)17,(void *)(uintptr_t)mask,nullptr,nullptr,nullptr,nullptr);
}
static std::vector<uint8_t> copy_key_req(uint32_t sid, const char *key, size_t hlen = 12, uint32_t flags = 0) {
    size_t klen = strlen(key) + 1;
    std::vector<uint8_t> req(hlen + klen, 0);
    memcpy(req.data(), &sid, sizeof(sid));
    if (hlen >= 12) {
        memcpy(req.data() + 8, &flags, sizeof(flags));
    }
    memcpy(req.data() + hlen, key, klen);
    return req;
}
static CFTypeRef copy_all_values_checked(IOSurfaceRootUserClient &c, const MiniIOSurface &surface, bool via_desc, size_t hlen = 12, uint32_t flags = 0) {
    auto req = copy_key_req(17, "", hlen, flags);
    IOExternalMethodArguments args;
    std::vector<uint8_t> out(surface.page.valuesSize, 0);
    IOMemoryDescriptor desc(surface.page.valuesSize);
    if (via_desc) {
        args.structureOutputDescriptor = &desc;
    } else {
        args.structureOutput = out.data();
        args.structureOutputSize = (uint32_t)out.size();
    }
    assert(c.methodCopyValue(&args, req.data(), req.size()) == kIOReturnSuccess);
    const uint8_t *buf = via_desc ? desc.data.data() : out.data();
    uint32_t got_size = via_desc ? args.structureOutputDescriptorSize : args.structureOutputSize;
    assert(got_size == surface.page.valuesSize && got_size > hlen);
    uint32_t got_seed = 0;
    memcpy(&got_seed, buf + 4, sizeof(got_seed));
    assert(got_seed == surface.page.valuesSeed);
    CFTypeRef obj = IOCFUnserializeWithSize((const char *)(buf + hlen), got_size - hlen, kCFAllocatorDefault, 0, nullptr);
    assert(obj != nullptr && CFGetTypeID(obj) == CFDictionaryGetTypeID());
    return obj;
}
int main() {
    {
    MiniIOSurface surface; auto &values=surface.dictionary.keys; auto &page=surface.page;
    IOSurfaceRootUserClient a(&surface),b(&surface);

    /* Fresh surface (ABI26 12-byte header): updateValuesState() must produce valuesSeed == 1 and
     * valuesSize == 12 + serialized_empty_dict_len, and methodCopyValue("", flags=1) must return
     * a valid serialized empty CFDictionaryRef at offset 12. */
    IOLockLock(gSurfaceLock);
    surface.updateValuesState();
    IOLockUnlock(gSurfaceLock);
    assert(page.valuesSeed == 1 && page.valuesSize > 12);
    for (bool via_desc : {false, true}) {
        CFTypeRef empty_dict = copy_all_values_checked(a, surface, via_desc, 12, 1);
        assert(CFDictionaryGetCount((CFDictionaryRef)empty_dict) == 0);
        CFRelease(empty_dict);
    }

    /* Missing single key returns 12-byte header only (no serialized object) under ABI26. */
    {
        auto req = copy_key_req(17, "missing", 12, 1);
        uint8_t out[64] = {};
        IOExternalMethodArguments args;
        args.structureOutput = out;
        args.structureOutputSize = sizeof(out);
        assert(a.methodCopyValue(&args, req.data(), req.size()) == kIOReturnSuccess);
        assert(args.structureOutputSize == 12);
    }

    /* Insufficient output buffer (12 bytes for header only) for empty dictionary returns kIOReturnNoSpace. */
    {
        auto req = copy_key_req(17, "", 12, 0);
        uint8_t small[12] = {};
        IOExternalMethodArguments args;
        args.structureOutput = small;
        args.structureOutputSize = sizeof(small);
        assert(a.methodCopyValue(&args, req.data(), req.size()) == kIOReturnNoSpace);
    }

    /* ABI26 SetValue / CopyValue / RemoveValue all use 12-byte header, and ABI16 retains 8-byte header. */
    {
        CFTypeRef pair_items[2] = { kCFBooleanTrue, CFSTR("TestKey") };
        CFArrayRef arr = CFArrayCreate(nullptr, pair_items, 2, &kCFTypeArrayCallBacks);
        auto set_req = wire_raw(arr, 12);
        auto set_req_16 = wire_raw(arr, 8);
        CFRelease(arr);
        uint32_t sid = 17, out_seed = 0;
        memcpy(set_req.data(), &sid, sizeof(sid));
        memcpy(set_req_16.data(), &sid, sizeof(sid));
        IOExternalMethodArguments args;
        args.structureOutput = &out_seed;
        args.structureOutputSize = sizeof(out_seed);
        assert(a.methodSetValue(&args, set_req.data(), set_req.size()) == kIOReturnSuccess);
        assert(out_seed == 3 && page.valuesSeed == 3 && page.valuesSize > 12);

        CFTypeRef non_empty = copy_all_values_checked(a, surface, false, 12, 1);
        assert(CFDictionaryGetCount((CFDictionaryRef)non_empty) == 1);
        CFRelease(non_empty);

        auto rm_req = copy_key_req(17, "TestKey", 12, 0);
        assert(a.methodRemoveValue(&args, rm_req.data(), rm_req.size()) == kIOReturnSuccess);
        assert(out_seed == 5 && page.valuesSeed == 5 && page.valuesSize > 12);

        CFTypeRef empty_after_rm = copy_all_values_checked(a, surface, true, 12, 1);
        assert(CFDictionaryGetCount((CFDictionaryRef)empty_after_rm) == 0);
        CFRelease(empty_after_rm);

        /* Verify ABI16 8-byte header compatibility on an ABI16 surface/client. */
        MiniIOSurface s16;
        s16.sharedABI = MINISURF_ABI16;
        IOSurfaceRootUserClient c16(&s16);
        c16.fABI = MINISURF_ABI16;
        IOLockLock(gSurfaceLock);
        s16.updateValuesState();
        IOLockUnlock(gSurfaceLock);
        assert(s16.page.valuesSeed == 1 && s16.page.valuesSize > 8);
        assert(c16.methodSetValue(&args, set_req_16.data(), set_req_16.size()) == kIOReturnSuccess);
        assert(out_seed == 3 && s16.page.valuesSeed == 3 && s16.page.valuesSize > 8);
        CFTypeRef d16 = copy_all_values_checked(c16, s16, false, 8, 0);
        assert(CFDictionaryGetCount((CFDictionaryRef)d16) == 1);
        CFRelease(d16);
        auto rm_req_16 = copy_key_req(17, "TestKey", 8, 0);
        assert(c16.methodRemoveValue(&args, rm_req_16.data(), rm_req_16.size()) == kIOReturnSuccess);
        assert(s16.page.valuesSeed == 5);
        c16.free();

        /* Reset page seed to 1 for the existing bridged-keys assertions below. */
        page.valuesSeed = 1;
    }

    auto full=keys({CFSTR("IOSurfaceICCProfile"),CFSTR("IOSurfaceICCProfile"),kCFBooleanTrue});
    auto empty=keys({}); auto other=keys({CFSTR("IOSurfaceColorSpace")});
    uint32_t seed=0xdeadbeef;
    assert(remove(a,&seed)==kIOReturnBadArgument && seed==0xdeadbeef);
    assert(set(a,full)==0);
    assert(set(b,other)==0);
    values={"IOSurfaceICCProfile","SyntheticKeep","CVImageBufferColorPrimaries"};
    memset(minisurfAttachments(&page,MINISURF_ABI26),0x7e,0x84);
    assert(remove(b,&seed)==0 && seed==0 && page.valuesSeed==1 && values.size()==3);
    assert(remove(a,&seed)==0 && seed==3 && page.valuesSeed==3 && values.size()==2);
    assert(values.count("SyntheticKeep") && values.count("CVImageBufferColorPrimaries"));
    for(unsigned i=0;i<0x84;++i) if(i!=0x67) assert(minisurfAttachments(&page,MINISURF_ABI26)[i]==0);
    assert(remove(a,&seed)==0 && seed==0 && page.valuesSeed==3);
    assert(set(a,empty)==0); values.insert("IOSurfaceICCProfile");
    assert(remove(a,&seed)==0 && seed==0 && values.size()==3);
    assert(set(a,full)==0);
    auto wrong=wire(CFSTR("not an array"));
    assert(set(a,wrong)==kIOReturnBadArgument);
    assert(set(a,std::vector<uint8_t>(16,0))==kIOReturnBadArgument);
    uint8_t shortInput[15]={};
    assert(a.methodSetCoreVideoBridgedKeys(shortInput,sizeof(shortInput))==kIOReturnBadArgument);
    assert(remove(a,&seed)==0 && seed==5 && values.size()==2);
    seed=0xdeadbeef; assert(remove(a,&seed,0)==kIOReturnBadArgument && seed==0xdeadbeef);
    assert(remove(a,nullptr)==EFAULT); assert(remove(a,(uint32_t *)1)==EFAULT);
    auto bytes=minisurfAttachments(&page,MINISURF_ABI26); bytes[0x3b]=9; bytes[0x3c]=7;
    assert(bulk(a,1ULL<<6)==0 && bytes[0x3b]==0 && bytes[0x3c]==7 && page.valuesSeed==5);
    assert(bulk(a,(1ULL<<63)|(1ULL<<7))==kIOReturnBadArgument && bytes[0x3c]==7);
    assert(bulk(a,0)==0 && bytes[0x3c]==7);
    assert(bulk(a,MINISURF_BULK_MASK26)==0 && bytes[0x3c]==0 && page.valuesSeed==5);
    b.fABI=MINISURF_ABI16;
    assert(set(b,full)==kIOReturnUnsupported && remove(b,&seed)==kIOReturnUnsupported);
    assert(bulk(b,1)==kIOReturnUnsupported);
    std::thread setter([&] { for(int i=0;i<1000;++i) assert(set(a,i%2?full:empty)==0); });
    std::thread remover([&] { uint32_t out; for(int i=0;i<1000;++i) assert(remove(a,&out)==0); });
    setter.join(); remover.join();
    a.free(); b.free();
    }
    assert(live==0);
    puts("IOSurface bridge: empty/non-empty CopyAllValues, native CF wire, per-client replacement, removal, seeds, masks, errors, concurrency and release passed");
}
'''


def source_text():
    driver = SOURCE.read_text()
    start = driver.index("void\nMiniIOSurface::updateValuesState(")
    end = driver.index("\nstatic uint32_t", start)
    free_start = driver.index("void\nIOSurfaceRootUserClient::free(")
    free_end = driver.index("/* All three with the lock held. */", free_start)
    bridge = VALUES.read_text()
    bridge = bridge[bridge.index("/* Requests about values"):]
    return PREFIX + driver[start:end] + driver[free_start:free_end] + bridge + MAIN


def main():
    with tempfile.TemporaryDirectory() as directory:
        source = Path(directory) / "bridge.cc"
        executable = Path(directory) / "bridge"
        source.write_text(source_text())
        subprocess.run(["clang++", "-std=c++17", "-Wall", "-Wextra", "-Werror",
                        "-Wno-unused-parameter", "-O1", "-fsanitize=address,undefined",
                        "-I", str(SOURCE.parent), str(source), "-framework", "CoreFoundation",
                        "-framework", "IOKit", "-o", str(executable)], check=True)
        subprocess.run([str(executable)], check=True)


if __name__ == "__main__":
    main()
