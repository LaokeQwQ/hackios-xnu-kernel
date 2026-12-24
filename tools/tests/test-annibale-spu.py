#!/usr/bin/env python3
"""Host tests for AnnibaleSPU.cpp: proxy table locking and per-UserClient event cursors."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
IOKIT = ROOT / "xnu/files/iokit/Kernel"

HARNESS = r'''
#include <assert.h>
#include <errno.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <vector>
#include <map>
#include <string>
template<typename T> using OSPtr = T *;
using clock_sec_t = uint64_t;
using clock_nsec_t = uint32_t;
#define NSEC_PER_SEC 1000000000ULL
static uint64_t absolute = 17, continuous = 35;
static uint64_t mach_absolute_time() { return absolute; }
static uint64_t mach_continuous_time() { return continuous; }
static void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) { *ns = 3 * t; }
static void clock_get_calendar_nanotime(clock_sec_t *sec, clock_nsec_t *ns) {
    *sec = 6000000000ULL; *ns = 5;
}
static int fail_clock = -1;
static bool fail_publish;


#define APPLE_KEXT_OVERRIDE override
typedef uint32_t UInt32;
typedef uint32_t IOOptionBits;
typedef uint64_t IOByteCount;
typedef int32_t IOReturn;
typedef void *task_t;

#define kIOReturnSuccess 0
#define kIOReturnError -1
#define kIOReturnUnsupported -2
#define kIOReturnNotReady -3
#define kIOServiceSynchronous 1
#define kIOServiceAsynchronous 2
#define kIOMemoryKernelUserShared 1
#define kIODirectionInOut 3

struct IOLock {
    pthread_mutex_t mtx;
};

static __thread int tls_lock_depth;

static IOLock *IOLockAlloc(void) {
    IOLock *l = new IOLock();
    pthread_mutex_init(&l->mtx, nullptr);
    return l;
}
static void IOLockFree(IOLock *l) {
    if (l) {
        pthread_mutex_destroy(&l->mtx);
        delete l;
    }
}
static void IOLockLock(IOLock *l) {
    /* Assert no nested IOLock acquisitions (guards against lock-order inversion). */
    assert(tls_lock_depth == 0);
    pthread_mutex_lock(&l->mtx);
    tls_lock_depth++;
}
static void IOLockUnlock(IOLock *l) {
    tls_lock_depth--;
    assert(tls_lock_depth == 0);
    pthread_mutex_unlock(&l->mtx);
}

#define OSDeclareDefaultStructors(cls) \
    public: \
    cls() = default; \
    virtual ~cls() = default; \
    static cls *alloc() { return new cls(); }
#define OSDefineMetaClassAndStructors(cls, base)
#define OSTypeAlloc(cls) cls::alloc()
#define OSSafeReleaseNULL(obj) do { if (obj) { (obj)->release(); (obj) = nullptr; } } while (0)

class OSObject {
    int fRef = 1;
public:
    virtual ~OSObject() = default;
    virtual void retain() { __atomic_add_fetch(&fRef, 1, __ATOMIC_RELAXED); }
    virtual void release() {
        if (__atomic_sub_fetch(&fRef, 1, __ATOMIC_ACQ_REL) == 0) {
            // OSObject runs the virtual free hook when the last retain is dropped.
            free();
            delete this;
        }
    }
    virtual void free() {}
};

class OSBoolean : public OSObject {
public:
    static OSBoolean *trueObj() { static OSBoolean b; return &b; }
};
#define kOSBooleanTrue OSBoolean::trueObj()

class OSNumber : public OSObject {
    uint64_t fVal = 0;
public:
    uint64_t value() const { return fVal; }
    static OSNumber *withNumber(uint64_t v, unsigned) {
        OSNumber *n = new OSNumber();
        n->fVal = v;
        return n;
    }
};

class OSSymbol : public OSObject {
    const char *s;
public:
    explicit OSSymbol(const char *key): s(key) {}
    bool isEqualTo(const char *value) const { return !strcmp(s, value); }
};

class OSString : public OSObject {
public:
    static OSString *withCString(const char *) { return new OSString(); }
};

class OSDictionary : public OSObject {
public:
    static OSDictionary *withCapacity(unsigned) { return new OSDictionary(); }
    std::map<std::string, OSObject *> items;
    ~OSDictionary() override { for (auto &pair : items) pair.second->release(); }
    bool setObject(const char *key, OSObject *value) {
        if (int(items.size()) == fail_clock || !items.emplace(key, value).second) return false;
        value->retain();
        return true;
    }
    uint64_t clock(const char *key) { return dynamic_cast<OSNumber *>(items.at(key))->value(); }
};

class IOMemoryDescriptor : public OSObject {};

class IOBufferMemoryDescriptor : public IOMemoryDescriptor {
    uint8_t *fBuf = nullptr;
    size_t fSize = 0;
public:
    ~IOBufferMemoryDescriptor() override { delete[] fBuf; }
    static IOBufferMemoryDescriptor *withOptions(IOOptionBits, size_t size) {
        auto *d = new IOBufferMemoryDescriptor();
        d->fBuf = new uint8_t[size]();
        d->fSize = size;
        return d;
    }
    void *getBytesNoCopy() { return fBuf; }
};

struct IOExternalMethodDispatch {};
struct IOExternalMethodArguments {
    uint32_t scalarOutputCount;
    uint64_t *scalarOutput;
    void *structureOutput;
    uint32_t structureOutputSize;
    uint32_t structureOutputDescriptorSize;
};

class IOService : public OSObject {
    IOService *fProvider = nullptr;
    uint64_t fRegID = 0;
    pthread_mutex_t fPropLock = PTHREAD_MUTEX_INITIALIZER;
public:
    virtual bool init() { return true; }
    virtual bool start(IOService *) { return true; }
    virtual bool attach(IOService *provider) {
        /* Assert gAnnibaleSPUProxyLock is not held across IOKit attach/start/register. */
        assert(tls_lock_depth == 0);
        if (provider) provider->retain();
        fProvider = provider;
        return true;
    }
    virtual void detach(IOService *provider) {
        assert(tls_lock_depth == 0);
        if (fProvider == provider && provider) {
            fProvider = nullptr;
            provider->release();
        }
    }
    virtual IOService *getProvider() { return fProvider; }
    virtual void setName(const char *) {}
    OSObject *timesync = nullptr;
    ~IOService() override { OSSafeReleaseNULL(timesync); }
    virtual bool setProperty(const char *name, OSObject *value) {
        if (fail_publish) return false;
        pthread_mutex_lock(&fPropLock);
        if (!strcmp(name, "timesync")) {
            value->retain();
            OSSafeReleaseNULL(timesync);
            timesync = value;
        }
        pthread_mutex_unlock(&fPropLock);
        return true;
    }
    virtual OSObject *copyProperty(const OSSymbol *key) const {
        if (!key->isEqualTo("timesync") || !timesync) return nullptr;
        timesync->retain();
        return timesync;
    }
    virtual void setProperty(const char *, const char *) {}
    virtual void setRegistryEntryID(uint64_t id) { fRegID = id; }
    virtual uint64_t getRegistryEntryID() { return fRegID; }
    virtual void registerService(IOOptionBits = 0) { assert(tls_lock_depth == 0); }
    virtual IOReturn newUserClient(task_t, void *, UInt32, OSDictionary *, class IOUserClient **) {
        return kIOReturnUnsupported;
    }
    static class IOPlatformExpert *getPlatform();
};

class IOPlatformExpert : public IOService {};
static IOPlatformExpert gPlatform;
IOPlatformExpert *IOService::getPlatform() { return &gPlatform; }

class IOUserClient : public IOService {
public:
    virtual bool initWithTask(task_t, void *, UInt32, OSDictionary *) { return true; }
    virtual IOReturn clientClose() { return kIOReturnSuccess; }
    virtual void terminate() {}
    virtual IOService *getService() { return getProvider(); }
    virtual IOReturn clientMemoryForType(UInt32, IOOptionBits *, IOMemoryDescriptor **) {
        return kIOReturnUnsupported;
    }
    virtual IOReturn externalMethod(uint32_t, IOExternalMethodArguments *,
        IOExternalMethodDispatch *, OSObject *, void *) {
        return kIOReturnUnsupported;
    }
};

/* Stub header redirects */
__SPU_CPP__

static void copy_event_from_client(AppleSPUHIDDeviceUserClient *client, uint32_t *len_out, uint8_t *buf_out) {
    IOMemoryDescriptor *md = nullptr;
    IOOptionBits opts = 0;
    assert(client->clientMemoryForType(0, &opts, &md) == kIOReturnSuccess);
    auto *bmd = static_cast<IOBufferMemoryDescriptor *>(md);
    IOExternalMethodArguments args = {};
    assert(client->externalMethod(2, &args, nullptr, nullptr, nullptr) == kIOReturnSuccess);
    uint32_t len = *(uint32_t *)bmd->getBytesNoCopy();
    *len_out = len;
    if (len > 0) {
        memcpy(buf_out, (uint8_t *)bmd->getBytesNoCopy() + 4, len);
    }
    bmd->release();
}

static void test_multi_client_cursor(void) {
    assert(AnnibaleSPUStart());
    assert(annibale_spu_set_virtual_id(0x1001ULL) == 0);
    AnnibaleSPUHIDNode *node = static_cast<AnnibaleSPUHIDNode *>(gAnnibaleSPUProxies[0]);
    assert(node != nullptr && node->getRegistryEntryID() == 0x1001ULL);

    IOUserClient *ucA = nullptr, *ucB = nullptr;
    assert(node->newUserClient(nullptr, nullptr, kAnnibaleSPUFastPathType, nullptr, &ucA) == kIOReturnSuccess);
    assert(node->newUserClient(nullptr, nullptr, kAnnibaleSPUFastPathLegacyType, nullptr, &ucB) == kIOReturnSuccess);
    auto *cA = static_cast<AppleSPUHIDDeviceUserClient *>(ucA);
    auto *cB = static_cast<AppleSPUHIDDeviceUserClient *>(ucB);

    /* Before any event, both clients read 0. */
    uint8_t outA[256], outB[256];
    uint32_t lenA = 99, lenB = 99;
    copy_event_from_client(cA, &lenA, outA);
    copy_event_from_client(cB, &lenB, outB);
    assert(lenA == 0 && lenB == 0);

    /* Post sample 1: both A and B must read sample 1 exactly once, in any order. */
    uint8_t ev1[16];
    memset(ev1, 0xA1, sizeof(ev1));
    assert(annibale_spu_post_event(0x1001ULL, ev1, sizeof(ev1)) == 0);

    copy_event_from_client(cA, &lenA, outA);
    assert(lenA == sizeof(ev1) && memcmp(outA, ev1, sizeof(ev1)) == 0);
    /* Second read by A before next post returns 0. */
    copy_event_from_client(cA, &lenA, outA);
    assert(lenA == 0);
    /* B still receives sample 1 (not cleared by A). */
    copy_event_from_client(cB, &lenB, outB);
    assert(lenB == sizeof(ev1) && memcmp(outB, ev1, sizeof(ev1)) == 0);
    copy_event_from_client(cB, &lenB, outB);
    assert(lenB == 0);

    /* Post sample 2: B reads first, A still receives sample 2. */
    uint8_t ev2[24];
    memset(ev2, 0xB2, sizeof(ev2));
    assert(annibale_spu_post_event(0x1001ULL, ev2, sizeof(ev2)) == 0);
    copy_event_from_client(cB, &lenB, outB);
    assert(lenB == sizeof(ev2) && memcmp(outB, ev2, sizeof(ev2)) == 0);
    copy_event_from_client(cA, &lenA, outA);
    assert(lenA == sizeof(ev2) && memcmp(outA, ev2, sizeof(ev2)) == 0);

    cA->clientClose();
    cB->clientClose();
    cA->release();
    cB->release();
}

struct thread_ctx {
    uint64_t reg_id;
    AppleSPUHIDDeviceUserClient *client;
};

static void *register_worker(void *arg) {
    uint64_t base = (uint64_t)(uintptr_t)arg;
    for (int round = 0; round < 40; round++) {
        for (uint64_t id = 1; id <= 8; id++) {
            uint64_t v = 0x2000ULL + ((base + id) & 7ULL);
            int rc = annibale_spu_set_virtual_id(v);
            assert(rc == 0 || rc == ENOMEM);
        }
    }
    return nullptr;
}

static void *post_worker(void *) {
    uint8_t payload[32];
    for (uint32_t seq = 1; seq <= 200; seq++) {
        memset(payload, (int)(seq & 0xffu), sizeof(payload));
        memcpy(payload, &seq, sizeof(seq));
        int rc = annibale_spu_post_event(0x1002ULL, payload, sizeof(payload));
        assert(rc == 0);
    }
    return nullptr;
}

static void *read_worker(void *arg) {
    auto *client = static_cast<AppleSPUHIDDeviceUserClient *>(arg);
    uint8_t buf[256];
    uint32_t last_seq = 0;
    for (int i = 0; i < 400; i++) {
        uint32_t len = 0;
        copy_event_from_client(client, &len, buf);
        if (len > 0) {
            assert(len == 32);
            uint32_t seq = 0;
            memcpy(&seq, buf, sizeof(seq));
            assert(seq > last_seq);
            last_seq = seq;
        }
    }
    return nullptr;
}

static void test_concurrent_registration_and_post(void) {
    assert(annibale_spu_set_virtual_id(0x1002ULL) == 0);
    AnnibaleSPUHIDNode *node = nullptr;
    for (uint32_t i = 0; i < gAnnibaleSPUProxyCount; i++) {
        if (gAnnibaleSPUProxies[i] && gAnnibaleSPUProxies[i]->getRegistryEntryID() == 0x1002ULL) {
            node = static_cast<AnnibaleSPUHIDNode *>(gAnnibaleSPUProxies[i]);
            break;
        }
    }
    assert(node != nullptr);
    IOUserClient *uc1 = nullptr, *uc2 = nullptr;
    assert(node->newUserClient(nullptr, nullptr, kAnnibaleSPUFastPathType, nullptr, &uc1) == kIOReturnSuccess);
    assert(node->newUserClient(nullptr, nullptr, kAnnibaleSPUFastPathType, nullptr, &uc2) == kIOReturnSuccess);

    pthread_t reg1, reg2, poster, r1, r2;
    pthread_create(&reg1, nullptr, register_worker, (void *)1);
    pthread_create(&reg2, nullptr, register_worker, (void *)3);
    pthread_create(&poster, nullptr, post_worker, nullptr);
    pthread_create(&r1, nullptr, read_worker, uc1);
    pthread_create(&r2, nullptr, read_worker, uc2);
    pthread_join(reg1, nullptr);
    pthread_join(reg2, nullptr);
    pthread_join(poster, nullptr);
    pthread_join(r1, nullptr);
    pthread_join(r2, nullptr);

    uc1->clientClose();
    uc2->clientClose();
    uc1->release();
    uc2->release();
    assert(gAnnibaleSPUProxyCount <= 16u);
}

static void test_timesync_wake() {
    AppleSPUTimesync service;
    OSSymbol key("timesync"), other("other");
    fail_publish = true;
    assert(!service.start(nullptr));
    fail_publish = false;
    assert(service.start(nullptr));
    assert(!service.copyProperty(&other) && !service.copyProperty(nullptr));
    auto check = [&](uint64_t ap, uint64_t cont) {
        auto *snapshot = dynamic_cast<OSDictionary *>(service.copyProperty(&key));
        assert(snapshot && snapshot->items.size() == 4);
        assert(snapshot->clock("ap") == ap && snapshot->clock("spu") == ap);
        assert(snapshot->clock("ap-cont") == cont);
        assert(snapshot->clock("calendar") == 6000000000000000005ULL);
        snapshot->release();
    };
    check(51, 105);
    absolute = 21;
    continuous += 2000; // wall time progressed during a simulated suspend
    check(63, 6105);
    for (fail_clock = 0; fail_clock < 4; ++fail_clock) check(51, 105);
    fail_clock = -1;
    check(63, 6105);
    puts("SPU wake: four clocks, refresh, publication and allocation fallback: PASS");
}

int main(void) {
    test_timesync_wake();
    test_multi_client_cursor();
    test_concurrent_registration_and_post();
    puts("AnnibaleSPU locking & multi-client cursor: PASS");
    return 0;
}
'''


def main():
    spu_src = (IOKIT / "AnnibaleSPU.cpp").read_text()
    # Strip kernel-only #include lines after the comment banner; keep everything from uint64_t gAnnibaleSPUVirtualID onward.
    marker = 'extern "C" uint64_t gAnnibaleSPUVirtualID;'
    spu_body = spu_src[spu_src.index(marker):]
    code = HARNESS.replace("__SPU_CPP__", spu_body)

    with tempfile.TemporaryDirectory() as tmp:
        src = Path(tmp) / "spu_test.cpp"
        exe = Path(tmp) / "spu_test"
        src.write_text(code)
        subprocess.run(["c++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                        "-fsanitize=address,undefined", "-pthread", str(src), "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    main()
