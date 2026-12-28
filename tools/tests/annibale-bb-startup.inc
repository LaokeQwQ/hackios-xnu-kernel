/* Model IOKit matching and reference ownership for the production annibale_bb_start(). */
struct IOService {
    unsigned channel = BBB_CHANNEL_COUNT;
    static IOService *getPlatform() { static IOService platform; return &platform; }
    bool init() { return true; }
    bool setup(unsigned c) { channel = c; return true; }
    bool attach(IOService *) { return true; }
    bool start(IOService *) { return true; }
    void detach(IOService *) { assert(false); }
    void registerService();
    void release();
};
using AppleBasebandPCIInterface = IOService;
static unsigned registrations[BBB_CHANNEL_COUNT], releases[BBB_CHANNEL_COUNT];
static IOService *bb_sahara_if, *bb_control_svc;
static bool dt_ready;
static uint32_t modem_arg = 3;
void IOService::registerService() {
    assert(!locked && channel < BBB_CHANNEL_COUNT && ++registrations[channel] == 1);
}
void IOService::release() {
    assert(!locked && channel < BBB_CHANNEL_COUNT && ++releases[channel] == 1);
    delete this;
}
#define OSTypeAlloc(type) new IOService
#define OSSafeReleaseNULL(p) do { if (p) (p)->release(); (p) = nullptr; } while (0)
static bool bb_publish(IOService *s, IOService *, const char *, IOService ** = nullptr) { delete s; return true; }
static void bb_bootstage_prop(uint32_t) {}
static void bb_device_tree_node() { dt_ready = true; }
static IOLock *IOLockAlloc() { static IOLock lock; return &lock; }
static void bb_complete() {}
static void *thread_call_allocate(void (*)(), void *) { return IOService::getPlatform(); }
static bool PE_parse_boot_argn(const char *name, uint32_t *arg, size_t) {
    if (strcmp(name, "bb") == 0) *arg = 1;
    else if (strcmp(name, "modem") == 0) *arg = modem_arg;
    else return false;
    return true;
}
