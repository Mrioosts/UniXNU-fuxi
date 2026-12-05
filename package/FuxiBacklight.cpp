// SPDX-License-Identifier: BSD-2-Clause-Patent
// Panel brightness for fuxi (Xiaomi 13, boot argument backlight=1), after docs/zh/porting/display.md sections 3-5 and the OS-facing
// service of UniXNU-sheng package/AppleARMBacklight.cpp (main): the same published properties, requests, fade and AppleARMBacklight
// impersonation; only the transport differs.
//
// Transport: the panel ("xiaomi m3 38 0c 0a sec cmd mode dsc dsi panel" in the stock dtbo, on mdss_dsi_ctrl0@ae94000) takes the
// MIPI DCS command 0x51 (set_display_brightness), high byte first; 51 07 ff is the normal maximum, 51 0f ff HBM, so the level range is
// 0..0x7ff. The command goes through the DSI controller's TPG command-DMA FIFO, as the fuxi iPadOS 17 fix (fuxi-brightness-fix,
// verified on hardware: 359 requests, 359 DCS writes, 0 failures) and houji (SM8650, same DSI0 address) do; register names from
// Qualcomm dsi_ctrl_hw_cmn. Every send restores the DMA and TPG registers, so the display stream is never left on the TPG.
#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOPlatformExpert.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSData.h>
#include <string.h>
#include <libkern/c++/OSCollectionIterator.h>
#include <libkern/c++/OSSymbol.h>
#include <libkern/c++/OSSerialize.h>
static uint32_t gLastLit = 0x3da;
static bool gDarkPending = false;
static uint32_t gReadsAfterDark;
#include <libkern/c++/OSSymbol.h>
#include <pexpert/pexpert.h>

// [0] stage (1 mapped, 2 DSI host checked, 3 published, 4 published as AppleARMBacklight, negative: the step that failed),
// [1] brightness requests, [2] last level written, [3] DSI hardware version, [4] DSI CTRL, [5] TRIG_CTRL, [6] DMA base left by the
// boot loader, [7] commands sent, [8] command timeouts, [9] last error, [10] longest command (us), [11] command buffer physical address
extern "C" {volatile int32_t native_backlight_stats[16];}

namespace {
constexpr uint64_t kDsi0 = 0xae94000;
constexpr uint32_t kCtrl = 0x04, kStatus = 0x08, kDmaCtrl = 0x3c, kDmaLen = 0x4c, kDmaTrigger = 0x90, kIntCtrl = 0x110, kTpgCtrl = 0x15c,
                   kTpgFifo = 0x17c, kTpgFifoReset = 0x1ec, kDmaSchedule = 0x390;
constexpr uint32_t kIntError = 1u << 24, kIntDmaDone = 1u << 0;
// INT_CTRL mixes write-1-to-clear status bits with enables; only these are status.
constexpr uint32_t kIntStatusBits = 0x55115501u;
constexpr uint32_t kMinLevel = 8, kMaxLevel = 0x7ff, kStepMs = 16;
// The range CoreBrightness works in (sheng's values: the panel's luminance is not measured, these set the slider's scale).
constexpr uint32_t kMinNits = 2, kMidNits = 140, kMaxNits = 500;

IOMemoryMap *gDsiMap;
volatile uint32_t *gDsi;
volatile uint64_t gRequest;
uint64_t gQuietUntil;   // after an uncertain transfer, no sends until this time (was: no sends for the rest of the boot)

uint32_t rd(uint32_t reg) {return gDsi[reg / 4];}
void wr(uint32_t reg, uint32_t value) {gDsi[reg / 4] = value; __asm__ volatile("dsb sy" ::: "memory");}
void fail(int step, int error) {
    native_backlight_stats[9] = error; native_backlight_stats[0] = -step;
    printf("[fuxi-backlight] setup failed step=%d error=%d\n", step, error);
}

// One packet of 1 or 2 FIFO words (header word flags << 24 | type << 16 | word count, then the payload padded with 0xff) through
// the TPG command-DMA FIFO; 0 when the link took it, else 1 not command mode, 2 DMA busy, 3 TPG in use, 4 DSI error before,
// 5 error after, 6 timeout.
int dsiSend(uint32_t w0, uint32_t w1, unsigned count) {
    if ((rd(kCtrl) & 5u) != 5u) return 1;
    if (rd(kStatus) & 2u) return 2;
    if (rd(kTpgCtrl)) return 3;
    if (rd(kIntCtrl) & kIntError) return 4;
    const uint32_t dma = rd(kDmaCtrl), schedule = rd(kDmaSchedule), length = rd(kDmaLen);
    wr(kIntCtrl, (rd(kIntCtrl) & ~kIntStatusBits) | kIntDmaDone);
    wr(kTpgCtrl, 0x30006);
    wr(kTpgFifo, w0);
    wr(kTpgFifo, count == 2 ? w1 : 0);
    wr(kDmaCtrl, (dma & 0x2bffffffu) | 0x10000000u);
    wr(kDmaSchedule, schedule & ~2u);
    wr(kDmaLen, count * 4);
    wr(kDmaTrigger, 1);
    int rc = 6;
    uint32_t status = 0;
    unsigned us = 0;
    for (; us < 50000; us += 10) {
        status = rd(kIntCtrl);
        if (status & kIntError) {rc = 5; break;}
        if (status & kIntDmaDone) {rc = 0; break;}
        IODelay(10);
    }
    wr(kIntCtrl, (status & ~kIntStatusBits) | kIntDmaDone);
    wr(kTpgCtrl, 0);
    wr(kTpgFifoReset, 1);
    wr(kTpgFifoReset, 0);
    wr(kDmaCtrl, dma);
    wr(kDmaSchedule, schedule);
    wr(kDmaLen, length);
    if ((int32_t)us > native_backlight_stats[10]) native_backlight_stats[10] = (int32_t)us;
    return rc;
}

// DCS long write 51 <hi> <lo>: last + long packet, type 0x39, 3 bytes.
int sendLevel(uint32_t level) {
    if (gQuietUntil && mach_absolute_time() < gQuietUntil) return -1;
    const int rc = dsiSend(0xc0390003u, 0xff000051u | (level & 0xff) << 16 | ((level >> 8) & 0xff) << 8, 2);
    if (rc) {
        native_backlight_stats[8] = native_backlight_stats[8] + 1;
        native_backlight_stats[9] = rc;
        printf("[fuxi-backlight] level 0x%x not sent: %d (ctrl=0x%x status=0x%x int=0x%x)\n", level, rc, rd(kCtrl), rd(kStatus), rd(kIntCtrl));
        // An uncertain transfer (error or timeout after the trigger): no more writes this boot.
        // An uncertain transfer (error or timeout after the trigger): wait a second before the next one. Stopping for the rest of the
        // boot left brightness dead after the screen went off and on (the link is busy or powered down around display sleep).
        if (rc >= 5) {uint64_t delta = 0; nanoseconds_to_absolutetime(NSEC_PER_SEC, &delta); gQuietUntil = mach_absolute_time() + delta;}
        return rc;
    }
    native_backlight_stats[7] = native_backlight_stats[7] + 1;
    native_backlight_stats[2] = (int32_t)level;
    const int32_t sent = native_backlight_stats[7];
    static uint32_t lastSent = 1;
    if (sent <= 5 || sent % 100 == 0 || level <= kMinLevel || lastSent <= kMinLevel) printf("[fuxi-backlight] level 0x%x sent (commands=%d longest=%dus)\n", level, sent, native_backlight_stats[10]);
    lastSent = level;
    return 0;
}
}  // namespace

class FuxiBacklight : public IOService {
    OSDeclareDefaultStructors(FuxiBacklight)
    IOWorkLoop *loop = nullptr;
    IOTimerEventSource *fade = nullptr, *request = nullptr, *retry = nullptr;
    unsigned retries = 0;
    uint32_t level = 0, from = 0, to = 0;
    uint64_t start = 0, period = 0;

    static uint64_t now() {return mach_absolute_time();}
    void setLevel(uint32_t value) {
        // DCS level 0 turns the panel dark; any lit request keeps at least the panel's minimum.
        // Clamped to 8..0x7ff (the fix keeps the panel from going fully dark; 0x800 and up would be HBM).
        // A level the link did not take (display asleep, DMA busy, TPG in use, quiet period) is sent again every 200 ms for up to
        // 10 s, unless a newer level replaces it; before, it was dropped and the panel kept the old level.
        if (sendLevel(value < kMinLevel ? kMinLevel : value > kMaxLevel ? kMaxLevel : value)) {
            if (retries++ < 50) retry->setTimeoutMS(200);
            else printf("[fuxi-backlight] level 0x%x given up after %u retries\n", value, retries);
        } else {
            if (retries) printf("[fuxi-backlight] level 0x%x sent after %u retries\n", value, retries);
            retries = 0;
            retry->cancelTimeout();
        }
    }
    static void retryFired(OSObject *owner, IOTimerEventSource *) {
        if (FuxiBacklight *self = static_cast<FuxiBacklight *>(owner)) self->setLevel(self->level);
    }
    static void fadeStep(OSObject *owner, IOTimerEventSource *sender) {
        FuxiBacklight *self = static_cast<FuxiBacklight *>(owner);   // see impersonate()
        if (!self) return;
        const uint64_t elapsed = now() - self->start;
        uint32_t next = self->to;
        if (elapsed < self->period)
            next = (uint32_t)((int64_t)self->from + ((int64_t)self->to - (int64_t)self->from) * (int64_t)elapsed / (int64_t)self->period);
        if (next != self->level) {self->level = next; self->retries = 0; self->setLevel(next);}
        if (next != self->to) sender->setTimeoutMS(kStepMs);
    }
    void beginFade(uint32_t goal, uint32_t milliseconds) {
        fade->cancelTimeout();
        from = level; to = goal; start = now();
        nanoseconds_to_absolutetime((uint64_t)milliseconds * NSEC_PER_MSEC, &period);
        fadeStep(this, fade);
    }
    static void requestFired(OSObject *owner, IOTimerEventSource *) {
        FuxiBacklight *self = static_cast<FuxiBacklight *>(owner);
        if (!self) return;
        const uint64_t req = __atomic_exchange_n(&gRequest, 0ull, __ATOMIC_ACQUIRE);
        if (req >> 63) self->beginFade((uint32_t)(req >> 16) & 0xffff, (uint32_t)req & 0xffff);
    }
    void publish(uint32_t value) {
        OSDictionary *brightness = OSDictionary::withCapacity(3), *milliNits = OSDictionary::withCapacity(3), *parameters = OSDictionary::withCapacity(2);
        OSNumber *min = OSNumber::withNumber(0ULL, 32), *max = OSNumber::withNumber(kMaxLevel, 32), *current = OSNumber::withNumber(value, 32);
        OSNumber *minMilli = OSNumber::withNumber(kMinNits * 1000ULL, 32), *maxMilli = OSNumber::withNumber(kMaxNits * 1000ULL, 32);
        OSNumber *currentMilli = OSNumber::withNumber((uint64_t)value * kMaxNits * 1000 / kMaxLevel, 32);
        if (brightness && milliNits && parameters && min && max && current && minMilli && maxMilli && currentMilli) {
            brightness->setObject("min", min); brightness->setObject("max", max); brightness->setObject("value", current);
            milliNits->setObject("min", minMilli); milliNits->setObject("max", maxMilli); milliNits->setObject("value", currentMilli);
            parameters->setObject("brightness", brightness);
            parameters->setObject("BrightnessMilliNits", milliNits);
            setProperty("IODisplayParameters", parameters);
        }
        OSSafeReleaseNULL(min); OSSafeReleaseNULL(max); OSSafeReleaseNULL(current); OSSafeReleaseNULL(minMilli); OSSafeReleaseNULL(maxMilli);
        OSSafeReleaseNULL(currentMilli); OSSafeReleaseNULL(brightness); OSSafeReleaseNULL(milliNits); OSSafeReleaseNULL(parameters);
    }
    void publishCalibration() {
        const int32_t table[] = {(int32_t)(kMinNits << 16), (int32_t)(kMidNits << 16), (int32_t)(kMaxNits << 16)};
        if (OSData *marketing = OSData::withBytes(table, sizeof table)) {setProperty("backlight-marketing-table", marketing); marketing->release();}
        if (OSData *value = OSData::withBytes(&table[2], sizeof table[2])) {setProperty("LmaxProduct", value); value->release();}
        const struct {const char *key; uint32_t nits;} products[] = {{"LminProduct", kMinNits}, {"LmidProduct", kMidNits}};
        for (const auto &product : products)
            if (OSNumber *value = OSNumber::withNumber(product.nits, 32)) {setProperty(product.key, value); value->release();}
        OSDictionary *calibration = OSDictionary::withCapacity(6);
        if (!calibration) return;
        const struct {const char *key; uint32_t nits;} fields[] = {{"lMinProduct", kMinNits}, {"lMidProduct", kMidNits}, {"lMaxProduct", kMaxNits},
                                                                   {"lMinPanel", kMinNits}, {"lMidPanel", kMidNits}, {"lMaxPanel", kMaxNits}};
        for (const auto &field : fields)
            if (OSNumber *number = OSNumber::withNumber((uint64_t)field.nits << 16, 32)) {calibration->setObject(field.key, number); number->release();}
        setProperty("backlight-calibration-parameters", calibration);
        calibration->release();
    }
public:
    // See sheng's AppleARMBacklight.cpp: CoreBrightness takes the service for the built-in display only when it conforms to
    // AppleARMBacklight, and backboardd's sandbox allows the brightness keys on that class (plus the NativeSandboxGrantProcess grant).
    static inline const OSMetaClass *gAppleClass = nullptr;
    static inline bool gImpersonating = false;
    bool impersonate() {
        const OSSymbol *name = OSSymbol::withCString("AppleARMBacklight");
        gAppleClass = name ? OSMetaClass::getMetaClassWithName(name) : nullptr;
        OSSafeReleaseNULL(name);
        if (!gAppleClass) return false;
        __atomic_store_n(&gImpersonating, true, __ATOMIC_RELEASE);
        return true;
    }
    bool startBacklight() {
        loop = IOWorkLoop::workLoop();
        fade = IOTimerEventSource::timerEventSource(this, &FuxiBacklight::fadeStep);
        request = IOTimerEventSource::timerEventSource(this, &FuxiBacklight::requestFired);
        retry = IOTimerEventSource::timerEventSource(this, &FuxiBacklight::retryFired);
        if (!loop || !fade || !request || !retry || loop->addEventSource(fade) || loop->addEventSource(request) || loop->addEventSource(retry)) return false;
        // The panel's level cannot be read back here: start from the middle of the normal range (the first request moves it).
        level = to = kMaxLevel / 2;
        uint32_t control = 1;
        PE_parse_boot_argn("backlight-control", &control, sizeof control);
        const bool impersonated = control == 1 && impersonate();
        if (impersonated) {setProperty("NativeSandboxGrantProcess", "backboardd"); setProperty("backlight-control", true);}
        publishCalibration();
        publish(level);
        registerService();
        native_backlight_stats[0] = impersonated ? 4 : 3;
        printf("[fuxi-backlight] published (stage %d, AppleARMBacklight %s)\n", native_backlight_stats[0], impersonated ? "yes" : "no");
        return true;
    }
    static uint32_t levelForNits(int32_t fixed) {
        if (fixed <= 0) return 0;
        const uint64_t scale = (uint64_t)kMaxNits << 16;
        const uint64_t scaled = ((uint64_t)fixed * kMaxLevel + scale / 2) / scale;
        return scaled < 1 ? 1 : scaled > kMaxLevel ? kMaxLevel : (uint32_t)scaled;
    }
    // Round 13 probe: after display wake CoreBrightness sends only NitsPhysical 0 and slider position 0, even while the slider moves.
    // Print which properties are read from this service (distinct keys, and every read in the 30 s after a dark goal) and which
    // interest notifications are registered, to learn what CoreBrightness waits for.
    static void noteRead(const char *key) {
        static char seen[96][48]; static uint32_t seenCount;
        const bool afterDark = gReadsAfterDark != 0;
        if (afterDark) {--gReadsAfterDark; printf("[fuxi-backlight] read after dark: %s\n", key); return;}
        for (uint32_t i = 0; i < seenCount; ++i) if (!strncmp(seen[i], key, sizeof seen[i] - 1)) return;
        if (seenCount < 96) {strlcpy(seen[seenCount++], key, sizeof seen[0]); printf("[fuxi-backlight] read: %s\n", key);}
    }
    OSObject *copyProperty(const char *key) const override {
        if (key) noteRead(key);
        return IOService::copyProperty(key);
    }
    OSObject *copyProperty(const OSSymbol *key) const override {
        if (key) noteRead(key->getCStringNoCopy());
        return IOService::copyProperty(key);
    }
    IONotifier *registerInterest(const OSSymbol *type, IOServiceInterestHandler handler, void *target, void *ref) override {
        printf("[fuxi-backlight] registerInterest %s\n", type ? type->getCStringNoCopy() : "?");
        return IOService::registerInterest(type, handler, target, ref);
    }
    IOReturn setProperties(OSObject *properties) override {
        OSDictionary *dictionary = OSDynamicCast(OSDictionary, properties);
        if (!dictionary) return kIOReturnBadArgument;
        uint32_t goal;
        uint64_t milliseconds = 0;
        // Probe: the first 20 requests after each dark goal, whole, to see what CoreBrightness sends after display wake.
        static uint32_t dumpAfterDark;
        if (dumpAfterDark) {
            --dumpAfterDark;
            if (OSSerialize *text = OSSerialize::withCapacity(512)) {
                if (dictionary->serialize(text)) printf("[fuxi-backlight] wake dump: %.360s\n", text->text());
                text->release();
            }
        }
        OSNumber *nits = OSDynamicCast(OSNumber, dictionary->getObject("brightness-nits"));
        // After display sleep CoreBrightness sends only DisplayBrightness = {NitsPhysical, Brightness, ...}: its numbers are doubles
        // (serialized as 0x407f400000000000 = 500.0 nits); the kernel keeps them as floating-point OSNumbers.
        OSDictionary *display = OSDynamicCast(OSDictionary, dictionary->getObject("DisplayBrightness"));
        OSNumber *physical = display ? OSDynamicCast(OSNumber, display->getObject("NitsPhysical")) : nullptr;
        if (nits) {
            goal = levelForNits((int32_t)nits->unsigned32BitValue());
        } else if (physical) {
            // xnu keeps a CFNumber double as an OSNumber of size 63/31 (fpValue); unsigned64BitValue() returns it truncated: whole nits.
            const uint64_t bits = physical->unsigned64BitValue();
            const uint64_t fixed = bits > 0x7fff ? 0x7fffffff : bits << 16;
            goal = levelForNits((int32_t)(fixed > 0x7fffffff ? 0x7fffffff : fixed));
            static uint32_t physicalPrints;
            if (physicalPrints < 12) {++physicalPrints; printf("[fuxi-backlight] NitsPhysical %llu nits -> level 0x%x\n", bits, goal);}
            gDarkPending = false;
        } else if (OSNumber *brightness = OSDynamicCast(OSNumber, dictionary->getObject("brightness"))) {
            OSNumber *fadePeriod = OSDynamicCast(OSNumber, dictionary->getObject("FadePeriod"));
            const int32_t requested = (int32_t)brightness->unsigned32BitValue();
            goal = requested < 0 ? 0 : (uint32_t)requested > kMaxLevel ? kMaxLevel : (uint32_t)requested;
            milliseconds = fadePeriod ? ((uint64_t)fadePeriod->unsigned32BitValue() * 1000) >> 16 : 0;
            if (milliseconds > 5000) milliseconds = 5000;
        } else {
            // Probe: CoreBrightness stopped sending brightness after the screen went dark; print the other keys it sends.
            // Probe: after display wake CoreBrightness sends DisplayBrightness / DisplayBrightnessSliderPosition and no
            // brightness-nits; print their values (serialized) to learn the format.
            static uint32_t valuePrints = 0;
            if (valuePrints < 16 && (dictionary->getObject("DisplayBrightness") || dictionary->getObject("DisplayBrightnessSliderPosition"))) {
                ++valuePrints;
                if (OSSerialize *text = OSSerialize::withCapacity(512)) {
                    if (dictionary->serialize(text)) printf("[fuxi-backlight] value: %.400s\n", text->text());
                    text->release();
                }
            }
            // Fallback: the panel lost the level across display sleep; restore the last lit level once after wake.
            if (gDarkPending && dictionary->getObject("DisplayBrightness")) {
                gDarkPending = false;
                printf("[fuxi-backlight] wake: restoring level 0x%x\n", gLastLit);
                __atomic_store_n(&gRequest, 1ull << 63 | (uint64_t)gLastLit << 16, __ATOMIC_RELEASE);
                request->setTimeoutUS(1);
            }
            static uint32_t otherPrints = 0;
            if (otherPrints < 40) {
                ++otherPrints;
                if (OSCollectionIterator *keys = OSCollectionIterator::withCollection(dictionary)) {
                    printf("[fuxi-backlight] other setProperties keys:");
                    while (OSSymbol *key = OSDynamicCast(OSSymbol, keys->getNextObject())) printf(" %s", key->getCStringNoCopy());
                    printf("\n");
                    keys->release();
                }
            }
            return kIOReturnSuccess;
        }
        native_backlight_stats[1] = native_backlight_stats[1] + 1;
        const int32_t n = native_backlight_stats[1];
        // Probe: every request around display sleep (a dark goal, and the first ones after it) is printed, not only every 100th.
        static uint32_t lastGoal = 1, afterDark = 0;
        static uint32_t dumpRounds;
        if (goal == 0) {gReadsAfterDark = 200; afterDark = 20; if (!dumpAfterDark && dumpRounds < 3) {++dumpRounds; dumpAfterDark = 20;}}
        if (n <= 5 || n % 100 == 0 || goal == 0 || lastGoal == 0 || afterDark)
            printf("[fuxi-backlight] request #%d level 0x%x fade %llu ms%s\n", n, goal, milliseconds,
                   nits ? " (nits)" : "");
        if (afterDark && goal) --afterDark;
        lastGoal = goal;
        __atomic_store_n(&gRequest, 1ull << 63 | (uint64_t)goal << 16 | milliseconds, __ATOMIC_RELEASE);
        request->setTimeoutUS(1);
        // Publishing value 0 on display sleep left CoreBrightness sending nothing after wake: keep the last lit level published.
        if (goal) gLastLit = goal;
        gDarkPending = goal == 0;
        publish(goal ? goal : gLastLit);
        return kIOReturnSuccess;
    }
};
#if __has_feature(ptrauth_calls)
FuxiBacklight::MetaClass FuxiBacklight::gMetaClass;
const OSMetaClass * const FuxiBacklight::metaClass = &FuxiBacklight::gMetaClass;
const OSMetaClass * const FuxiBacklight::superClass = &IOService::gMetaClass;
FuxiBacklight::FuxiBacklight(const OSMetaClass *meta) : IOService(meta) {}
FuxiBacklight::~FuxiBacklight() {}
const OSMetaClass *FuxiBacklight::getMetaClass() const
{
    return __atomic_load_n(&gImpersonating, __ATOMIC_ACQUIRE) && gAppleClass ? gAppleClass : &gMetaClass;
}
OSMetaClassConstructorInit(FuxiBacklight, IOService, )
OSDefineDefaultStructors(FuxiBacklight, IOService)
#else
OSDefineMetaClassAndStructors(FuxiBacklight, IOService)
#endif

extern "C" void fuxi_backlight_start(void) {
    IODeviceMemory *memory = IODeviceMemory::withRange(kDsi0, 0x1000);
    gDsiMap = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (memory) memory->release();
    gDsi = gDsiMap ? reinterpret_cast<volatile uint32_t *>(gDsiMap->getVirtualAddress()) : nullptr;
    if (!gDsi) {fail(1, -12); return;}
    native_backlight_stats[0] = 1;
    const uint32_t ctrl = rd(kCtrl), status = rd(kStatus), tpg = rd(kTpgCtrl), intr = rd(kIntCtrl);
    native_backlight_stats[4] = (int32_t)ctrl;
    printf("[fuxi-backlight] DSI0 ctrl=0x%x status=0x%x tpg=0x%x int=0x%x dma_ctrl=0x%x schedule=0x%x\n", ctrl, status, tpg, intr,
           rd(kDmaCtrl), rd(kDmaSchedule));
    if ((ctrl & 5) != 5) {fail(3, (int)ctrl); return;}
    native_backlight_stats[0] = 2;
    FuxiBacklight *backlight = OSTypeAlloc(FuxiBacklight);
    if (!backlight || !backlight->init() || !backlight->attach(IOService::getPlatform()) || !backlight->startBacklight()) {
        if (backlight) backlight->release();
        fail(7, -19); return;
    }
    backlight->release();
}
