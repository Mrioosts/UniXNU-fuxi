// SPDX-License-Identifier: BSD-2-Clause-Patent
// Native in-kernel IOHIDEventService subclass for Xiaomi 13 (fuxi) hardware buttons
// (Power / Volume Up / Volume Down), matching Apple's AppleM68Buttons kernel path:
// registers an independent Built-In Consumer Control (0x0c/0x01) IOHIDEventService,
// publishes DeviceUsagePairs / ButtonUsagePairs, implements copyEvent / copyMatchingEvent,
// and dispatches hardware button edges directly via dispatchKeyboardEvent(), bypassing
// virtual IOHIDDevice report descriptors and the touch digitizer's IOHIDEventDriver.
#include <IOKit/hid/IOHIDEventService.h>
#include <IOKit/hid/IOHIDEvent.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOTimerEventSource.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <kern/clock.h>

static_assert(sizeof(IOHIDEventService) == 0xc8, "V57AP 24A446 IOHIDEventService instance size");

extern "C" {
void fuxi_buttons_set_sink(void (*sink)(void *, uint32_t), void *context);
volatile uint32_t fuxi_buttons_hid_events;
volatile uint32_t fuxi_buttons_wake_pulses;
}

class FuxiHidButtons;
static FuxiHidButtons *volatile gHidButtonsInstance = nullptr;

namespace {
constexpr uint32_t kUsagePageConsumer = 0x0cu;
constexpr uint32_t kUsageConsumerControl = 0x01u;
constexpr uint32_t kUsagePower = 0x30u;
constexpr uint32_t kUsageVolumeUp = 0xe9u;
constexpr uint32_t kUsageVolumeDown = 0xeau;

constexpr uint32_t kMaskPower = 1u << 1;
constexpr uint32_t kMaskVolumeUp = 1u << 2;
constexpr uint32_t kMaskVolumeDown = 1u << 3;

constexpr IOHIDEventType kEventTypeKeyboard = 3u;
constexpr unsigned kButtonSlotPower = 0u;
constexpr unsigned kButtonSlotVolumeUp = 1u;
constexpr unsigned kButtonSlotVolumeDown = 2u;
constexpr unsigned kButtonSlotCount = 3u;

// Stock AppleM68Buttons passes mach_absolute_time() and options = 0u to dispatchKeyboardEvent();
// passing 0x80 sets kIOHIDEventPhaseCancelled bits in keyboard event data and drops Volume keys.
constexpr IOOptionBits kHidKeyboardEventOptions = 0u;
constexpr uint32_t kWakePulseHoldMs = 25u;
constexpr uint64_t kWakeCooldownNs = 500000000ULL;

OSDictionary *makeUsagePairDict(uint32_t page, uint32_t usage) {
    OSDictionary *dict = OSDictionary::withCapacity(2);
    if (!dict) return nullptr;
    OSNumber *pageNum = OSNumber::withNumber(page, 32);
    OSNumber *usageNum = OSNumber::withNumber(usage, 32);
    bool ok = pageNum && usageNum &&
              dict->setObject("DeviceUsagePage", pageNum) &&
              dict->setObject("DeviceUsage", usageNum);
    OSSafeReleaseNULL(pageNum);
    OSSafeReleaseNULL(usageNum);
    if (!ok) {
        dict->release();
        return nullptr;
    }
    return dict;
}

int usageToButtonSlot(uint32_t usage) {
    if (usage == kUsagePower) return static_cast<int>(kButtonSlotPower);
    if (usage == kUsageVolumeUp) return static_cast<int>(kButtonSlotVolumeUp);
    if (usage == kUsageVolumeDown) return static_cast<int>(kButtonSlotVolumeDown);
    return -1;
}
}  // namespace

class FuxiHidButtons : public IOHIDEventService {
    OSDeclareDefaultStructors(FuxiHidButtons)
    IOWorkLoop *buttonLoop = nullptr;
    IOTimerEventSource *wakeReleaseTimer = nullptr;
    IOLock *stateLock = nullptr;
    OSString *transportStr = nullptr;
    OSString *manufacturerStr = nullptr;
    OSString *productStr = nullptr;
    IOHIDEvent *lastButtonEvents[kButtonSlotCount] = {};
    int activeDispatchSlot = -1;
    int lastAnySlot = -1;
    uint32_t lastMask = 0;
    uint32_t publishedMask = 0;
    uint64_t lastWakePulseNs = 0;
    bool wakePulseDown = false;
    bool emittedPowerDown = false;

    static uint64_t nowNs() {
        uint64_t ns = 0;
        absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
        return ns;
    }

    void emitButtonEdge(AbsoluteTime ts, unsigned slot, uint32_t usage, UInt32 down) {
        activeDispatchSlot = static_cast<int>(slot);
        dispatchKeyboardEvent(ts, kUsagePageConsumer, usage, down, kHidKeyboardEventOptions);
        activeDispatchSlot = -1;
        fuxi_buttons_hid_events = fuxi_buttons_hid_events + 1;
    }

    // Must be called exclusively on buttonLoop. Keeps physical Power and synthetic wake
    // pulse state strictly separated so edges always alternate 1-to-1 with zero stuck keys.
    void syncPowerEdge(AbsoluteTime ts) {
        const bool wantPowerDown = ((lastMask & kMaskPower) != 0u) || wakePulseDown;
        if (wantPowerDown != emittedPowerDown) {
            emittedPowerDown = wantPowerDown;
            if (stateLock) {
                IOLockLock(stateLock);
                if (wantPowerDown) publishedMask |= kMaskPower;
                else publishedMask &= ~kMaskPower;
                IOLockUnlock(stateLock);
            }
            emitButtonEdge(ts, kButtonSlotPower, kUsagePower, wantPowerDown ? 1u : 0u);
        }
    }

    static void buttonNotify(void *context, uint32_t mask) {
        FuxiHidButtons *self = static_cast<FuxiHidButtons *>(context);
        if (self && self->buttonLoop) {
            self->buttonLoop->runAction(
                &FuxiHidButtons::buttonAction, self,
                reinterpret_cast<void *>(static_cast<uintptr_t>(mask)));
        }
    }

    static IOReturn buttonAction(OSObject *owner, void *arg0, void *, void *, void *) {
        FuxiHidButtons *self = OSDynamicCast(FuxiHidButtons, owner);
        if (!self) return kIOReturnSuccess;
        const uint32_t next = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(arg0)) &
                              (kMaskPower | kMaskVolumeUp | kMaskVolumeDown);
        const uint32_t changed = next ^ self->lastMask;
        if (!changed) return kIOReturnSuccess;
        self->lastMask = next;
        const AbsoluteTime ts = mach_absolute_time();
        if (changed & kMaskPower) {
            self->syncPowerEdge(ts);
        }
        static const struct {
            uint32_t bit;
            uint32_t usage;
            unsigned slot;
        } kVolumeButtons[] = {
            {kMaskVolumeUp, kUsageVolumeUp, kButtonSlotVolumeUp},
            {kMaskVolumeDown, kUsageVolumeDown, kButtonSlotVolumeDown},
        };
        for (const auto &entry : kVolumeButtons) {
            if (changed & entry.bit) {
                const UInt32 down = (next & entry.bit) ? 1u : 0u;
                if (self->stateLock) {
                    IOLockLock(self->stateLock);
                    if (down) self->publishedMask |= entry.bit;
                    else self->publishedMask &= ~entry.bit;
                    IOLockUnlock(self->stateLock);
                }
                self->emitButtonEdge(ts, entry.slot, entry.usage, down);
            }
        }
        return kIOReturnSuccess;
    }

    static IOReturn wakePulseStartAction(OSObject *owner, void *arg0, void *, void *, void *) {
        FuxiHidButtons *self = OSDynamicCast(FuxiHidButtons, owner);
        bool *accepted = static_cast<bool *>(arg0);
        if (accepted) *accepted = false;
        if (!self || !self->wakeReleaseTimer) return kIOReturnError;
        if (self->wakePulseDown || (self->lastMask & kMaskPower) != 0u) return kIOReturnBusy;
        const uint64_t now = nowNs();
        if (self->lastWakePulseNs != 0ULL && now >= self->lastWakePulseNs &&
            (now - self->lastWakePulseNs) < kWakeCooldownNs) {
            return kIOReturnBusy;
        }
        self->wakePulseDown = true;
        self->lastWakePulseNs = now;
        fuxi_buttons_wake_pulses = fuxi_buttons_wake_pulses + 1;
        self->syncPowerEdge(mach_absolute_time());
        self->wakeReleaseTimer->setTimeoutMS(kWakePulseHoldMs);
        if (accepted) *accepted = true;
        return kIOReturnSuccess;
    }

    static void wakeReleaseTimerFired(OSObject *owner, IOTimerEventSource *) {
        FuxiHidButtons *self = OSDynamicCast(FuxiHidButtons, owner);
        if (!self || !self->wakePulseDown) return;
        self->wakePulseDown = false;
        self->syncPowerEdge(mach_absolute_time());
    }

public:
    bool emitWakePulse() {
        if (!buttonLoop || !wakeReleaseTimer) return false;
        bool accepted = false;
        (void)buttonLoop->runAction(&FuxiHidButtons::wakePulseStartAction, this, &accepted);
        return accepted;
    }

    IOWorkLoop *getWorkLoop() const override { return buttonLoop; }

    bool handleStart(IOService *provider) override {
        if (!IOHIDEventService::handleStart(provider)) return false;
        stateLock = IOLockAlloc();
        buttonLoop = IOWorkLoop::workLoop();
        if (!stateLock || !buttonLoop) return false;
        wakeReleaseTimer = IOTimerEventSource::timerEventSource(this, &FuxiHidButtons::wakeReleaseTimerFired);
        if (!wakeReleaseTimer || buttonLoop->addEventSource(wakeReleaseTimer) != kIOReturnSuccess) {
            OSSafeReleaseNULL(wakeReleaseTimer);
            return false;
        }
        transportStr = OSString::withCString("SPMI");
        manufacturerStr = OSString::withCString("Xiaomi");
        productStr = OSString::withCString("Fuxi Hardware Buttons");
        if (!transportStr || !manufacturerStr || !productStr) return false;
        // Publish stock V57AP AppleM68Buttons properties before IOHIDEventService::start() checks HIDRM state.
        setProperty("Built-In", kOSBooleanTrue);
        setProperty("HIDDefaultBehavior", kOSBooleanTrue);
        setProperty("PrimaryUsagePage", static_cast<unsigned long long>(kUsagePageConsumer), 32);
        setProperty("PrimaryUsage", static_cast<unsigned long long>(kUsageConsumerControl), 32);
        if (OSArray *devPairs = OSArray::withCapacity(1)) {
            if (OSDictionary *pair = makeUsagePairDict(kUsagePageConsumer, kUsageConsumerControl)) {
                devPairs->setObject(pair);
                pair->release();
            }
            setProperty("DeviceUsagePairs", devPairs);
            devPairs->release();
        }
        if (OSArray *btnPairs = OSArray::withCapacity(kButtonSlotCount)) {
            static const uint32_t kUsages[kButtonSlotCount] = {
                kUsagePower, kUsageVolumeUp, kUsageVolumeDown
            };
            for (uint32_t usage : kUsages) {
                if (OSDictionary *pair = makeUsagePairDict(kUsagePageConsumer, usage)) {
                    btnPairs->setObject(pair);
                    pair->release();
                }
            }
            setProperty("ButtonUsagePairs", btnPairs);
            btnPairs->release();
        }
        return true;
    }

    void dispatchEvent(IOHIDEvent *event, IOOptionBits options = 0) override {
        if (event && stateLock && activeDispatchSlot >= 0 &&
            activeDispatchSlot < static_cast<int>(kButtonSlotCount)) {
            event->retain();
            IOLockLock(stateLock);
            IOHIDEvent *prev = lastButtonEvents[activeDispatchSlot];
            lastButtonEvents[activeDispatchSlot] = event;
            lastAnySlot = activeDispatchSlot;
            IOLockUnlock(stateLock);
            OSSafeReleaseNULL(prev);
        }
        IOHIDEventService::dispatchEvent(event, options);
    }

    IOHIDEvent *copyEvent(IOHIDEventType type, IOHIDEvent *matching, IOOptionBits options) override {
        if (type != kEventTypeKeyboard) {
            return IOHIDEventService::copyEvent(type, matching, options);
        }
        if (IOHIDEvent *base = IOHIDEventService::copyEvent(type, matching, options)) {
            return base;
        }
        if (!stateLock) return nullptr;
        IOHIDEvent *result = nullptr;
        IOLockLock(stateLock);
        static const struct {
            uint32_t bit;
            unsigned slot;
        } kPriority[kButtonSlotCount] = {
            {kMaskPower, kButtonSlotPower},
            {kMaskVolumeUp, kButtonSlotVolumeUp},
            {kMaskVolumeDown, kButtonSlotVolumeDown},
        };
        for (const auto &entry : kPriority) {
            if ((publishedMask & entry.bit) && lastButtonEvents[entry.slot]) {
                result = lastButtonEvents[entry.slot];
                result->retain();
                break;
            }
        }
        if (!result && lastAnySlot >= 0 && lastAnySlot < static_cast<int>(kButtonSlotCount) &&
            lastButtonEvents[lastAnySlot]) {
            result = lastButtonEvents[lastAnySlot];
            result->retain();
        }
        IOLockUnlock(stateLock);
        return result;
    }

    IOHIDEvent *copyMatchingEvent(OSDictionary *matching) override {
        int requestedSlot = -1;
        if (matching) {
            if (OSNumber *evType = OSDynamicCast(OSNumber, matching->getObject("EventType"))) {
                if (evType->unsigned32BitValue() != kEventTypeKeyboard) return nullptr;
            }
            if (OSNumber *page = OSDynamicCast(OSNumber, matching->getObject("UsagePage"))) {
                if (page->unsigned32BitValue() != kUsagePageConsumer) return nullptr;
            }
            if (OSNumber *usage = OSDynamicCast(OSNumber, matching->getObject("Usage"))) {
                requestedSlot = usageToButtonSlot(usage->unsigned32BitValue());
                if (requestedSlot < 0) return nullptr;
            }
        }
        if (requestedSlot >= 0) {
            if (!stateLock) return nullptr;
            IOHIDEvent *result = nullptr;
            IOLockLock(stateLock);
            if (lastButtonEvents[requestedSlot]) {
                result = lastButtonEvents[requestedSlot];
                result->retain();
            }
            IOLockUnlock(stateLock);
            return result;
        }
        return copyEvent(kEventTypeKeyboard, nullptr, 0u);
    }

    void handleStop(IOService *provider) override {
        __atomic_store_n(&gHidButtonsInstance, nullptr, __ATOMIC_RELEASE);
        fuxi_buttons_set_sink(nullptr, nullptr);
        if (wakeReleaseTimer) {
            wakeReleaseTimer->cancelTimeout();
            if (buttonLoop) buttonLoop->removeEventSource(wakeReleaseTimer);
            OSSafeReleaseNULL(wakeReleaseTimer);
        }
        IOHIDEventService::handleStop(provider);
    }

    bool start(IOService *provider) override {
        if (!IOHIDEventService::start(provider)) return false;
        __atomic_store_n(&gHidButtonsInstance, this, __ATOMIC_RELEASE);
        fuxi_buttons_set_sink(&FuxiHidButtons::buttonNotify, this);
        return true;
    }

    OSString *getTransport() override { return transportStr; }
    OSString *getManufacturer() override { return manufacturerStr; }
    OSString *getProduct() override { return productStr; }
    UInt32 getPrimaryUsagePage() override { return kUsagePageConsumer; }
    UInt32 getPrimaryUsage() override { return kUsageConsumerControl; }

    void free() override {
        for (unsigned i = 0; i < kButtonSlotCount; ++i) {
            OSSafeReleaseNULL(lastButtonEvents[i]);
        }
        if (stateLock) {
            IOLockFree(stateLock);
            stateLock = nullptr;
        }
        OSSafeReleaseNULL(wakeReleaseTimer);
        OSSafeReleaseNULL(productStr);
        OSSafeReleaseNULL(manufacturerStr);
        OSSafeReleaseNULL(transportStr);
        OSSafeReleaseNULL(buttonLoop);
        IOHIDEventService::free();
    }
};

OSDefineMetaClassAndStructors(FuxiHidButtons, IOHIDEventService)

extern "C" IOService *fuxi_hid_buttons_allocate(void) {
    return new FuxiHidButtons;
}

extern "C" void fuxi_hid_send_wake_pulse(void) {
    FuxiHidButtons *inst = __atomic_load_n(&gHidButtonsInstance, __ATOMIC_ACQUIRE);
    if (inst) {
        (void)inst->emitWakePulse();
    }
}
