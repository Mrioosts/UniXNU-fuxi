// SPDX-License-Identifier: BSD-2-Clause-Patent
// Native in-kernel IOHIDEventService subclass for Xiaomi 13 (fuxi) hardware buttons
// (Power / Volume Up / Volume Down), matching Apple's AppleM68Buttons kernel path:
// registers an independent Built-In Consumer Control (0x0c/0x01) IOHIDEventService and
// dispatches hardware button edges directly via dispatchKeyboardEvent(), bypassing
// virtual IOHIDDevice report descriptors and the touch digitizer's IOHIDEventDriver.
#define _IOKIT_IOHIDEVENT_H
#include <IOKit/hid/IOHIDEventService.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOTimerEventSource.h>
#include <libkern/c++/OSString.h>
#include <kern/clock.h>

static_assert(sizeof(IOHIDEventService) == 0xc8, "V57AP 24A446 IOHIDEventService instance size");

extern "C" {
extern uint64_t mach_continuous_time(void);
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

// IOHIDEvent::_options bit 7 (verified in 24A446 IOHIDEvent::setTimeStamp / keyboardEvent).
constexpr IOOptionBits kHidEventOptionContinuousTime = 0x80u;
constexpr uint32_t kWakePulseHoldMs = 25u;
constexpr uint64_t kWakeCooldownNs = 500000000ULL;
}  // namespace

class FuxiHidButtons : public IOHIDEventService {
    OSDeclareDefaultStructors(FuxiHidButtons)
    IOWorkLoop *buttonLoop = nullptr;
    IOTimerEventSource *wakeReleaseTimer = nullptr;
    OSString *transportStr = nullptr;
    OSString *manufacturerStr = nullptr;
    OSString *productStr = nullptr;
    uint32_t lastMask = 0;
    uint64_t lastWakePulseNs = 0;
    bool wakePulseDown = false;
    bool emittedPowerDown = false;

    static uint64_t nowNs() {
        uint64_t ns = 0;
        absolutetime_to_nanoseconds(mach_continuous_time(), &ns);
        return ns;
    }

    // Must be called exclusively on buttonLoop. Keeps physical Power and synthetic wake
    // pulse state strictly separated so edges always alternate 1-to-1 with zero stuck keys.
    void syncPowerEdge(AbsoluteTime ts) {
        const bool wantPowerDown = ((lastMask & kMaskPower) != 0u) || wakePulseDown;
        if (wantPowerDown != emittedPowerDown) {
            emittedPowerDown = wantPowerDown;
            dispatchKeyboardEvent(ts, kUsagePageConsumer, kUsagePower,
                                  wantPowerDown ? 1u : 0u, kHidEventOptionContinuousTime);
            fuxi_buttons_hid_events = fuxi_buttons_hid_events + 1;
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
        const AbsoluteTime ts = mach_continuous_time();
        if (changed & kMaskPower) {
            self->syncPowerEdge(ts);
        }
        static const struct {
            uint32_t bit;
            uint32_t usage;
        } kVolumeButtons[] = {
            {kMaskVolumeUp, kUsageVolumeUp},
            {kMaskVolumeDown, kUsageVolumeDown},
        };
        for (const auto &entry : kVolumeButtons) {
            if (changed & entry.bit) {
                const UInt32 down = (next & entry.bit) ? 1u : 0u;
                self->dispatchKeyboardEvent(ts, kUsagePageConsumer, entry.usage,
                                            down, kHidEventOptionContinuousTime);
                fuxi_buttons_hid_events = fuxi_buttons_hid_events + 1;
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
        self->syncPowerEdge(mach_continuous_time());
        self->wakeReleaseTimer->setTimeoutMS(kWakePulseHoldMs);
        if (accepted) *accepted = true;
        return kIOReturnSuccess;
    }

    static void wakeReleaseTimerFired(OSObject *owner, IOTimerEventSource *) {
        FuxiHidButtons *self = OSDynamicCast(FuxiHidButtons, owner);
        if (!self || !self->wakePulseDown) return;
        self->wakePulseDown = false;
        self->syncPowerEdge(mach_continuous_time());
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
        buttonLoop = IOWorkLoop::workLoop();
        if (!buttonLoop) return false;
        wakeReleaseTimer = IOTimerEventSource::timerEventSource(this, &FuxiHidButtons::wakeReleaseTimerFired);
        if (!wakeReleaseTimer || buttonLoop->addEventSource(wakeReleaseTimer) != kIOReturnSuccess) {
            OSSafeReleaseNULL(wakeReleaseTimer);
            return false;
        }
        transportStr = OSString::withCString("SPMI");
        manufacturerStr = OSString::withCString("Xiaomi");
        productStr = OSString::withCString("Fuxi Hardware Buttons");
        if (!transportStr || !manufacturerStr || !productStr) return false;
        // Built-In must be published before IOHIDEventService::start() checks HIDRM state.
        setProperty("Built-In", kOSBooleanTrue);
        setProperty("UseMachContinuousTime", kOSBooleanTrue);
        return true;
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
