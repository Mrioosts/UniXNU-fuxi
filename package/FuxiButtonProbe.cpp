// SPDX-License-Identifier: BSD-2-Clause-Patent
// fuxi (Xiaomi 13, SM8550) port of UniXNU-sheng 516a780 package/ButtonProbe.cpp: same PMK8550 PON / PM8550 GPIO 6 layout, boot argument
// buttons=1 (docs/zh/porting/input.md section 4); [fuxi-buttons] log lines are the probes.
// Power and volume buttons of Xiaomi 13 (boot argument buttons=1), delivered directly to our native in-kernel
// IOHIDEventService subclass (FuxiHidButtons.cpp) as Consumer Power (0x30), Volume Increment (0xe9), and Volume Decrement (0xea).
// The devicetree facts: power is the PMK8550 PON (SPMI SID 0, peripheral 0x13, interrupt 7 "pwrkey"), volume down its RESIN (interrupt 6),
// volume up the PM8550 GPIO 6 (SID 1, peripheral 0x8d, active low with a pull-up, gpio-keys). All three are PMIC peripheral interrupts the
// SPMI arbiter (spmi@c400000, EE 0) gathers into its "periph_irq", PDC pin 1, which the PDC forwards as SPI 481 (qcom,pdc-ranges 0 -> 480).
// Register layout as the mainline spmi-pmic-arb (version 7) and qcom-pdc (version 3.2: the enable bit sits in IRQ_i_CFG) drivers use it:
// per APID in the "chnls" window +0x100 ACC_ENABLE, +0x104 IRQ_STATUS, +0x108 IRQ_CLEAR; the owner's accumulated status words at "intr" +
// 0x1000 * EE + 4 * word; in the peripheral 0x10 RT_STS, 0x11 SET_TYPE, 0x12 POLARITY_HIGH, 0x13 POLARITY_LOW, 0x14 LATCHED_CLR, 0x15 EN_SET.
// The interrupt handler acknowledges and wakes one thread; the thread reads the three levels and reports a change. Nothing polls.
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
extern "C" {
#include "BootResetCore.h"
}

extern "C" int armcpu_spi_attach(uint32_t, bool, void (*)(void *), void *, uint32_t *, uint64_t *) __attribute__((weak_import));
extern "C" int armcpu_spi_mask(uint32_t, bool) __attribute__((weak_import));
extern "C" volatile uint32_t native_legacy_panel_off __attribute__((weak_import));
extern "C" void fuxi_cpufreq_display_power(bool on);
extern "C" void fuxi_gpu_display_power(bool on);
extern "C" void fuxi_wifi_display_power(bool on);
// [0] stage (1 mapped, 2 configured, 3 armed, other negatives: the step that failed), [1] interrupts, [2] reports, [3] pressed mask,
// [4] power APID, [5] GPIO APID, [6] storm throttles / deferred ISR clears, [7] PDC version, [8] last error, [9] spurious/other interrupts
extern "C" {volatile int32_t native_buttons_stats[10];}

namespace {
constexpr uint64_t kCore = 0xc400000, kObsrvr = 0xc440000, kChnls = 0xc500000, kIntr = 0xc4c0000, kCnfg = 0xc42d000, kPdc = 0xb220000;
constexpr uint32_t kPonPpid = 0x013, kGpioPpid = 0x18d;
constexpr uint8_t kPowerBit = 1u << 7, kResinBit = 1u << 6, kGpioBit = 1u << 0;
constexpr uint32_t kAccEnable = 0x100, kIrqStatus = 0x104, kIrqClear = 0x108;
constexpr uint8_t kRtSts = 0x10, kSetType = 0x11, kPolHigh = 0x12, kPolLow = 0x13, kLatchedClr = 0x14, kEnSet = 0x15;
constexpr uint32_t kPdcPin = 1, kSpi = 481, kPdcVersion = 0x1000, kPdcCfg = 0x110, kPdcEnableBank = 0x10;
// Report 2 bits (NativeHidInput): 1 Power, 2 Volume Increment, 3 Volume Decrement.
constexpr uint32_t kReportPower = 1u << 1, kReportVolumeUp = 1u << 2, kReportVolumeDown = 1u << 3;

struct Window {IOMemoryMap *map; volatile uint32_t *va;};
Window gCore, gCnfg, gObs, gChn, gIntr, gPdc;
br_arbiter gArb;
int gPon = -1, gGpio = -1;
uint32_t gApids;
volatile uint32_t gEvents;
// Report bits of the buttons whose interrupt fired since the thread last looked (both edges), so a press released before the thread
// runs is still reported (fuxi: the thread can be late under load; a level read alone lost short power presses).
volatile uint32_t gEdges;
// Bounded primary-ISR SPMI write state: if an SPMI write to LATCHED_CLR does not complete within kIsrSpmiPolls,
// we mask ONLY that button APID's ACC_ENABLE and defer completion to buttonsThread (never 100,000-iteration spin in ISR).
constexpr unsigned kIsrSpmiPolls = 64u;
constexpr uint32_t kDeferPon = 1u << 0, kDeferGpio = 1u << 1;
volatile uint32_t gDeferredMask;
volatile uint32_t gDeferredPonBits;
volatile uint32_t gDeferredGpioBits;
// Time-windowed shared SPI 481 storm limiter: temporarily throttles the shared SPMI EE 0 line on a real
// unhandled burst (> kBurstLimit within 10 ms) and automatically re-enables it in buttonsThread without
// ever permanently masking PDC Pin 1 or killing power/volume buttons.
constexpr uint32_t kBurstLimit = 128u;
uint64_t gBurstWindowAbs;
uint64_t gBurstStartAbs;
uint32_t gBurstUnhandled;
volatile uint32_t gIrqThrottled;
uint32_t gPdcVersion;
uint32_t gMissed;
void (*volatile gSink)(void *, uint32_t);
void *volatile gSinkContext;

struct SleepSavedApid {
    uint16_t apid;
    uint32_t accEnable;
};
constexpr uint32_t kMaxSleepSavedApids = 128u;
SleepSavedApid gSleepSavedApids[kMaxSleepSavedApids];
uint32_t gSleepSavedCount = 0u;

void cleanCacheRange(const void *addr, size_t len) {
    uint64_t ctr = 0;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    const uintptr_t line = static_cast<uintptr_t>(4u) << ((ctr >> 16) & 15u);
    const uintptr_t start = reinterpret_cast<uintptr_t>(addr) & ~(line - 1u);
    const uintptr_t end = reinterpret_cast<uintptr_t>(addr) + len;
    for (uintptr_t p = start; p < end; p += line) {
        __asm__ volatile("dc cvac, %0" :: "r"(p) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

bool isEe0IrqOwned(uint32_t apid) {
    if (!gCore.va || !gCnfg.va || apid >= gApids) return false;
    const uint32_t map = gCore.va[(BR_APID_MAP + 4u * apid) / 4u];
    if (!map || !((map >> 24) & 1u)) return false;
    return (gCnfg.va[(BR_CNFG_OWNER + 4u * apid) / 4u] & 7u) == gArb.ee;
}

volatile uint32_t *apidReg(int apid, uint32_t reg) {return gChn.va + (BR_CHNL_APID_STRIDE * static_cast<uint32_t>(apid) + reg) / 4u;}

void saveAndMaskSleepApid(uint32_t apid) {
    if (!gChn.va || apid >= gApids) return;
    volatile uint32_t *accReg = apidReg(static_cast<int>(apid), kAccEnable);
    const uint32_t acc = *accReg;
    if (!(acc & 1u)) return;
    bool alreadySaved = false;
    for (uint32_t k = 0; k < gSleepSavedCount; ++k) {
        if (gSleepSavedApids[k].apid == static_cast<uint16_t>(apid)) {
            alreadySaved = true;
            break;
        }
    }
    if (!alreadySaved && gSleepSavedCount < kMaxSleepSavedApids) {
        gSleepSavedApids[gSleepSavedCount].apid = static_cast<uint16_t>(apid);
        gSleepSavedApids[gSleepSavedCount].accEnable = acc;
        ++gSleepSavedCount;
    }
    *accReg = 0u;
}

bool isPanelOffNow() {
    return (&native_legacy_panel_off != nullptr) &&
           (__atomic_load_n(&native_legacy_panel_off, __ATOMIC_ACQUIRE) != 0u);
}

void setPdcPinEnabled(bool enable) {
    if (!gPdc.va) return;
    if (gPdcVersion >= 0x30200u) {
        gPdc.va[(kPdcCfg + 4u * kPdcPin) / 4u] = enable ? ((1u << 3) | 4u) : 4u;
    } else {
        gPdc.va[(kPdcCfg + 4u * kPdcPin) / 4u] = 4u;
        const uint32_t idx = (kPdcEnableBank + 4u * (kPdcPin / 32u)) / 4u;
        const uint32_t bit = 1u << (kPdcPin % 32u);
        if (enable) gPdc.va[idx] = gPdc.va[idx] | bit;
        else gPdc.va[idx] = gPdc.va[idx] & ~bit;
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

void setSharedSpiMasked(bool masked) {
    if (&armcpu_spi_mask) {
        (void)armcpu_spi_mask(32u + kSpi, masked);
    } else {
        setPdcPinEnabled(!masked);
    }
}

int brWrite8Bounded(volatile uint32_t *chn, int apid, uint8_t byteAddr, uint8_t value, unsigned maxPolls) {
    volatile uint32_t *ch = chn + (BR_CHNL_APID_STRIDE * static_cast<uint32_t>(apid)) / 4u;
    ch[BR_WDATA0 / 4u] = value;
    ch[BR_CMD / 4u] = br_cmd(BR_OP_EXT_WRITEL, byteAddr, 0);
    for (unsigned n = 0; n < maxPolls; ++n) {
        const uint32_t st = ch[BR_STATUS / 4u];
        if (st & BR_STATUS_DONE) return (st & BR_STATUS_ERRORS) ? 2 : 0;
    }
    return 1;
}

void finishDeferredApid(int apid, uint32_t deferFlag, volatile uint32_t *pendingBitsVar) {
    if (apid < 0 || !(__atomic_load_n(&gDeferredMask, __ATOMIC_ACQUIRE) & deferFlag)) return;
    const uint8_t bits = static_cast<uint8_t>(__atomic_exchange_n(pendingBitsVar, 0u, __ATOMIC_ACQ_REL));
    volatile uint32_t *ch = gChn.va + (BR_CHNL_APID_STRIDE * static_cast<uint32_t>(apid)) / 4u;
    const int waitRc = br_wait(ch);
    if (waitRc != 0 && bits) {
        (void)br_write8(gChn.va, apid, kLatchedClr, bits);
    }
    if (bits) *apidReg(apid, kIrqClear) = bits;
    __atomic_fetch_and(&gDeferredMask, ~deferFlag, __ATOMIC_RELEASE);
    *apidReg(apid, kAccEnable) = 1u;
    __asm__ volatile("dsb sy" ::: "memory");
}

bool mapWindow(Window &w, uint64_t base, uint64_t size) {
    IODeviceMemory *memory = IODeviceMemory::withRange(base, size);
    w.map = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (memory) memory->release();
    w.va = w.map ? reinterpret_cast<volatile uint32_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}
void fail(int step, int error) {native_buttons_stats[8] = error; native_buttons_stats[0] = -step; printf("[fuxi-buttons] setup failed step=%d error=%d\n", step, error);}

// The APID that serves ppid with its interrupts owned by this EE, as the mainline driver chooses it; -1 when there is none.
int findApid(uint32_t ppid) {
    int found = -1;
    for (uint32_t i = 0; i < gApids; ++i) {
        uint32_t map = gCore.va[(BR_APID_MAP + 4 * i) / 4];
        if (!map || ((map >> 8) & 0xfff) != ppid) continue;
        const bool irqOwner = (map >> 24) & 1;
        if (irqOwner && (gCnfg.va[(BR_CNFG_OWNER + 4 * i) / 4] & 7u) == gArb.ee) found = (int)i;
    }
    return found;
}
// Both edges of the given interrupt bits, latched state cleared, then enabled in the peripheral.
int armPeripheral(int apid, uint8_t bits) {
    uint8_t type = 0, high = 0, low = 0;
    int rc = br_read8(gObs.va, &gArb, apid, kSetType, &type);
    if (!rc) rc = br_read8(gObs.va, &gArb, apid, kPolHigh, &high);
    if (!rc) rc = br_read8(gObs.va, &gArb, apid, kPolLow, &low);
    if (!rc) rc = br_write8(gChn.va, apid, kSetType, type | bits);
    if (!rc) rc = br_write8(gChn.va, apid, kPolHigh, high | bits);
    if (!rc) rc = br_write8(gChn.va, apid, kPolLow, low | bits);
    if (!rc) rc = br_write8(gChn.va, apid, kLatchedClr, bits);
    if (!rc) rc = br_write8(gChn.va, apid, kEnSet, bits);
    if (!rc) *apidReg(apid, kAccEnable) = 1;
    return rc;
}

// Primary interrupt context: inspect and acknowledge ONLY the owned button APIDs (PMK8550 PON and PM8550 GPIO 6)
// and their specific button bits. Never clear or mask unrelated SPMI EE 0 peripherals (charger, battery, RTC, haptics).
bool handleButtonApid(int apid, uint8_t bitMask, uint32_t deferFlag, volatile uint32_t *pendingBitsVar, uint32_t *edgesOut) {
    if (apid < 0 || static_cast<uint32_t>(apid) >= gApids) return false;
    if (__atomic_load_n(&gDeferredMask, __ATOMIC_ACQUIRE) & deferFlag) return false;
    const uint32_t word = static_cast<uint32_t>(apid) / 32u;
    const uint32_t bit = 1u << (static_cast<uint32_t>(apid) % 32u);
    if (!(gIntr.va[word] & bit)) return false;
    const uint32_t status = *apidReg(apid, kIrqStatus) & static_cast<uint32_t>(bitMask);
    if (!status) return false;
    *apidReg(apid, kIrqClear) = status;
    // Bounded short spin in primary ISR: if the SPMI write to LATCHED_CLR does not finish immediately,
    // mask ONLY this button APID and let buttonsThread finish the transaction without blocking IRQs.
    if (brWrite8Bounded(gChn.va, apid, kLatchedClr, static_cast<uint8_t>(status), kIsrSpmiPolls) != 0) {
        *apidReg(apid, kAccEnable) = 0u;
        __atomic_fetch_or(pendingBitsVar, status, __ATOMIC_RELEASE);
        __atomic_fetch_or(&gDeferredMask, deferFlag, __ATOMIC_RELEASE);
        native_buttons_stats[6] = native_buttons_stats[6] + 1;
    }
    if (apid == gPon) {
        if (status & kPowerBit) *edgesOut |= kReportPower;
        if (status & kResinBit) *edgesOut |= kReportVolumeDown;
    } else if (status & kGpioBit) {
        *edgesOut |= kReportVolumeUp;
    }
    return true;
}

void buttonsIrq(void *) {
    uint32_t edges = 0;
    bool ours = handleButtonApid(gPon, kPowerBit | kResinBit, kDeferPon, &gDeferredPonBits, &edges);
    if (handleButtonApid(gGpio, kGpioBit, kDeferGpio, &gDeferredGpioBits, &edges)) ours = true;
    if (edges) __atomic_fetch_or(&gEdges, edges, __ATOMIC_RELEASE);
    __asm__ volatile("dsb sy" ::: "memory");
    if (!ours) {
        native_buttons_stats[9] = native_buttons_stats[9] + 1;
        // Time-windowed rate limiter for shared SPMI EE 0 SPI 481: occasional interrupts from other PMIC
        // peripherals (haptics/charger/flash/RTC/ADC) never accumulate into a kill. Only a sustained burst
        // (>= kBurstLimit unhandled IRQs within 10 ms) temporarily masks SPI 481 and wakes buttonsThread to
        // back off briefly and re-arm, so power & volume buttons are NEVER permanently disabled.
        const uint64_t now = mach_absolute_time();
        if (!gBurstStartAbs || now - gBurstStartAbs > gBurstWindowAbs) {
            gBurstStartAbs = now;
            gBurstUnhandled = 1u;
        } else if (++gBurstUnhandled >= kBurstLimit) {
            gBurstUnhandled = 0u;
            gBurstStartAbs = 0u;
            setSharedSpiMasked(true);
            native_buttons_stats[6] = native_buttons_stats[6] + 1;
            __atomic_store_n(&gIrqThrottled, 1u, __ATOMIC_RELEASE);
            __atomic_fetch_add(&gEvents, 1u, __ATOMIC_RELEASE);
            thread_wakeup((event_t)&gEvents);
        }
        return;
    }
    gBurstUnhandled = 0u;
    gBurstStartAbs = 0u;
    native_buttons_stats[1] = native_buttons_stats[1] + 1;
    __atomic_fetch_add(&gEvents, 1, __ATOMIC_RELEASE);
    thread_wakeup((event_t)&gEvents);
}

uint32_t pressed() {
    uint8_t pon = 0, gpio = 0xff;
    uint32_t mask = 0;
    if (!br_read8(gObs.va, &gArb, gPon, kRtSts, &pon)) {
        if (pon & kPowerBit) mask |= kReportPower;
        if (pon & kResinBit) mask |= kReportVolumeDown;
    }
    if (gGpio >= 0 && !br_read8(gObs.va, &gArb, gGpio, kRtSts, &gpio) && !(gpio & kGpioBit)) mask |= kReportVolumeUp;
    return mask;
}

bool setup() {
    gArb.ee = 0;
    if (!mapWindow(gCore, kCore, 0x3000) || !mapWindow(gCnfg, kCnfg, 0x4000) || !mapWindow(gIntr, kIntr, 0x1000) || !mapWindow(gPdc, kPdc, 0x2000)) {
        fail(1, -12); return false;
    }
    gArb.core = gCore.va; gArb.cnfg = gCnfg.va;
    const uint32_t version = gCore.va[0];
    gApids = gCore.va[BR_FEATURES / 4] & BR_FEATURES_APIDS_MASK;
    if (version < BR_VERSION_V7_MIN || version >= BR_VERSION_V8_MIN || !gApids || gApids > 1024) {fail(2, (int)version); return false;}
    if (!mapWindow(gObs, kObsrvr, ((uint64_t)BR_OBS_APID_STRIDE * gApids + 0xfff) & ~0xfffull) ||
        !mapWindow(gChn, kChnls, (uint64_t)BR_CHNL_APID_STRIDE * gApids)) {fail(3, -12); return false;}
    native_buttons_stats[0] = 1;
    gPon = findApid(kPonPpid); gGpio = findApid(kGpioPpid);
    native_buttons_stats[4] = gPon; native_buttons_stats[5] = gGpio;
    if (gPon < 0) {fail(4, -2); return false;}
    int rc = armPeripheral(gPon, kPowerBit | kResinBit);
    if (!rc && gGpio >= 0) rc = armPeripheral(gGpio, kGpioBit);
    if (rc) {fail(5, rc); return false;}
    // PDC pin 1: level high, enabled.
    gPdcVersion = gPdc.va[kPdcVersion / 4];
    native_buttons_stats[7] = (int32_t)gPdcVersion;
    nanoseconds_to_absolutetime(10000000ULL, &gBurstWindowAbs);
    setPdcPinEnabled(true);
    native_buttons_stats[0] = 2;
    if (!armcpu_spi_attach) {fail(6, -78); return false;}
    // The probe runs before the interrupt controller driver has started (int-228: kIOReturnNotReady at 4 s), so wait for it, up to a minute.
    for (unsigned tries = 0;; ++tries) {
        rc = armcpu_spi_attach(32 + kSpi, false, buttonsIrq, nullptr, nullptr, nullptr);
        if (rc != kIOReturnNotReady || tries == 240) break;
        IOSleep(250);
    }
    if (rc) {fail(6, rc); return false;}
    native_buttons_stats[0] = 3;
    printf("[fuxi-buttons] armed: arbiter=0x%x apids=%u pon_apid=%d gpio_apid=%d pdc=0x%x initial=0x%x\n", version, gApids, gPon, gGpio,
           (unsigned)native_buttons_stats[7], pressed());
    return true;
}

uint64_t nowNs() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns;
}

void buttonsThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "fuxi-buttons");
    if (!setup()) return;
    uint32_t seen = gEvents, last = 0;
    uint64_t lastPressNs[4] = {};
    uint64_t lastReleaseNs[4] = {};
    uint64_t pendingSinceNs[4] = {};
    constexpr uint64_t kDebounceNs = 18000000ULL;       // 18 ms per-button mechanical switch debounce (preserves Power+VolUp combos).
    constexpr uint64_t kBounceGuardNs = 40000000ULL;    // 40 ms guard so release contact bounce does not synthesize a phantom missed click.
    uint32_t throttleCount = 0;
    uint32_t throttleTicksLeft = 0;
    for (;;) {
        if (__atomic_load_n(&gDeferredMask, __ATOMIC_ACQUIRE)) {
            finishDeferredApid(gPon, kDeferPon, &gDeferredPonBits);
            finishDeferredApid(gGpio, kDeferGpio, &gDeferredGpioBits);
        }
        if (__atomic_exchange_n(&gIrqThrottled, 0u, __ATOMIC_ACQ_REL)) {
            ++throttleCount;
            // Back off 100..250 ms (polling pressed() every 50 ms during backoff) before re-arming SPI 481.
            throttleTicksLeft = throttleCount <= 2u ? 2u : 5u;
            if (throttleCount <= 4u || (throttleCount & 63u) == 0u) {
                printf("[fuxi-buttons] shared SPMI EE0 burst #%u throttled (spurious=%d), re-arming in %u ms\n",
                       throttleCount, native_buttons_stats[9], throttleTicksLeft * 50u);
            }
        }
        const uint64_t now = nowNs();
        const uint32_t rawMask = pressed();
        const uint32_t edges = __atomic_exchange_n(&gEdges, 0u, __ATOMIC_ACQUIRE);

        // Per-button 18 ms settle debounce: each bit (Power, VolUp, VolDown) stabilizes independently
        // so simultaneous or staggered Power+VolUp screenshot chords commit cleanly without contact chatter.
        uint32_t nextMask = last;
        uint32_t clearedPendingBits = 0u;
        uint64_t minWaitNs = UINT64_MAX;
        for (unsigned bit = 1; bit < 4; ++bit) {
            const uint32_t b = 1u << bit;
            if ((rawMask & b) != (last & b)) {
                if (pendingSinceNs[bit] == 0ULL) {
                    pendingSinceNs[bit] = now ? now : 1ULL;
                }
                const uint64_t elapsed = (now >= pendingSinceNs[bit]) ? (now - pendingSinceNs[bit]) : 0ULL;
                if (elapsed >= kDebounceNs) {
                    if (rawMask & b) nextMask |= b;
                    else nextMask &= ~b;
                    pendingSinceNs[bit] = 0ULL;
                } else {
                    const uint64_t rem = kDebounceNs - elapsed;
                    if (rem < minWaitNs) minWaitNs = rem;
                }
            } else if (pendingSinceNs[bit] != 0ULL) {
                // Contact bounced back to previous state before 18 ms settle window: drop chatter.
                pendingSinceNs[bit] = 0ULL;
                clearedPendingBits |= b;
            }
        }

        // A button released before and after with an interrupt in between (and NOT a cancelled <18 ms
        // press bounce or release contact bounce) was a whole click the level read missed while delayed.
        uint32_t missed = edges & ~rawMask & ~last & ~clearedPendingBits;
        for (unsigned bit = 1; bit < 4; ++bit) {
            if ((missed & (1u << bit)) && lastReleaseNs[bit] && (now - lastReleaseNs[bit] < kBounceGuardNs)) {
                missed &= ~(1u << bit);
            }
        }
        if (missed) {
            if ((missed & kReportPower) && isPanelOffNow()) {
                fuxi_cpufreq_display_power(true);
                fuxi_gpu_display_power(true);
                fuxi_wifi_display_power(true);
            }
            gMissed += static_cast<uint32_t>(__builtin_popcount(missed));
            void (*sink)(void *, uint32_t) = __atomic_load_n(&gSink, __ATOMIC_ACQUIRE);
            if (sink) {
                sink(gSinkContext, last | missed);
                IOSleep(10);
                sink(gSinkContext, last);
                native_buttons_stats[2] = native_buttons_stats[2] + 2;
            }
            const uint64_t done = nowNs();
            for (unsigned bit = 1; bit < 4; ++bit) {
                if (missed & (1u << bit)) lastReleaseNs[bit] = done;
            }
            printf("[fuxi-buttons] missed click 0x%x reported (missed=%u)\n", missed, gMissed);
        }
        if (nextMask != last) {
            const uint32_t newlyPressed = nextMask & ~last;
            const uint32_t released = last & ~nextMask;
            uint64_t heldMs = 0;
            for (unsigned bit = 1; bit < 4; ++bit) {
                if (newlyPressed & (1u << bit)) lastPressNs[bit] = now;
                if (released & (1u << bit)) {
                    if (lastPressNs[bit] && now > lastPressNs[bit]) {
                        const uint64_t held = (now - lastPressNs[bit]) / 1000000ULL;
                        if (held > heldMs) heldMs = held;
                    }
                    lastReleaseNs[bit] = now;
                }
            }
            // Only boost/wake CPU/GPU/WiFi when Power wakes the display from panel-off;
            // do NOT boost on a screen-lock Power press while the display is already on.
            if ((newlyPressed & kReportPower) && isPanelOffNow()) {
                fuxi_cpufreq_display_power(true);
                fuxi_gpu_display_power(true);
                fuxi_wifi_display_power(true);
            }
            last = nextMask;
            native_buttons_stats[3] = (int32_t)nextMask;
            printf("[fuxi-buttons] mask=0x%x (power=%u up=%u down=%u) irqs=%d spurious=%d other=%d sink=%d missed=%u held=%llums\n",
                   nextMask, !!(nextMask & kReportPower), !!(nextMask & kReportVolumeUp), !!(nextMask & kReportVolumeDown),
                   native_buttons_stats[1], native_buttons_stats[9], native_buttons_stats[6],
                   gSink != nullptr, gMissed, (unsigned long long)heldMs);
            void (*sink)(void *, uint32_t) = __atomic_load_n(&gSink, __ATOMIC_ACQUIRE);
            if (sink) {sink(gSinkContext, nextMask); native_buttons_stats[2] = native_buttons_stats[2] + 1;}
        }
        if (throttleTicksLeft > 0u) {
            IOSleep(50);
            if (--throttleTicksLeft == 0u) {
                setSharedSpiMasked(false);
            }
            seen = gEvents;
            continue;
        }
        if (minWaitNs != UINT64_MAX) {
            const uint32_t waitMs = static_cast<uint32_t>((minWaitNs + 999999ULL) / 1000000ULL);
            assert_wait_timeout((event_t)&gEvents, THREAD_UNINT, waitMs ? waitMs : 1u, kMillisecondScale);
        } else {
            assert_wait((event_t)&gEvents, THREAD_UNINT);
        }
        if (gEvents != seen || __atomic_load_n(&gDeferredMask, __ATOMIC_ACQUIRE) ||
            __atomic_load_n(&gIrqThrottled, __ATOMIC_ACQUIRE)) {
            clear_wait(current_thread(), THREAD_AWAKENED);
        } else {
            thread_block(THREAD_CONTINUE_NULL);
        }
        seen = gEvents;
    }
}
}  // namespace

extern "C" void fuxi_buttons_set_sink(void (*sink)(void *, uint32_t), void *context) {
    gSinkContext = context;
    __atomic_store_n(&gSink, sink, __ATOMIC_RELEASE);
}

// Hardware buttons are delivered natively via FuxiHidButtons (IOHIDEventService), not NativeHidInput report 2.
extern "C" void native_buttons_set_sink(void (*)(void *, uint32_t), void *) {}

extern "C" void fuxi_buttons_sleep_prepare(void) {
    if (!gCore.va || !gCnfg.va || !gChn.va || gPon < 0 || !gApids) return;
    gSleepSavedCount = 0u;
    for (uint32_t i = 0u; i < gApids; ++i) {
        if (static_cast<int>(i) == gPon || static_cast<int>(i) == gGpio) continue;
        if (!isEe0IrqOwned(i)) continue;
        saveAndMaskSleepApid(i);
    }
    cleanCacheRange(&gSleepSavedCount, sizeof(gSleepSavedCount));
    if (gSleepSavedCount) {
        cleanCacheRange(gSleepSavedApids, gSleepSavedCount * sizeof(SleepSavedApid));
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

extern "C" void fuxi_buttons_sleep_restore(void) {
    if (!gChn.va || !gApids) {
        gSleepSavedCount = 0u;
        return;
    }
    const uint32_t count = gSleepSavedCount <= kMaxSleepSavedApids ? gSleepSavedCount : kMaxSleepSavedApids;
    for (uint32_t k = 0u; k < count; ++k) {
        const uint32_t apid = gSleepSavedApids[k].apid;
        if (apid < gApids) {
            *apidReg(static_cast<int>(apid), kAccEnable) = gSleepSavedApids[k].accEnable;
        }
    }
    gSleepSavedCount = 0u;
    __asm__ volatile("dsb sy" ::: "memory");
}

extern "C" int fuxi_buttons_sleep_should_wake(void) {
    if (!gIntr.va || !gChn.va || gPon < 0 || !gApids) return 0;
    int wake = 0;
    if (static_cast<uint32_t>(gPon) < gApids &&
        (gIntr.va[static_cast<uint32_t>(gPon) / 32u] & (1u << (static_cast<uint32_t>(gPon) % 32u)))) {
        const uint32_t st = *apidReg(gPon, kIrqStatus) & 0xffu;
        if (st & kPowerBit) {
            // Keep PON power bit latched so buttonsIrq delivers the power press after wake.
            wake = 1;
        } else if (st) {
            *apidReg(gPon, kIrqClear) = st;
            (void)brWrite8Bounded(gChn.va, gPon, kLatchedClr, static_cast<uint8_t>(st), 256u);
        }
    }
    if (gGpio >= 0 && static_cast<uint32_t>(gGpio) < gApids &&
        (gIntr.va[static_cast<uint32_t>(gGpio) / 32u] & (1u << (static_cast<uint32_t>(gGpio) % 32u)))) {
        const uint32_t st = *apidReg(gGpio, kIrqStatus) & 0xffu;
        if (st) {
            *apidReg(gGpio, kIrqClear) = st;
            (void)brWrite8Bounded(gChn.va, gGpio, kLatchedClr, static_cast<uint8_t>(st), 256u);
        }
    }
    if (!wake) {
        // Mask any unhandled pending non-button SPMI EE 0 APIDs (charger/ADC/RTC/haptics) before returning 0
        // so level-triggered INTID 513 deasserts cleanly and never triggers ArmCpu's storm killer.
        const uint32_t words = (gApids + 31u) / 32u;
        for (uint32_t w = 0u; w < words && w < 32u; ++w) {
            uint32_t pending = gIntr.va[w];
            while (pending) {
                const uint32_t bit = static_cast<uint32_t>(__builtin_ctz(pending));
                pending &= pending - 1u;
                const uint32_t apid = w * 32u + bit;
                if (apid >= gApids || static_cast<int>(apid) == gPon || static_cast<int>(apid) == gGpio) continue;
                if (!isEe0IrqOwned(apid)) continue;
                saveAndMaskSleepApid(apid);
            }
        }
        cleanCacheRange(&gSleepSavedCount, sizeof(gSleepSavedCount));
        if (gSleepSavedCount) {
            cleanCacheRange(gSleepSavedApids, gSleepSavedCount * sizeof(SleepSavedApid));
        }
    }
    __asm__ volatile("dsb sy" ::: "memory");
    return wake;
}

extern "C" void fuxi_buttons_probe(void) {
    unsigned enabled = 0;
    if (!PE_parse_boot_argn("buttons", &enabled, sizeof enabled) || enabled != 1 || native_buttons_stats[0]) return;
    native_buttons_stats[0] = 1;
    thread_t thread = nullptr;
    if (kernel_thread_start(buttonsThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else fail(7, -12);
}
