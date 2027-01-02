// SPDX-License-Identifier: BSD-2-Clause-Patent
// Xiaomi 13 (fuxi, SM8550) platform sleep & idle parity with UniXNU-sheng/package/ShengSleep.cpp.
// Registers PMK8550 power button (PDC pin 1 -> GIC SPI 481, INTID 513) and ST FTM5 tap-to-wake
// touch (TLMM GPIO 25 -> GIC SPI 208, INTID 240, plus direct SM8550 PDC pin 57 -> GIC SPI 537,
// INTID 569 armed strictly across PSCI sleep) with ArmCpu (platform-sleep=1), defaults PSCI deep
// wait to core-level 0x40000004, pings/suspends the boot watchdog cleanly, distinguishes Dark Wake
// from Full Wake so display/RTW/TTW state is never corrupted on background wakes, and quiesces
// OLED display (waiting for DCS 0x28/0x10), GPU, Audio, BT, Wi-Fi/AWDL/SN7, Camera, Video, USB,
// Modem, Sensors, and MM rails across IOPMrootDomain sleep/wake notifications.
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/IOMessage.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>
#include <stdint.h>

extern "C" {
#include "ArmCpuSleep.h"
#include "FuxiTouchBoard.h"
#include "FuxiTapToWakeCore.h"
}
#include "ShengPowerPolicy.h"

static_assert(sizeof(armcpu_sleep_board) == 56, "armcpu_sleep_board differs from ArmCpuSleep.h");
static_assert(sizeof(armcpu_sleep_stats) == 48, "armcpu_sleep_stats differs from ArmCpuSleep.h");

extern "C" int armcpu_sleep_register(const struct armcpu_sleep_board *board) __attribute__((weak_import));
extern "C" int armcpu_sleep_register_deep(int (*)(void), void (*)(void)) __attribute__((weak_import));
extern "C" int armcpu_sleep_psci_control(int set, uint32_t value) __attribute__((weak_import));
extern "C" int armcpu_spi_attach(uint32_t, bool, void (*)(void *), void *, uint32_t *, uint64_t *) __attribute__((weak_import));
extern "C" volatile struct armcpu_sleep_stats armcpu_sleep_stats __attribute__((weak_import));

extern "C" int fuxi_buttons_sleep_should_wake(void) __attribute__((weak_import));
extern "C" int fuxi_touch_sleep_should_wake(void) __attribute__((weak_import));
extern "C" int fuxi_sensors_sleep_should_wake(void) __attribute__((weak_import));
extern "C" void fuxi_hid_send_wake_pulse(void) __attribute__((weak_import));
extern "C" volatile uint32_t fuxi_buttons_wake_pulses __attribute__((weak_import));
extern "C" volatile uint32_t native_touch_frames __attribute__((weak_import));
extern "C" volatile uint32_t native_touch_contacts __attribute__((weak_import));
extern "C" volatile int native_touch_last_x __attribute__((weak_import));
extern "C" volatile int native_touch_last_y __attribute__((weak_import));

extern "C" volatile uint32_t native_legacy_panel_off __attribute__((weak_import));
extern "C" volatile int32_t native_backlight_stats[16] __attribute__((weak_import));
extern "C" void qcom_dsi_backlight_display_power(bool on) __attribute__((weak_import));
extern "C" bool qcom_dsi_backlight_wait_fade_out(uint32_t timeout_ms) __attribute__((weak_import));
extern "C" void qcom_pmic_flash_sleep_quiesce(void) __attribute__((weak_import));
extern "C" void qcom_camera_idle(void) __attribute__((weak_import));
extern "C" void fuxi_video_sleep_notify(bool sleeping) __attribute__((weak_import));
extern "C" void fuxi_usb_sleep_notify(bool sleeping) __attribute__((weak_import));
extern "C" void fuxi_modem_sleep_notify(int sleeping) __attribute__((weak_import));
extern "C" int fuxi_mm_rails_program_sleep_wake(int panel_off) __attribute__((weak_import));
extern "C" void sheng_wifi_sleep_radio(int sleeping) __attribute__((weak_import));
extern "C" void sheng_bt_sleep_resume(void) __attribute__((weak_import));
extern "C" void boot_reset_watchdog_ping(void) __attribute__((weak_import));
extern "C" int boot_reset_watchdog_sleep_suspend(void) __attribute__((weak_import));
extern "C" void boot_reset_watchdog_sleep_resume(void) __attribute__((weak_import));

// Weak no-inline fallbacks overridden at static link time when the corresponding driver
// modules provide their strong definitions (arm64e static kernel link rejects unresolved
// weak_import function pointers).
extern "C" __attribute__((weak, noinline)) void fuxi_apple_h16_sleep_quiesce(int sleeping) {
    if (sleeping && &qcom_camera_idle) qcom_camera_idle();
}
extern "C" __attribute__((weak, noinline)) void fuxi_sensors_sleep_quiesce(int sleeping) {
    (void)sleeping;
}
extern "C" __attribute__((weak, noinline)) void fuxi_haptics_sleep_quiesce(void) {}
extern "C" __attribute__((weak, noinline)) void fuxi_haptics_sleep_resume(void) {}
extern "C" __attribute__((weak, noinline)) int qcom_qsh_proximity_state(void) {
    return 0;
}

// [0] state (0 unused, 1 probing, 2 registered, negative error), [1] prepares, [2] restores,
// [3] button wakes, [4] touch wakes, [5] rejected checks, [6] last wake intid
extern "C" {
volatile int32_t native_sleep_board_stats[7];
// Sheng-compatible sleep stats and sleeping state flag read by ThermalProbe/ThermalLevel/GpuPowerProbe.
volatile int32_t sheng_sleep_stats[8];
volatile uint32_t sheng_system_sleeping;
}

namespace {
constexpr uint32_t kButtonsWakeIntid  = 32u + 481u;                     // PMK8550 PON / PM8550 GPIO via PDC pin 1
constexpr uint32_t kTouchWakeIntid    = 32u + FTB_TLMM_SUMMARY_GIC_SPI; // ST FTM5 touch TLMM GPIO 25 summary
constexpr uint32_t kTouchPdcWakeIntid = 32u + FTB_GPIO_IRQ_PDC_GIC_SPI; // ST FTM5 touch GPIO 25 direct PDC pin 57
constexpr uint32_t kSensorsWakeIntid  = 32u + 229u;                     // SM8550 IPCC LPASS/QSH raise-to-wake
constexpr IOOptionBits kWakeEventSource = 0x1;

// SM8550 PDC v3.2 direct-connect wakeup for TLMM GPIO 25 (FTM5 active-low falling edge).
// Pin 57 uses IRQ_57_CFG (independent of ButtonProbe's PDC pin 1); kept masked while awake
// and armed only inside fuxiSleepPrepare()..fuxiSleepRestore().
constexpr uint64_t kPdcBase        = 0x0b220000ULL;
constexpr uint64_t kPdcSize        = 0x2000ULL;
constexpr uint32_t kPdcVersion     = 0x1000u;
constexpr uint32_t kPdcCfg         = 0x110u;
constexpr uint32_t kPdcEnableBank  = 0x10u;
constexpr uint32_t kPdcEdgeFalling = 2u;  // PDC_EDGE_FALLING (0b010) -> GIC rising-edge SPI
constexpr uint32_t kTouchPdcPin    = FTB_GPIO_IRQ_PDC_PIN;
constexpr unsigned kBtRxGpio       = 79u; // WCN7850 UART14 RX wake on shared TLMM summary SPI 208 (INTID 240)
constexpr uint64_t kMmioPageSize   = (PAGE_SIZE > 0x4000ULL) ? static_cast<uint64_t>(PAGE_SIZE) : 0x4000ULL;
constexpr uint64_t kMmioPageMask   = kMmioPageSize - 1ULL;

enum FuxiWakeSource {
    FuxiWakeNone = 0,
    FuxiWakePower = 1,
    FuxiWakeTouch = 2,
    FuxiWakeRaise = 3,
};

volatile int gWakeSource = FuxiWakeNone;
volatile uint32_t gWakePulsesAtSleep = 0;
volatile uint32_t gTouchFramesAtSleep = 0;
volatile uint32_t gTouchContactsAtSleep = 0;
volatile int gTouchLastXAtSleep = -1;
volatile int gTouchLastYAtSleep = -1;
volatile uint32_t gPanelWasOnBeforeSleep = 0;
volatile uint32_t gTapToWakeEnabled = 1;
IOMemoryMap *gPdcMap = nullptr;
volatile uint32_t *gPdcVa = nullptr;
IOMemoryMap *gBtRxTlmmMap = nullptr;
volatile uint32_t *gBtRxTlmmVa = nullptr;
IOMemoryMap *gTouchTlmmMap = nullptr;
volatile uint32_t *gTouchTlmmVa = nullptr;
uint32_t gSavedBtRxIntrCfg = 0;
bool gSavedBtRxMasked = false;
uint32_t gSavedTouchIntrCfg = 0;
bool gSavedTouchMasked = false;
uint32_t gPdcVersion = 0;
bool gTouchPdcReady = false;
volatile uint32_t gTouchPdcIrqs = 0;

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

volatile uint32_t *mapGpioPage(unsigned gpio, IOMemoryMap **outMap) {
    const uint64_t phys = ftb_tlmm_ctl(gpio);
    const uint64_t alignedPhys = phys & ~kMmioPageMask;
    const uint64_t pageOff = phys & kMmioPageMask;
    const uint64_t alignedLen = (pageOff + FTB_GPIO_STRIDE + kMmioPageMask) & ~kMmioPageMask;
    IODeviceMemory *memory = IODeviceMemory::withRange(alignedPhys, alignedLen);
    IOMemoryMap *m = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (memory) memory->release();
    if (!m) return nullptr;
    *outMap = m;
    return reinterpret_cast<volatile uint32_t *>(m->getVirtualAddress() + pageOff);
}

void maskAndClearTlmmPin(volatile uint32_t *pinVa, uint32_t &savedCfg, bool &savedFlag) {
    if (!pinVa) return;
    const uint32_t cfg = pinVa[0x8u / 4u];
    const uint32_t st = pinVa[0xcu / 4u];
    if (cfg & 1u) {
        if (!savedFlag) {
            savedCfg = cfg;
            savedFlag = true;
        }
        pinVa[0x8u / 4u] = cfg & ~1u;
    }
    if (st & 1u) {
        pinVa[0xcu / 4u] = 0u;
    }
}

void restoreTlmmPin(volatile uint32_t *pinVa, uint32_t &savedCfg, bool &savedFlag) {
    if (!savedFlag) return;
    if (pinVa) {
        pinVa[0x8u / 4u] = savedCfg;
    }
    savedFlag = false;
    savedCfg = 0u;
}

// Deliberately exclude kSensorsWakeIntid (SM8550 IPCC SPI 229, INTID 261) from kFuxiWakeSpis:
// SPI 229 is the shared level-triggered ADSP IPCC interrupt (battery GLINK, audio, sensors).
// Leaving INTID 261 unmasked across PSCI sleep triggers 40 ms / 2 s spurious wake storms and
// steals wake attribution from Power Button (INTID 513) in ArmCpu::sleepDeepFinish (261 < 513).
// Raise-to-Wake remains active whenever AP is awake/screen-off and is preserved across Dark Wake.
const uint32_t kFuxiWakeSpis[] = {
    kButtonsWakeIntid,
    kTouchWakeIntid,
    kTouchPdcWakeIntid,
};

void setTouchPdcEnabled(bool enable) {
    if (!gPdcVa) return;
    if (gPdcVersion >= 0x30200u) {
        gPdcVa[(kPdcCfg + 4u * kTouchPdcPin) / 4u] = enable ? ((1u << 3) | kPdcEdgeFalling) : kPdcEdgeFalling;
    } else {
        gPdcVa[(kPdcCfg + 4u * kTouchPdcPin) / 4u] = kPdcEdgeFalling;
        const uint32_t bankIdx = (kPdcEnableBank + 4u * (kTouchPdcPin / 32u)) / 4u;
        const uint32_t bit = 1u << (kTouchPdcPin % 32u);
        if (enable) gPdcVa[bankIdx] |= bit;
        else gPdcVa[bankIdx] &= ~bit;
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

void fuxiTouchPdcIrq(void *) {
    // Edge-triggered wake SPI 537 (INTID 569); PDC pin 57 is already masked in fuxiSleepRestore(),
    // and FuxiTouchProbe drains the FTM5 FIFO via TLMM summary IRQ.
    gTouchPdcIrqs = gTouchPdcIrqs + 1;
}

bool setupTouchPdcWake(void) {
    if (!__atomic_load_n(&gTapToWakeEnabled, __ATOMIC_ACQUIRE) || !armcpu_spi_attach) return false;
    IODeviceMemory *memory = IODeviceMemory::withRange(kPdcBase, kPdcSize);
    gPdcMap = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (memory) memory->release();
    gPdcVa = gPdcMap ? reinterpret_cast<volatile uint32_t *>(gPdcMap->getVirtualAddress()) : nullptr;
    if (!gPdcVa) {
        OSSafeReleaseNULL(gPdcMap);
        return false;
    }
    gPdcVersion = gPdcVa[kPdcVersion / 4u];
    // Keep PDC pin 57 masked while awake so it never generates extra interrupts during normal use.
    setTouchPdcEnabled(false);
    int rc = kIOReturnNotReady;
    for (unsigned tries = 0; tries <= 240; ++tries) {
        rc = armcpu_spi_attach(kTouchPdcWakeIntid, true, fuxiTouchPdcIrq, nullptr, nullptr, nullptr);
        if (rc != kIOReturnNotReady) break;
        IOSleep(250);
    }
    if (rc != 0) {
        IOLog("[fuxi-sleep] touch PDC SPI %u attach failed (%d)\n", kTouchPdcWakeIntid, rc);
        gPdcVa = nullptr;
        OSSafeReleaseNULL(gPdcMap);
        return false;
    }
    gTouchPdcReady = true;
    return true;
}

void fuxiSleepPrepare(void) {
    __atomic_store_n(&gWakeSource, FuxiWakeNone, __ATOMIC_RELEASE);
    const uint32_t pulses = (&fuxi_buttons_wake_pulses)
        ? __atomic_load_n(&fuxi_buttons_wake_pulses, __ATOMIC_ACQUIRE) : 0u;
    __atomic_store_n(&gWakePulsesAtSleep, pulses, __ATOMIC_RELEASE);
    const uint32_t frames = (&native_touch_frames)
        ? __atomic_load_n(&native_touch_frames, __ATOMIC_ACQUIRE) : 0u;
    __atomic_store_n(&gTouchFramesAtSleep, frames, __ATOMIC_RELEASE);
    const uint32_t contacts = (&native_touch_contacts)
        ? __atomic_load_n(&native_touch_contacts, __ATOMIC_ACQUIRE) : 0u;
    __atomic_store_n(&gTouchContactsAtSleep, contacts, __ATOMIC_RELEASE);
    const int lastX = (&native_touch_last_x)
        ? __atomic_load_n(&native_touch_last_x, __ATOMIC_ACQUIRE) : -1;
    const int lastY = (&native_touch_last_y)
        ? __atomic_load_n(&native_touch_last_y, __ATOMIC_ACQUIRE) : -1;
    __atomic_store_n(&gTouchLastXAtSleep, lastX, __ATOMIC_RELEASE);
    __atomic_store_n(&gTouchLastYAtSleep, lastY, __ATOMIC_RELEASE);
    // Mask non-touch shared TLMM summary GPIO 79 (BT RX) if still armed, and mask touch GPIO 25
    // when Tap-to-Wake is disabled, so INTID 240 cannot storm during PSCI sleep.
    gSavedBtRxMasked = false;
    gSavedTouchMasked = false;
    maskAndClearTlmmPin(gBtRxTlmmVa, gSavedBtRxIntrCfg, gSavedBtRxMasked);
    const bool ttwOn = (__atomic_load_n(&gTapToWakeEnabled, __ATOMIC_ACQUIRE) != 0u);
    if (!ttwOn) {
        maskAndClearTlmmPin(gTouchTlmmVa, gSavedTouchIntrCfg, gSavedTouchMasked);
    }
    cleanCacheRange(&gSavedBtRxIntrCfg, sizeof(gSavedBtRxIntrCfg));
    cleanCacheRange(&gSavedBtRxMasked, sizeof(gSavedBtRxMasked));
    cleanCacheRange(&gSavedTouchIntrCfg, sizeof(gSavedTouchIntrCfg));
    cleanCacheRange(&gSavedTouchMasked, sizeof(gSavedTouchMasked));
    __asm__ volatile("dsb sy" ::: "memory");
    if (gTouchPdcReady && ttwOn) setTouchPdcEnabled(true);
    native_sleep_board_stats[1] = native_sleep_board_stats[1] + 1;
    sheng_sleep_stats[1] = sheng_sleep_stats[1] + 1;
}

int fuxiSleepShouldWake(uint32_t intid) {
    if (intid == kButtonsWakeIntid) {
        if (&fuxi_buttons_sleep_should_wake && fuxi_buttons_sleep_should_wake()) {
            __atomic_store_n(&gWakeSource, FuxiWakePower, __ATOMIC_RELEASE);
            native_sleep_board_stats[3] = native_sleep_board_stats[3] + 1;
            native_sleep_board_stats[6] = static_cast<int32_t>(intid);
            sheng_sleep_stats[3] = sheng_sleep_stats[3] + 1;
            return 1;
        }
        native_sleep_board_stats[5] = native_sleep_board_stats[5] + 1;
        return 0;
    }
    if (intid == kTouchWakeIntid || intid == kTouchPdcWakeIntid) {
        const bool ttwOn = (__atomic_load_n(&gTapToWakeEnabled, __ATOMIC_ACQUIRE) != 0u);
        if (ttwOn && &fuxi_touch_sleep_should_wake && fuxi_touch_sleep_should_wake()) {
            __atomic_store_n(&gWakeSource, FuxiWakeTouch, __ATOMIC_RELEASE);
            native_sleep_board_stats[4] = native_sleep_board_stats[4] + 1;
            native_sleep_board_stats[6] = static_cast<int32_t>(intid);
            sheng_sleep_stats[2] = sheng_sleep_stats[2] + 1;
            return 1;
        }
        // Before returning 0 on shared level-triggered TLMM summary INTID 240, mask/clear any
        // non-touch active TLMM summary source (such as BT RX GPIO 79) — and touch GPIO 25 if
        // TTW is off or latched spuriously — so INTID 240 deasserts and never trips ArmCpu storm kill.
        if (intid == kTouchWakeIntid) {
            maskAndClearTlmmPin(gBtRxTlmmVa, gSavedBtRxIntrCfg, gSavedBtRxMasked);
            if (!ttwOn) {
                maskAndClearTlmmPin(gTouchTlmmVa, gSavedTouchIntrCfg, gSavedTouchMasked);
            } else if (gTouchTlmmVa && (gTouchTlmmVa[0xcu / 4u] & 1u)) {
                gTouchTlmmVa[0xcu / 4u] = 0u;
            }
            cleanCacheRange(&gSavedBtRxIntrCfg, sizeof(gSavedBtRxIntrCfg));
            cleanCacheRange(&gSavedBtRxMasked, sizeof(gSavedBtRxMasked));
            cleanCacheRange(&gSavedTouchIntrCfg, sizeof(gSavedTouchIntrCfg));
            cleanCacheRange(&gSavedTouchMasked, sizeof(gSavedTouchMasked));
            __asm__ volatile("dsb sy" ::: "memory");
        }
        native_sleep_board_stats[5] = native_sleep_board_stats[5] + 1;
        return 0;
    }
    if (intid == kSensorsWakeIntid) {
        if (&fuxi_sensors_sleep_should_wake && fuxi_sensors_sleep_should_wake()) {
            __atomic_store_n(&gWakeSource, FuxiWakeRaise, __ATOMIC_RELEASE);
            native_sleep_board_stats[6] = static_cast<int32_t>(intid);
            return 1;
        }
        native_sleep_board_stats[5] = native_sleep_board_stats[5] + 1;
        return 0;
    }
    native_sleep_board_stats[5] = native_sleep_board_stats[5] + 1;
    return 0;
}

void fuxiSleepRestore(void) {
    if (gTouchPdcReady) setTouchPdcEnabled(false);
    restoreTlmmPin(gBtRxTlmmVa, gSavedBtRxIntrCfg, gSavedBtRxMasked);
    restoreTlmmPin(gTouchTlmmVa, gSavedTouchIntrCfg, gSavedTouchMasked);
    __asm__ volatile("dsb sy" ::: "memory");
    native_sleep_board_stats[2] = native_sleep_board_stats[2] + 1;
}

void fuxiSleepTick(void) {
    if (&boot_reset_watchdog_ping) boot_reset_watchdog_ping();
}

int fuxiTickSuspend(void) {
    return (&boot_reset_watchdog_sleep_suspend) ? boot_reset_watchdog_sleep_suspend() : -1;
}

void fuxiTickResume(void) {
    if (&boot_reset_watchdog_sleep_resume) boot_reset_watchdog_sleep_resume();
}

// Immutable __DATA_CONST sleep board descriptors so ArmCpu::sleepDeepFinish() never reads
// uncleaned mutable globals after PSCI CPU_SUSPEND power-down.
const struct armcpu_sleep_board kFuxiSleepBoardTtwOn = {
    .prepare = fuxiSleepPrepare,
    .should_wake = fuxiSleepShouldWake,
    .restore = fuxiSleepRestore,
    .wake_spis = kFuxiWakeSpis,
    .wake_spi_count = sizeof(kFuxiWakeSpis) / sizeof(kFuxiWakeSpis[0]),
    .tick = fuxiSleepTick,
    .tick_s = 10,
};

const struct armcpu_sleep_board kFuxiSleepBoardTtwOff = {
    .prepare = fuxiSleepPrepare,
    .should_wake = fuxiSleepShouldWake,
    .restore = fuxiSleepRestore,
    .wake_spis = kFuxiWakeSpis,
    .wake_spi_count = 1u,
    .tick = fuxiSleepTick,
    .tick_s = 10,
};

const char *wakeReasonName(int source) {
    switch (source) {
    case FuxiWakePower: return "fuxi power";
    case FuxiWakeTouch: return "fuxi tap-to-wake";
    case FuxiWakeRaise: return "fuxi raise-to-wake";
    default: return "fuxi wake";
    }
}

// Synchronously wait (up to 400 ms in 10 ms steps) for QcomDsiBacklight's OLED fade + HS DCS
// 0x28/0x10 sleep-in sequence (or legacy panel-off flag) to complete before ml_arm_sleep()
// halts timers and cores. Returns true when the panel is confirmed off.
bool waitForPanelOff(bool panelWasOn) {
    if (&qcom_dsi_backlight_wait_fade_out) {
        (void)qcom_dsi_backlight_wait_fade_out(400u);
    }
    for (unsigned waited = 0u; waited < 400u; waited += 10u) {
        const bool blActive = (&native_backlight_stats) &&
            (__atomic_load_n(&native_backlight_stats[0], __ATOMIC_ACQUIRE) >= 3);
        const bool blOff = !blActive ||
            (__atomic_load_n(&native_backlight_stats[2], __ATOMIC_ACQUIRE) == 0 &&
             (!panelWasOn || waited > 0u ||
              __atomic_load_n(&native_backlight_stats[7], __ATOMIC_ACQUIRE) > 0));
        const bool legacyOff = !(&native_legacy_panel_off) ||
            (__atomic_load_n(&native_legacy_panel_off, __ATOMIC_ACQUIRE) != 0u);
        if (blActive ? blOff : legacyOff) {
            return true;
        }
        IOSleep(10);
    }
    if (&native_backlight_stats && __atomic_load_n(&native_backlight_stats[0], __ATOMIC_ACQUIRE) >= 3) {
        return __atomic_load_n(&native_backlight_stats[2], __ATOMIC_ACQUIRE) == 0;
    }
    return !(&native_legacy_panel_off) ||
           (__atomic_load_n(&native_legacy_panel_off, __ATOMIC_ACQUIRE) != 0u);
}

IOReturn fuxiSleepWake(void *, void *, natural_t message, IOService *, void *, vm_size_t) {
    IOPMrootDomain *root = IOService::getPMRootDomain();
    switch (message) {
    case kIOMessageSystemWillSleep: {
        const bool panelWasOn = (&native_legacy_panel_off)
            ? (__atomic_load_n(&native_legacy_panel_off, __ATOMIC_ACQUIRE) == 0u)
            : true;
        __atomic_store_n(&gPanelWasOnBeforeSleep, panelWasOn ? 1u : 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&sheng_system_sleeping, 1u, __ATOMIC_RELEASE);
        // Kick off panel sleep-in early so its 220 ms fade + DCS 0x28/0x10 overlaps with other quiesces.
        if (&qcom_dsi_backlight_display_power) qcom_dsi_backlight_display_power(false);
        if (&sheng_audio_sleep_quiesce) sheng_audio_sleep_quiesce();
        fuxi_haptics_sleep_quiesce();
        if (&sheng_bt_sleep_quiesce) sheng_bt_sleep_quiesce();
        if (&sheng_gpu_sleep_quiesce) sheng_gpu_sleep_quiesce();
        if (&sheng_cpufreq_sleep_quiesce) sheng_cpufreq_sleep_quiesce();
        // Single Wi-Fi/AWDL/SN7 sleep entry point (avoids double-quiescing AWDL and clobbering state).
        if (&sheng_wifi_sleep_radio) sheng_wifi_sleep_radio(1);
        if (&qcom_pmic_flash_sleep_quiesce) qcom_pmic_flash_sleep_quiesce();
        fuxi_apple_h16_sleep_quiesce(1);
        if (&fuxi_video_sleep_notify) fuxi_video_sleep_notify(true);
        if (&fuxi_usb_sleep_notify) fuxi_usb_sleep_notify(true);
        if (&fuxi_modem_sleep_notify) fuxi_modem_sleep_notify(1);
        fuxi_sensors_sleep_quiesce(1);
        const bool panelOff = waitForPanelOff(panelWasOn);
        if (&fuxi_mm_rails_program_sleep_wake) (void)fuxi_mm_rails_program_sleep_wake(panelOff ? 1 : 0);
        sheng_sleep_stats[6] = sheng_sleep_stats[6] + 1;
        break;
    }
    case kIOMessageSystemWillNotSleep: {
        const bool restorePanel = (__atomic_load_n(&gPanelWasOnBeforeSleep, __ATOMIC_ACQUIRE) != 0u);
        __atomic_store_n(&sheng_system_sleeping, 0u, __ATOMIC_RELEASE);
        if (&fuxi_mm_rails_program_sleep_wake) (void)fuxi_mm_rails_program_sleep_wake(0);
        if (restorePanel && &qcom_dsi_backlight_display_power) qcom_dsi_backlight_display_power(true);
        fuxi_sensors_sleep_quiesce(0);
        if (&fuxi_modem_sleep_notify) fuxi_modem_sleep_notify(0);
        if (&fuxi_usb_sleep_notify) fuxi_usb_sleep_notify(false);
        if (&fuxi_video_sleep_notify) fuxi_video_sleep_notify(false);
        fuxi_apple_h16_sleep_quiesce(0);
        if (&sheng_wifi_sleep_radio) sheng_wifi_sleep_radio(0);
        if (&sheng_bt_sleep_resume) sheng_bt_sleep_resume();
        if (&sheng_audio_sleep_resume) sheng_audio_sleep_resume();
        fuxi_haptics_sleep_resume();
        break;
    }
    case kIOMessageSystemWillPowerOn: {
        const int wakeSource = __atomic_load_n(&gWakeSource, __ATOMIC_ACQUIRE);
        if (root && wakeSource != FuxiWakeNone)
            root->claimSystemWakeEvent(root, kWakeEventSource, wakeReasonName(wakeSource));
        break;
    }
    case kIOMessageSystemHasPoweredOn: {
        const int wakeSource = __atomic_exchange_n(&gWakeSource, FuxiWakeNone, __ATOMIC_ACQ_REL);
        const uint32_t pulsesAtSleep = __atomic_load_n(&gWakePulsesAtSleep, __ATOMIC_ACQUIRE);
        const uint32_t framesAtSleep = __atomic_load_n(&gTouchFramesAtSleep, __ATOMIC_ACQUIRE);
        const uint32_t contactsAtSleep = __atomic_load_n(&gTouchContactsAtSleep, __ATOMIC_ACQUIRE);
        const int lastXAtSleep = __atomic_load_n(&gTouchLastXAtSleep, __ATOMIC_ACQUIRE);
        const int lastYAtSleep = __atomic_load_n(&gTouchLastYAtSleep, __ATOMIC_ACQUIRE);
        __atomic_store_n(&sheng_system_sleeping, 0u, __ATOMIC_RELEASE);
        if (&fuxi_mm_rails_program_sleep_wake) (void)fuxi_mm_rails_program_sleep_wake(0);
        // Full Wake for Power Button / Raise-to-Wake turns the OLED back on immediately.
        // Dark Wake (wakeSource == FuxiWakeNone) MUST keep the display OFF so FuxiRaiseToWakeCore
        // and FuxiTapToWakeCore.asleep are never corrupted.
        // Touch Wake (FuxiWakeTouch) coordinates with FuxiTapToWakeCore below after drivers resume
        // so pocket palms, bezel grips, swipes, and held fingers never bypass tap-to-wake validation.
        if (wakeSource != FuxiWakeNone && wakeSource != FuxiWakeTouch && &qcom_dsi_backlight_display_power)
            qcom_dsi_backlight_display_power(true);
        fuxi_sensors_sleep_quiesce(0);
        if (&fuxi_modem_sleep_notify) fuxi_modem_sleep_notify(0);
        if (&fuxi_usb_sleep_notify) fuxi_usb_sleep_notify(false);
        if (&fuxi_video_sleep_notify) fuxi_video_sleep_notify(false);
        fuxi_apple_h16_sleep_quiesce(0);
        if (&sheng_wifi_sleep_radio) sheng_wifi_sleep_radio(0);
        if (&sheng_bt_sleep_resume) sheng_bt_sleep_resume();
        if (&sheng_audio_sleep_resume) sheng_audio_sleep_resume();
        fuxi_haptics_sleep_resume();
        sheng_sleep_stats[7] = sheng_sleep_stats[7] + 1;

        bool wakeDisplay = (wakeSource == FuxiWakePower || wakeSource == FuxiWakeRaise);
        bool sendPulse = (wakeSource == FuxiWakeRaise);
        if (wakeSource == FuxiWakeTouch && __atomic_load_n(&gTapToWakeEnabled, __ATOMIC_ACQUIRE) != 0u) {
            // Give FuxiTouchProbe a brief window to drain the FTM5 FIFO through FuxiTapToWakeCore
            // while FuxiTapToWakeCore.asleep is still 1.
            for (unsigned waitMs = 0u; waitMs < 40u; waitMs += 10u) {
                const uint32_t curPulses = (&fuxi_buttons_wake_pulses)
                    ? __atomic_load_n(&fuxi_buttons_wake_pulses, __ATOMIC_ACQUIRE) : pulsesAtSleep;
                const uint32_t curFrames = (&native_touch_frames)
                    ? __atomic_load_n(&native_touch_frames, __ATOMIC_ACQUIRE) : framesAtSleep;
                if (curPulses != pulsesAtSleep || curFrames != framesAtSleep) break;
                IOSleep(10);
            }
            const uint32_t curPulses = (&fuxi_buttons_wake_pulses)
                ? __atomic_load_n(&fuxi_buttons_wake_pulses, __ATOMIC_ACQUIRE) : pulsesAtSleep;
            const uint32_t curFrames = (&native_touch_frames)
                ? __atomic_load_n(&native_touch_frames, __ATOMIC_ACQUIRE) : framesAtSleep;
            const uint32_t contacts = (&native_touch_contacts)
                ? __atomic_load_n(&native_touch_contacts, __ATOMIC_ACQUIRE) : 0u;
            const int curLastX = (&native_touch_last_x)
                ? __atomic_load_n(&native_touch_last_x, __ATOMIC_ACQUIRE) : lastXAtSleep;
            const int curLastY = (&native_touch_last_y)
                ? __atomic_load_n(&native_touch_last_y, __ATOMIC_ACQUIRE) : lastYAtSleep;
            const uint32_t deltaFrames = curFrames - framesAtSleep;
            const bool proxNear = (qcom_qsh_proximity_state() != 0);
            const bool coordUpdated = (curLastX != lastXAtSleep || curLastY != lastYAtSleep);
            const bool bezelReject = coordUpdated && !fuxi_ttw_point_in_interior(curLastX, curLastY);
            if (curPulses != pulsesAtSleep) {
                // FuxiTapToWakeCore already validated a completed tap and emitted a wake pulse.
                wakeDisplay = true;
                sendPulse = false;
            } else if (deltaFrames == 1u && contacts == 0u && contactsAtSleep == 0u &&
                       !proxNear && !bezelReject) {
                // Ultra-fast single tap completed inside FTM5 hardware FIFO while AP was resuming
                // from PSCI power-collapse (enter+leave collapsed into 1 drain batch): preserve wake
                // ONLY when a real frame arrived (deltaFrames == 1, never 0), no contact was held
                // at sleep, proximity is far (not pocket), and coordinates were not bezel-rejected.
                wakeDisplay = true;
                sendPulse = true;
            }
            // Otherwise: multi-finger/palm (contacts > 1), finger still down (contacts == 1 -> let
            // FuxiTapToWakeCore evaluate the lift), or multi-frame gesture already rejected by
            // FuxiTapToWakeCore (deltaFrames >= 2 && curPulses == pulsesAtSleep) -> keep OLED off.
            if (wakeDisplay && &qcom_dsi_backlight_display_power) {
                qcom_dsi_backlight_display_power(true);
            }
        }
        if (root && wakeDisplay)
            root->requestUserActive(root, wakeReasonName(wakeSource));
        if (sendPulse && &fuxi_hid_send_wake_pulse) {
            const uint32_t curPulses = (&fuxi_buttons_wake_pulses)
                ? __atomic_load_n(&fuxi_buttons_wake_pulses, __ATOMIC_ACQUIRE) : 0u;
            if (curPulses == pulsesAtSleep) {
                fuxi_hid_send_wake_pulse();
            }
        }
        break;
    }
    default:
        break;
    }
    return kIOReturnSuccess;
}

void fuxiSleepThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "fuxi-sleep");
    unsigned ttwEnabled = 1;
    (void)PE_parse_boot_argn("tap-to-wake", &ttwEnabled, sizeof ttwEnabled);
    __atomic_store_n(&gTapToWakeEnabled, ttwEnabled != 0u ? 1u : 0u, __ATOMIC_RELEASE);
    gBtRxTlmmVa = mapGpioPage(kBtRxGpio, &gBtRxTlmmMap);
    gTouchTlmmVa = mapGpioPage(FTB_GPIO_IRQ, &gTouchTlmmMap);
    const bool pdcTouchOk = setupTouchPdcWake();
    const struct armcpu_sleep_board *board = ttwEnabled != 0u
        ? &kFuxiSleepBoardTtwOn
        : &kFuxiSleepBoardTtwOff;
    int rc = -1;
    for (unsigned tries = 0; tries <= 240; ++tries) {
        rc = armcpu_sleep_register(board);
        if (rc == 0) break;
        IOSleep(250);
    }
    sheng_sleep_stats[5] = rc;
    if (rc != 0) {
        native_sleep_board_stats[0] = -3;
        sheng_sleep_stats[0] = -3;
        IOLog("[fuxi-sleep] ArmCpu refused wake sources (%d)\n", rc);
        return;
    }
    if (&armcpu_sleep_register_deep) (void)armcpu_sleep_register_deep(fuxiTickSuspend, fuxiTickResume);
    uint32_t psciArg = 0;
    if (!PE_parse_boot_argn("platform-sleep-psci", &psciArg, sizeof psciArg) && &armcpu_sleep_psci_control)
        (void)armcpu_sleep_psci_control(1, 0x40000004u);

    IONotifier *notifier = nullptr;
    for (unsigned tries = 0; tries <= 240 && !notifier; ++tries) {
        if (IOService::getPMRootDomain()) notifier = registerSleepWakeInterest(fuxiSleepWake, nullptr, nullptr);
        if (!notifier) IOSleep(250);
    }
    native_sleep_board_stats[0] = 2;
    sheng_sleep_stats[0] = notifier ? 2 : -4;
    IOLog("[fuxi-sleep] registered SM8550 platform sleep (wake INTIDs: %u power, %u touch, %u touch-pdc[%u,pdc=0x%x]; ipcc %u excluded)\n",
          kButtonsWakeIntid, kTouchWakeIntid, kTouchPdcWakeIntid, pdcTouchOk ? 1u : 0u, gPdcVersion, kSensorsWakeIntid);
}
}  // namespace

extern "C" void fuxi_sleep_probe(void) {
    if (&sheng_power_policy_probe) sheng_power_policy_probe();
    unsigned enabled = 0;
    if (!PE_parse_boot_argn("platform-sleep", &enabled, sizeof enabled) || enabled != 1 || sheng_sleep_stats[0])
        return;
    native_sleep_board_stats[0] = 1;
    sheng_sleep_stats[0] = 1;
    if (!armcpu_sleep_register) {
        native_sleep_board_stats[0] = -1;
        sheng_sleep_stats[0] = -1;
        return;
    }
    thread_t thread = nullptr;
    if (kernel_thread_start(fuxiSleepThread, nullptr, &thread) == KERN_SUCCESS) {
        thread_deallocate(thread);
    } else {
        native_sleep_board_stats[0] = -5;
        sheng_sleep_stats[0] = -5;
    }
}
