// SPDX-License-Identifier: BSD-2-Clause-Patent
// Xiaomi 13 (fuxi, SM8550) platform sleep & idle parity with UniXNU-sheng/package/ShengSleep.cpp.
// Registers PMK8550 power button (PDC pin 1 -> GIC SPI 481, INTID 513), ST FTM5 tap-to-wake touch
// (TLMM GPIO 25 -> GIC SPI 208, INTID 240, plus direct SM8550 PDC pin 57 -> GIC SPI 537, INTID 569
// armed strictly across PSCI sleep), and ADSP/QSH raise-to-wake (IPCC SPI 229, INTID 261)
// with ArmCpu (platform-sleep=1), defaults PSCI deep wait to core-level 0x40000004, pings/suspends
// the boot watchdog cleanly, and quiesces OLED display (120 Hz wake restore), GPU, Audio, and Wi-Fi
// across IOPMrootDomain sleep/wake notifications.
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/IOMessage.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include <stdint.h>

extern "C" {
#include "ArmCpuSleep.h"
#include "FuxiTouchBoard.h"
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

extern "C" void qcom_dsi_backlight_display_power(bool on) __attribute__((weak_import));
extern "C" void qcom_pmic_flash_sleep_quiesce(void) __attribute__((weak_import));
extern "C" void qcom_camera_idle(void) __attribute__((weak_import));
extern "C" void sheng_wifi_awdl_sleep_quiesce(void) __attribute__((weak_import));
extern "C" void sheng_wifi_sleep_radio(int sleeping) __attribute__((weak_import));
extern "C" void sheng_bt_sleep_resume(void) __attribute__((weak_import));
extern "C" void boot_reset_watchdog_ping(void) __attribute__((weak_import));
extern "C" int boot_reset_watchdog_sleep_suspend(void) __attribute__((weak_import));
extern "C" void boot_reset_watchdog_sleep_resume(void) __attribute__((weak_import));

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

enum FuxiWakeSource {
    FuxiWakeNone = 0,
    FuxiWakePower = 1,
    FuxiWakeTouch = 2,
    FuxiWakeRaise = 3,
};

volatile int gWakeSource = FuxiWakeNone;
volatile uint32_t gWakePulsesAtSleep = 0;
IOMemoryMap *gPdcMap = nullptr;
volatile uint32_t *gPdcVa = nullptr;
uint32_t gPdcVersion = 0;
bool gTouchPdcReady = false;
volatile uint32_t gTouchPdcIrqs = 0;

const uint32_t kFuxiWakeSpis[] = {
    kButtonsWakeIntid,
    kTouchWakeIntid,
    kTouchPdcWakeIntid,
    kSensorsWakeIntid,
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
    unsigned ttwEnabled = 1;
    (void)PE_parse_boot_argn("tap-to-wake", &ttwEnabled, sizeof ttwEnabled);
    if (!ttwEnabled || !armcpu_spi_attach) return false;
    IODeviceMemory *memory = IODeviceMemory::withRange(kPdcBase, kPdcSize);
    gPdcMap = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (memory) memory->release();
    gPdcVa = gPdcMap ? reinterpret_cast<volatile uint32_t *>(gPdcMap->getVirtualAddress()) : nullptr;
    if (!gPdcVa) return false;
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
        return false;
    }
    gTouchPdcReady = true;
    return true;
}

void fuxiSleepPrepare(void) {
    gWakeSource = FuxiWakeNone;
    gWakePulsesAtSleep = (&fuxi_buttons_wake_pulses) ? fuxi_buttons_wake_pulses : 0u;
    if (gTouchPdcReady) setTouchPdcEnabled(true);
    native_sleep_board_stats[1] = native_sleep_board_stats[1] + 1;
    sheng_sleep_stats[1] = sheng_sleep_stats[1] + 1;
}

int fuxiSleepShouldWake(uint32_t intid) {
    if (intid == kButtonsWakeIntid) {
        if (&fuxi_buttons_sleep_should_wake && fuxi_buttons_sleep_should_wake()) {
            gWakeSource = FuxiWakePower;
            native_sleep_board_stats[3] = native_sleep_board_stats[3] + 1;
            native_sleep_board_stats[6] = static_cast<int32_t>(intid);
            sheng_sleep_stats[3] = sheng_sleep_stats[3] + 1;
            return 1;
        }
        native_sleep_board_stats[5] = native_sleep_board_stats[5] + 1;
        return 0;
    }
    if (intid == kTouchWakeIntid || intid == kTouchPdcWakeIntid) {
        if (&fuxi_touch_sleep_should_wake && fuxi_touch_sleep_should_wake()) {
            gWakeSource = FuxiWakeTouch;
            native_sleep_board_stats[4] = native_sleep_board_stats[4] + 1;
            native_sleep_board_stats[6] = static_cast<int32_t>(intid);
            sheng_sleep_stats[2] = sheng_sleep_stats[2] + 1;
            return 1;
        }
        native_sleep_board_stats[5] = native_sleep_board_stats[5] + 1;
        return 0;
    }
    if (intid == kSensorsWakeIntid) {
        if (&fuxi_sensors_sleep_should_wake && fuxi_sensors_sleep_should_wake()) {
            gWakeSource = FuxiWakeRaise;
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

const struct armcpu_sleep_board kFuxiSleepBoard = {
    .prepare = fuxiSleepPrepare,
    .should_wake = fuxiSleepShouldWake,
    .restore = fuxiSleepRestore,
    .wake_spis = kFuxiWakeSpis,
    .wake_spi_count = sizeof(kFuxiWakeSpis) / sizeof(kFuxiWakeSpis[0]),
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

IOReturn fuxiSleepWake(void *, void *, natural_t message, IOService *, void *, vm_size_t) {
    IOPMrootDomain *root = IOService::getPMRootDomain();
    switch (message) {
    case kIOMessageSystemWillSleep:
        __atomic_store_n(&sheng_system_sleeping, 1u, __ATOMIC_RELEASE);
        if (&sheng_audio_sleep_quiesce) sheng_audio_sleep_quiesce();
        if (&sheng_bt_sleep_quiesce) sheng_bt_sleep_quiesce();
        if (&sheng_gpu_sleep_quiesce) sheng_gpu_sleep_quiesce();
        if (&sheng_cpufreq_sleep_quiesce) sheng_cpufreq_sleep_quiesce();
        if (&sheng_wifi_awdl_sleep_quiesce) sheng_wifi_awdl_sleep_quiesce();
        if (&sheng_wifi_sleep_radio) sheng_wifi_sleep_radio(1);
        if (&qcom_pmic_flash_sleep_quiesce) qcom_pmic_flash_sleep_quiesce();
        if (&qcom_camera_idle) qcom_camera_idle();
        if (&qcom_dsi_backlight_display_power) qcom_dsi_backlight_display_power(false);
        sheng_sleep_stats[6] = sheng_sleep_stats[6] + 1;
        break;
    case kIOMessageSystemWillNotSleep:
        __atomic_store_n(&sheng_system_sleeping, 0u, __ATOMIC_RELEASE);
        if (&qcom_dsi_backlight_display_power) qcom_dsi_backlight_display_power(true);
        if (&sheng_wifi_sleep_radio) sheng_wifi_sleep_radio(0);
        if (&sheng_bt_sleep_resume) sheng_bt_sleep_resume();
        if (&sheng_audio_sleep_resume) sheng_audio_sleep_resume();
        break;
    case kIOMessageSystemWillPowerOn:
        if (root && gWakeSource != FuxiWakeNone)
            root->claimSystemWakeEvent(root, kWakeEventSource, wakeReasonName(gWakeSource));
        break;
    case kIOMessageSystemHasPoweredOn: {
        const int wakeSource = gWakeSource;
        gWakeSource = FuxiWakeNone;
        __atomic_store_n(&sheng_system_sleeping, 0u, __ATOMIC_RELEASE);
        if (&qcom_dsi_backlight_display_power) qcom_dsi_backlight_display_power(true);
        if (&sheng_wifi_sleep_radio) sheng_wifi_sleep_radio(0);
        if (&sheng_bt_sleep_resume) sheng_bt_sleep_resume();
        if (&sheng_audio_sleep_resume) sheng_audio_sleep_resume();
        sheng_sleep_stats[7] = sheng_sleep_stats[7] + 1;
        if (root && wakeSource != FuxiWakeNone)
            root->requestUserActive(root, wakeReasonName(wakeSource));
        if ((wakeSource == FuxiWakeTouch || wakeSource == FuxiWakeRaise) && &fuxi_hid_send_wake_pulse) {
            const uint32_t curPulses = (&fuxi_buttons_wake_pulses) ? fuxi_buttons_wake_pulses : 0u;
            if (curPulses == gWakePulsesAtSleep) {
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
    const bool pdcTouchOk = setupTouchPdcWake();
    int rc = -1;
    for (unsigned tries = 0; tries <= 240; ++tries) {
        rc = armcpu_sleep_register(&kFuxiSleepBoard);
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
    IOLog("[fuxi-sleep] registered SM8550 platform sleep (wake INTIDs: %u power, %u touch, %u touch-pdc[%u,pdc=0x%x], %u sensors)\n",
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
