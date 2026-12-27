// SPDX-License-Identifier: BSD-2-Clause-Patent
// Centralized power-policy state for fuxi (SM8550, iOS 27).
// Maintains shared atomic power mode (updated by FuxiClpc / BootDiagExport) and AC state,
// and provides the single canonical definitions of sheng_power_read_mode() and
// sheng_backlight_lpm_scale(uint32_t) consumed by QcomDsiBacklight, CpuFreqProbe, and GpuPowerProbe.
#include <IOKit/IOLib.h>

#define SHENG_POWER_POLICY_IMPL 1
#include "ShengPowerPolicy.h"

extern "C" {
volatile uint32_t sheng_power_mode = SHENG_PM_AUTO;
volatile uint32_t sheng_pm_settings_mask = SHENG_PM_SETTINGS_DEFAULT;
volatile uint32_t sheng_charge_limit_pct = SHENG_CHARGE_LIMIT_OFF;
volatile int32_t sheng_power_policy_stats[4];
}

extern "C" uint32_t sheng_power_read_mode(void) {
    return __atomic_load_n(&sheng_power_mode, __ATOMIC_ACQUIRE);
}

extern "C" uint32_t sheng_backlight_lpm_scale(uint32_t level) {
    return sheng_backlight_lpm_scale_for_mode(level, sheng_power_read_mode());
}

extern "C" void sheng_power_policy_set_mode(uint32_t mode, int from_userspace) {
    if (!sheng_power_mode_valid(mode)) return;
    if (from_userspace) {
        __atomic_fetch_add(&sheng_power_policy_stats[2], 1, __ATOMIC_RELAXED);
    }
    const uint32_t prev = __atomic_exchange_n(&sheng_power_mode, mode, __ATOMIC_ACQ_REL);
    if (prev != mode) {
        IOLog("fuxi pm policy: mode %u -> %u (%s)\n", prev, mode, from_userspace ? "userspace" : "clpc");
        if (sheng_backlight_policy_refresh) sheng_backlight_policy_refresh();
    }
}

extern "C" void sheng_power_policy_set_ac(int connected) {
    const uint32_t prev = connected
        ? __atomic_fetch_or(&sheng_pm_settings_mask, SHENG_PM_BIT_AC_CONNECTED, __ATOMIC_ACQ_REL)
        : __atomic_fetch_and(&sheng_pm_settings_mask, ~SHENG_PM_BIT_AC_CONNECTED, __ATOMIC_ACQ_REL);
    const bool was = (prev & SHENG_PM_BIT_AC_CONNECTED) != 0u;
    const bool now = connected != 0;
    if (was != now) __atomic_fetch_add(&sheng_power_policy_stats[3], 1, __ATOMIC_RELAXED);
}

extern "C" void sheng_power_policy_probe(void) {
    int32_t expected = 0;
    if (!__atomic_compare_exchange_n(&sheng_power_policy_stats[0], &expected, 2, false,
                                     __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        return;
    }
}
