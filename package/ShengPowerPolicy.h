// SPDX-License-Identifier: BSD-2-Clause-Patent
// Shared power-policy ABI between FuxiClpc / root-only sysctls (BootDiagExport.c) and board
// hardware drivers (battery, OLED backlight, sleep, CPU/GPU DVFS, audio, bluetooth).
// Pure inline helpers are freestanding C11/C++17 safe for host unit tests.
#ifndef SHENG_POWER_POLICY_H
#define SHENG_POWER_POLICY_H

#include <stdint.h>
#ifndef __cplusplus
#include <stdbool.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

#ifdef __cplusplus
#define SHENG_PM_ENUM enum : uint32_t
#else
#define SHENG_PM_ENUM enum
#endif

// Effective platform power mode (kern.unixnu_power_mode).
SHENG_PM_ENUM {
    SHENG_PM_AUTO = 0u,
    SHENG_PM_LOW_POWER = 1u,
    SHENG_PM_HIGH_POWER = 2u,
};

// Bitmask of platform PM settings and live AC state (sheng_pm_settings_mask).
SHENG_PM_ENUM {
    SHENG_PM_BIT_SLEEP_ON_PWR_BTN  = (1u << 0),
    SHENG_PM_BIT_WAKE_ON_AC        = (1u << 2),
    SHENG_PM_BIT_DISPLAY_DIM       = (1u << 3),
    SHENG_PM_BIT_SILENT_RUNNING    = (1u << 4),
    SHENG_PM_BIT_PRO_MODE          = (1u << 5),
    SHENG_PM_BIT_AC_CONNECTED      = (1u << 16),
    SHENG_PM_SETTINGS_DEFAULT      = SHENG_PM_BIT_SLEEP_ON_PWR_BTN |
                                     SHENG_PM_BIT_WAKE_ON_AC |
                                     SHENG_PM_BIT_DISPLAY_DIM,
};

// Bounds for opt-in battery charge limit.
SHENG_PM_ENUM {
    SHENG_CHARGE_LIMIT_OFF   = 0u,
    SHENG_CHARGE_LIMIT_MIN   = 60u,
    SHENG_CHARGE_LIMIT_MAX   = 95u,
    SHENG_CHARGE_LIMIT_HYST  = 2u,
};

#undef SHENG_PM_ENUM

#if defined(SHENG_POWER_POLICY_IMPL)
#define SHENG_PM_WEAK
#define SHENG_PM_PRESENT(sym) (1)
#else
#define SHENG_PM_WEAK __attribute__((weak_import))
#define SHENG_PM_PRESENT(sym) (&(sym) != 0)
#endif

// Shared atomic globals defined in ShengPowerPolicy.cpp.
extern volatile uint32_t sheng_power_mode SHENG_PM_WEAK;
extern volatile uint32_t sheng_pm_settings_mask SHENG_PM_WEAK;
extern volatile uint32_t sheng_charge_limit_pct SHENG_PM_WEAK;
// [0] stage (1 probing, 2 ready), [1] PM setting callbacks, [2] userspace mode overrides, [3] AC updates.
extern volatile int32_t sheng_power_policy_stats[4] SHENG_PM_WEAK;

// Single canonical C ABI entry points implemented once in ShengPowerPolicy.cpp.
void sheng_power_policy_probe(void) SHENG_PM_WEAK;
void sheng_power_policy_set_mode(uint32_t mode, int from_userspace) SHENG_PM_WEAK;
void sheng_power_policy_set_ac(int connected) SHENG_PM_WEAK;
uint32_t sheng_power_read_mode(void) SHENG_PM_WEAK;
uint32_t sheng_backlight_lpm_scale(uint32_t level) SHENG_PM_WEAK;

// Weak-import sleep quiesce and runtime actuation hooks provided by board drivers.
void sheng_cpufreq_sleep_quiesce(void) __attribute__((weak_import));
void sheng_gpu_sleep_quiesce(void) __attribute__((weak_import));
void sheng_audio_sleep_quiesce(void) __attribute__((weak_import));
void sheng_audio_sleep_resume(void) __attribute__((weak_import));
void sheng_bt_sleep_quiesce(void) __attribute__((weak_import));
void sheng_backlight_policy_refresh(void) __attribute__((weak_import));
void sheng_battery_charge_limit_refresh(void) __attribute__((weak_import));

// Pure policy validation and evaluation helpers (freestanding, no global state access).
static inline bool sheng_power_mode_valid(uint32_t mode)
{
    return mode <= SHENG_PM_HIGH_POWER;
}

static inline uint32_t sheng_power_setting_apply(uint32_t mask, uint32_t bit, bool enabled)
{
    return enabled ? (mask | bit) : (mask & ~bit);
}

static inline bool sheng_power_setting_enabled(uint32_t settings_mask, uint32_t bit)
{
    return (settings_mask & bit) != 0u;
}

static inline uint32_t sheng_power_effective_mode(uint32_t user_mode, bool user_override, uint32_t settings_mask)
{
    if (user_override) return sheng_power_mode_valid(user_mode) ? user_mode : SHENG_PM_AUTO;
    if (settings_mask & SHENG_PM_BIT_SILENT_RUNNING) return SHENG_PM_LOW_POWER;
    if (settings_mask & SHENG_PM_BIT_PRO_MODE) return SHENG_PM_HIGH_POWER;
    return SHENG_PM_AUTO;
}

static inline bool sheng_power_charge_limit_valid(uint32_t pct)
{
    return pct == SHENG_CHARGE_LIMIT_OFF || (pct >= SHENG_CHARGE_LIMIT_MIN && pct <= SHENG_CHARGE_LIMIT_MAX);
}

// Balanced Low Power Mode OLED DBV scaling (pure freestanding helper):
// keeps 0 off, leaves Auto/HighPower unchanged, and in Low Power Mode scales DBV to 80%
// monotonically with a floor of 1 without mutating the stored user brightness level.
static inline uint32_t sheng_backlight_lpm_scale_for_mode(uint32_t level, uint32_t power_mode)
{
    if (level == 0u || power_mode != SHENG_PM_LOW_POWER) return level;
    const uint32_t scaled = (level * 4u + 2u) / 5u;
    return scaled ? scaled : 1u;
}

// Convenience weak-safe readers for kernel drivers (only linked if called).
static inline uint32_t sheng_power_read_settings(void)
{
    return SHENG_PM_PRESENT(sheng_pm_settings_mask) ? __atomic_load_n(&sheng_pm_settings_mask, __ATOMIC_ACQUIRE) : SHENG_PM_SETTINGS_DEFAULT;
}

static inline bool sheng_power_bit_enabled(uint32_t bit)
{
    return (sheng_power_read_settings() & bit) != 0u;
}

static inline uint32_t sheng_power_read_charge_limit(void)
{
    return SHENG_PM_PRESENT(sheng_charge_limit_pct) ? __atomic_load_n(&sheng_charge_limit_pct, __ATOMIC_ACQUIRE) : SHENG_CHARGE_LIMIT_OFF;
}

#undef SHENG_PM_WEAK
#undef SHENG_PM_PRESENT

#ifdef __cplusplus
}
#endif

#endif
