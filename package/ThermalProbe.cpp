// SPDX-License-Identifier: BSD-2-Clause-Patent
// Read-only SM8550 TSENS + EPSS LMh sampler for Xiaomi 13 (fuxi), aligned with UniXNU-sheng.
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include "ThermalProbe.h"
#include "ThermalPolicy.h"

extern "C" {
volatile uint32_t native_thermal_info[9];
volatile int32_t native_thermal_mc[THERMAL_CONTROLLERS][THERMAL_SENSORS];
volatile uint32_t native_thermal_over[THERMAL_CONTROLLERS];
volatile int32_t native_thermal_now[THERMAL_GROUPS], native_thermal_peak[THERMAL_GROUPS];
volatile uint32_t native_thermal_lmh[3][8];
volatile int32_t native_thermal_limit[3][8];
// Latest pmk8550_xo_therm (0x044) reading in millidegrees C (updated by ShengBattery ADC5 Gen3).
volatile int32_t native_fuxi_xo_mc = THERMAL_NONE;
// Stateful pmk8550_xo_therm hysteresis tier (0=nominal/moderate/heavy, 1=trapping 78 C, 2=debounced critical 80 C).
volatile uint32_t native_fuxi_xo_tier = 0;
// Monotonic valid-sample sequence incremented by ShengBattery.cpp on every fresh ADC5 XO sample.
extern volatile uint32_t native_fuxi_xo_seq __attribute__((weak_import));

extern volatile uint32_t sheng_system_sleeping __attribute__((weak_import));
extern volatile uint32_t native_legacy_panel_off __attribute__((weak_import));
extern volatile uint32_t native_external_display_active __attribute__((weak_import));
extern volatile uint32_t sheng_thermal_pressure_level __attribute__((weak_import));
void sheng_thermal_level_tick(void) __attribute__((weak_import));
void sheng_thermal_probe(void);
void sheng_thermal_sample(void);
unsigned sheng_thermal_row(unsigned index, char *row, unsigned size);
bool sheng_thermal_boost_snapshot(ShengThermalBoostSnapshot *out);
}

namespace {
constexpr uint64_t kGicd = 0x17100000;
constexpr uint32_t kGicdIspendr1 = 0x204;
static const unsigned kLimitSpi[3] SHENG_THERMAL_RO_CONST = {30, 31, 19};

struct Window {IOMemoryMap *map; volatile uint32_t *va;};
Window gTm[THERMAL_CONTROLLERS], gSrot[THERMAL_CONTROLLERS], gGicd;
uint32_t gCtrl[THERMAL_CONTROLLERS];
bool gReady;
volatile uint8_t gBusy;
unsigned gPeriodMs;

bool mapWindow(Window &w, uint64_t base) {
    IODeviceMemory *memory = IODeviceMemory::withRange(base, THERMAL_WINDOW);
    w.map = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (memory) memory->release();
    w.va = w.map ? reinterpret_cast<volatile uint32_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}
uint32_t rd(const Window &w, uint32_t reg) {return w.va[reg / 4];}

void sampleTemperatures() {
    int32_t mc[THERMAL_CONTROLLERS][THERMAL_SENSORS];
    for (unsigned c = 0; c < THERMAL_CONTROLLERS; ++c) {
        uint32_t upper = 0, critical = 0;
        for (unsigned s = 0; s < THERMAL_SENSORS; ++s) {
            mc[c][s] = THERMAL_NONE;
            if (!thermal_sensor_enabled(gCtrl[c], s)) continue;
            uint32_t status[THERMAL_READ_TRIES];
            unsigned reads = 0;
            do status[reads] = rd(gTm[c], THERMAL_TM_STATUS + 4 * s);
            while (!(status[reads++] & THERMAL_STATUS_VALID) && reads < THERMAL_READ_TRIES);
            int32_t value = THERMAL_NONE;
            if (thermal_pick(status, reads, &value)) mc[c][s] = value;
            __atomic_store_n(&native_thermal_mc[c][s], mc[c][s], __ATOMIC_RELEASE);
            const uint32_t flags = (status[reads - 1] >> THERMAL_STATUS_FLAGS_SHIFT) & THERMAL_STATUS_FLAGS_MASK;
            if (flags & 4) upper |= 1u << s;
            if (flags & 0x18) critical |= 1u << s;
        }
        __atomic_store_n(&native_thermal_over[c], upper | (critical << 16), __ATOMIC_RELEASE);
    }
    int32_t now[THERMAL_GROUPS];
    thermal_groups(mc, now);
    for (unsigned g = 0; g < THERMAL_GROUPS; ++g) {
        __atomic_store_n(&native_thermal_now[g], now[g], __ATOMIC_RELEASE);
        const int32_t peak = __atomic_load_n(&native_thermal_peak[g], __ATOMIC_RELAXED);
        if (now[g] != THERMAL_NONE && (peak == THERMAL_NONE || now[g] > peak))
            __atomic_store_n(&native_thermal_peak[g], now[g], __ATOMIC_RELEASE);
    }
}

// Only poll the single GICD ISPENDR1 register feeding native_thermal_lmh[d][7] (the LMh pending
// bit actually consumed by CpuFreqProbe); avoid ~30 unread uncached EPSS MMIO reads every 100 ms.
void sampleDomains() {
    const uint32_t pending = gGicd.va ? rd(gGicd, kGicdIspendr1) : 0u;
    for (unsigned d = 0; d < 3; ++d) {
        native_thermal_lmh[d][7] = gGicd.va ? ((pending >> kLimitSpi[d]) & 1u) : 2u;
    }
}

IOLock *gBoostLock = nullptr;
IOLock *gBoostSnapLock = nullptr;
ShengThermalBoostSnapshot gBoostSnap = {};
FuxiXoThermalState gXoState = {};
volatile uint32_t gXoLevel = 0u;

uint32_t readPanelOff() {
    const uint32_t internalOff =
        (&native_legacy_panel_off && __atomic_load_n(&native_legacy_panel_off, __ATOMIC_ACQUIRE) != 0) ? 1u : 0u;
    const uint32_t extActive =
        (&native_external_display_active && __atomic_load_n(&native_external_display_active, __ATOMIC_ACQUIRE) != 0) ? 1u : 0u;
    return (internalOff && !extActive) ? 1u : 0u;
}

uint32_t readSleeping() {
    return (&sheng_system_sleeping && __atomic_load_n(&sheng_system_sleeping, __ATOMIC_ACQUIRE) != 0) ? 1u : 0u;
}

uint32_t computeFoldedPressure(uint32_t xoLevel) {
    uint32_t pressure = &sheng_thermal_pressure_level
        ? __atomic_load_n(&sheng_thermal_pressure_level, __ATOMIC_ACQUIRE) : 0u;
    // Progressive debounced pmk8550_xo_therm level (0..4): 70/74/78 C + 3-sample debounced 80 C.
    // Note: mdmss-0..3 (102/105 C) is modem-only in MiCode and must NOT throttle CPU/GPU.
    if (xoLevel > pressure) pressure = xoLevel;
    return pressure;
}

void publishBoostSnapshot(uint32_t sampleCount, uint32_t xoLevel) {
    if (!gBoostLock) return;
    uint64_t doneNs = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &doneNs);
    const uint32_t effPeriodMs = gPeriodMs ? thermal_sampler_period_ms(gPeriodMs, 0u, readPanelOff()) : 0u;
    const uint32_t pressure = computeFoldedPressure(xoLevel);
    const uint32_t overAny = (__atomic_load_n(&native_thermal_over[0], __ATOMIC_ACQUIRE) |
                              __atomic_load_n(&native_thermal_over[1], __ATOMIC_ACQUIRE) |
                              __atomic_load_n(&native_thermal_over[2], __ATOMIC_ACQUIRE)) != 0 ? 1u : 0u;
    int32_t cpuMc[3];
    for (unsigned d = 0; d < 3; ++d) {
        cpuMc[d] = __atomic_load_n(&native_thermal_now[THERMAL_GROUP_CPU_D0 + d], __ATOMIC_ACQUIRE);
    }
    const int32_t gpuMc = __atomic_load_n(&native_thermal_now[THERMAL_GROUP_GPU], __ATOMIC_ACQUIRE);
    const int32_t memMc = __atomic_load_n(&native_thermal_mc[1][9], __ATOMIC_ACQUIRE);
    IOLockLock(gBoostLock);
    gBoostSnap.sample_ns = doneNs;
    gBoostSnap.period_ms = effPeriodMs;
    gBoostSnap.sample_count = sampleCount;
    gBoostSnap.over_any = overAny;
    for (unsigned d = 0; d < 3; ++d) {
        gBoostSnap.cpu_mc[d] = cpuMc[d];
        gBoostSnap.lmh_pending[d] = native_thermal_lmh[d][7];
    }
    gBoostSnap.gpu_mc = gpuMc;
    gBoostSnap.mem_mc = memMc;
    gBoostSnap.pressure_level = pressure;
    IOLockUnlock(gBoostLock);
}

void refreshBoostSnapshotPressure() {
    if (!gBoostLock) return;
    const uint32_t xoLevel = __atomic_load_n(&gXoLevel, __ATOMIC_ACQUIRE);
    const uint32_t pressure = computeFoldedPressure(xoLevel);
    IOLockLock(gBoostLock);
    gBoostSnap.pressure_level = pressure;
    IOLockUnlock(gBoostLock);
}

void samplerThread(void *, wait_result_t) {
    bool wasSleeping = false;
    unsigned tickAccumMs = 500u;
    for (;;) {
        const uint32_t sleeping = readSleeping();
        const uint32_t panelOff = readPanelOff();
        const uint32_t period = thermal_sampler_period_ms(gPeriodMs, sleeping, panelOff);
        if (period == 0u) {
            wasSleeping = true;
            IOSleep(100);
            continue;
        }
        if (wasSleeping) {
            wasSleeping = false;
            tickAccumMs = 500u;
        }
        IOSleep(period);
        if (readSleeping()) {
            wasSleeping = true;
            continue;
        }
        sheng_thermal_sample();
        tickAccumMs += period;
        if (tickAccumMs >= 500u) {
            tickAccumMs = 0u;
            if (sheng_thermal_level_tick) {
                sheng_thermal_level_tick();
                refreshBoostSnapshotPressure();
            }
        }
    }
}

}  // namespace

extern "C" bool sheng_thermal_boost_snapshot(ShengThermalBoostSnapshot *out) {
    if (!out) return false;
    IOLock *lock = __atomic_load_n(&gBoostSnapLock, __ATOMIC_ACQUIRE);
    if (!lock) return false;
    IOLockLock(lock);
    const ShengThermalBoostSnapshot copy = gBoostSnap;
    IOLockUnlock(lock);
    if (copy.sample_count == 0 || copy.sample_ns == 0) return false;
    *out = copy;
    return true;
}

extern "C" void sheng_thermal_sample(void) {
    if (!gReady || readSleeping() || __atomic_test_and_set(&gBusy, __ATOMIC_ACQUIRE)) return;
    sampleTemperatures();
    sampleDomains();
    const uint32_t count = __atomic_load_n(&native_thermal_info[1], __ATOMIC_RELAXED) + 1u;
    __atomic_store_n(&native_thermal_info[1], count, __ATOMIC_RELEASE);
    __atomic_store_n(&native_thermal_info[0], 2u, __ATOMIC_RELEASE);
    const int hasXoSeq = (&native_fuxi_xo_seq != nullptr) ? 1 : 0;
    const uint32_t xoSeq = hasXoSeq ? __atomic_load_n(&native_fuxi_xo_seq, __ATOMIC_ACQUIRE) : 0u;
    const int32_t xoMc = __atomic_load_n(&native_fuxi_xo_mc, __ATOMIC_ACQUIRE);
    const uint32_t xoLevel = fuxi_thermal_xo_level_step_seq(&gXoState, xoMc, hasXoSeq, xoSeq);
    const uint32_t xoTier = (xoLevel >= 4u) ? 2u : ((xoLevel >= 3u) ? 1u : 0u);
    __atomic_store_n(&gXoLevel, xoLevel, __ATOMIC_RELEASE);
    __atomic_store_n(&native_fuxi_xo_tier, xoTier, __ATOMIC_RELEASE);
    publishBoostSnapshot(count, xoLevel);
    __atomic_clear(&gBusy, __ATOMIC_RELEASE);
}

extern "C" void sheng_thermal_probe(void) {
    unsigned mode = 0, periodMs = 0, cpufreqBoost = 0;
    const bool hasThermal = PE_parse_boot_argn("thermal", &mode, sizeof(mode)) != 0;
    PE_parse_boot_argn("thermal-ms", &periodMs, sizeof(periodMs));
    if (!hasThermal && PE_parse_boot_argn("cpufreq-boost", &cpufreqBoost, sizeof(cpufreqBoost)) && cpufreqBoost)
        mode = 1;
    if (mode && !periodMs) periodMs = 100;
    if (!mode || gReady || __atomic_load_n(&native_thermal_info[0], __ATOMIC_ACQUIRE)) return;
    __atomic_store_n(&native_thermal_info[2], (mode & 0xff) | (periodMs << 8), __ATOMIC_RELEASE);
    for (unsigned c = 0; c < THERMAL_CONTROLLERS; ++c) {
        if (!mapWindow(gTm[c], thermal_tm_base[c])) {
            __atomic_store_n(&native_thermal_info[0], 0x10u + c, __ATOMIC_RELEASE);
            return;
        }
        if (!mapWindow(gSrot[c], thermal_srot_base[c])) {
            __atomic_store_n(&native_thermal_info[0], 0x13u + c, __ATOMIC_RELEASE);
            return;
        }
        __atomic_store_n(&native_thermal_info[3 + c], rd(gSrot[c], THERMAL_SROT_VERSION), __ATOMIC_RELEASE);
        gCtrl[c] = rd(gSrot[c], THERMAL_SROT_CTRL);
        __atomic_store_n(&native_thermal_info[6 + c], gCtrl[c], __ATOMIC_RELEASE);
        for (unsigned s = 0; s < THERMAL_SENSORS; ++s)
            __atomic_store_n(&native_thermal_mc[c][s], THERMAL_NONE, __ATOMIC_RELEASE);
    }
    for (unsigned g = 0; g < THERMAL_GROUPS; ++g) {
        __atomic_store_n(&native_thermal_now[g], THERMAL_NONE, __ATOMIC_RELEASE);
        __atomic_store_n(&native_thermal_peak[g], THERMAL_NONE, __ATOMIC_RELEASE);
    }
    for (unsigned d = 0; d < 3; ++d) {
        for (unsigned i = 2; i < 7; ++i) native_thermal_limit[d][i] = THERMAL_NONE;
    }
    mapWindow(gGicd, kGicd);
    gBoostLock = IOLockAlloc();
    fuxi_thermal_xo_init(&gXoState);
    __atomic_store_n(&gXoLevel, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&native_fuxi_xo_tier, 0u, __ATOMIC_RELEASE);
    if (periodMs) gPeriodMs = periodMs < 10 ? 10 : periodMs;
    __atomic_store_n(&native_thermal_info[0], 1u, __ATOMIC_RELEASE);
    gReady = true;
    sheng_thermal_sample();
    if (gBoostLock) __atomic_store_n(&gBoostSnapLock, gBoostLock, __ATOMIC_RELEASE);
    {
        char row[256];
        if (sheng_thermal_row(0, row, sizeof(row))) printf("[fuxi-thermal] %s (period=%u ms)\n", row, gPeriodMs);
    }
    if (periodMs) {
        thread_t thread = nullptr;
        if (kernel_thread_start(samplerThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    }
}

extern "C" unsigned sheng_thermal_row(unsigned index, char *row, unsigned size) {
    if (!gReady || !row || size < 2) return 0;
    if (index == 0) {
        int32_t now[THERMAL_GROUPS], peak[THERMAL_GROUPS];
        for (unsigned g = 0; g < THERMAL_GROUPS; ++g) {
            now[g] = __atomic_load_n(&native_thermal_now[g], __ATOMIC_ACQUIRE);
            peak[g] = __atomic_load_n(&native_thermal_peak[g], __ATOMIC_ACQUIRE);
        }
        return thermal_row_groups(row, size, __atomic_load_n(&native_thermal_info[1], __ATOMIC_ACQUIRE), now, peak);
    }
    if (index == 1) {
        uint32_t lmh[3][8];
        for (unsigned d = 0; d < 3; ++d) for (unsigned i = 0; i < 8; ++i) lmh[d][i] = native_thermal_lmh[d][i];
        return thermal_row_lmh(row, size, lmh);
    }
    if (index == 2) {
        int32_t limit[3][8];
        for (unsigned d = 0; d < 3; ++d) for (unsigned i = 0; i < 8; ++i) limit[d][i] = native_thermal_limit[d][i];
        return thermal_row_limit(row, size, limit);
    }
    const unsigned c = index - 3;
    if (c >= THERMAL_CONTROLLERS) return 0;
    int32_t mc[THERMAL_SENSORS];
    for (unsigned s = 0; s < THERMAL_SENSORS; ++s) mc[s] = __atomic_load_n(&native_thermal_mc[c][s], __ATOMIC_ACQUIRE);
    return thermal_row_raw(row, size, c,
                           __atomic_load_n(&native_thermal_info[3 + c], __ATOMIC_ACQUIRE),
                           __atomic_load_n(&native_thermal_info[6 + c], __ATOMIC_ACQUIRE),
                           __atomic_load_n(&native_thermal_over[c], __ATOMIC_ACQUIRE), mc);
}
