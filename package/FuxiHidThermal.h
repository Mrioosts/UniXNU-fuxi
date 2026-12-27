/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Pure-C specification and conversion helpers for FuxiHidThermal (V57AP thermalmonitord HID).
 *
 * Provenance (live V57AP 24A446 /usr/libexec/thermalmonitord + /System/Library/ThermalMonitor/V57AP-Info.plist):
 *   - HidSensors::createHIDEventSystemObject matches (0xff00, 5), (0xff08, 1), and (0x20, 0x31).
 *   - V57AP-Info.plist declares exactly 2 non-synthetic HID temperature sensors:
 *       [0] matchName="Tarc",          4CharCode='Tarc' (0x54617263), requiresWatchDog=false
 *       [1] matchName="NAND CH0 temp", 4CharCode='TN0n' (0x544e306e), infoOnly=true, requiresWatchDog=false
 *   - Neither sensor feeds hotspots (DieTempHS) or DecisionTreeTable; both are read-only telemetry
 *     backed by real SM8550 PMK8550 xo_therm and TSENS1 mem-thermal readings.
 */
#ifndef FUXI_HID_THERMAL_H
#define FUXI_HID_THERMAL_H

#include <stdint.h>

#define FUXI_HID_THERMAL_USAGE_PAGE         0xff00u /* kHIDPage_AppleVendor */
#define FUXI_HID_THERMAL_USAGE              5u      /* kHIDUsage_AppleVendor_TemperatureSensor */
#define FUXI_HID_EVENT_TYPE_TEMPERATURE     15u     /* kIOHIDEventTypeTemperature */
/* V57AP 24A446 IOHIDFamily binary-verified continuous-time bit in IOHIDEvent::_options (+0x48 bit 7):
 * IOHIDEvent::setTimeStamp(ts, 1) (0xfffffe000a0e4cb0) sets 0x80, IOHIDEvent::getTimeStamp /
 * getTimeStampOfType (0xfffffe000a0e4c30/70) test bit 7, and temperatureEvent (0xfffffe000a0e5858)
 * stores its options argument directly into _options (+0x48). */
#define FUXI_HID_EVENT_OPT_CONTINUOUS_TIME  0x80u
#define FUXI_HID_THERMAL_SENSOR_COUNT       2u
#define FUXI_HID_THERMAL_MIN_MC             (-40000)
#define FUXI_HID_THERMAL_MAX_MC             150000
#define FUXI_HID_THERMAL_DEFAULT_INTERVAL_US 1000000u   /* 1 s default (matches V57AP AppleTemperatureSensor) */
#define FUXI_HID_THERMAL_MIN_INTERVAL_US     100000u    /* 100 ms floor */
#define FUXI_HID_THERMAL_MAX_INTERVAL_US     300000000u /* 300 s ceiling */
#define FUXI_HID_THERMAL_CACHE_MAX_AGE_NS    UINT64_C(30000000000) /* 30 s bounded cache staleness */

typedef struct {
    const char *product;
    uint32_t location_id;
} FuxiHidThermalSpec;

static inline const FuxiHidThermalSpec *fuxi_hid_thermal_spec(unsigned index)
{
    static const FuxiHidThermalSpec kSpecs[FUXI_HID_THERMAL_SENSOR_COUNT] = {
        {"Tarc", 0x54617263u},          /* 'Tarc' */
        {"NAND CH0 temp", 0x544e306eu}, /* 'TN0n' */
    };
    return index < FUXI_HID_THERMAL_SENSOR_COUNT ? &kSpecs[index] : (const FuxiHidThermalSpec *)0;
}

/* Convert millidegrees Celsius to Apple IOFixed (Q16.16 signed degrees Celsius), zero-FP. */
static inline int32_t fuxi_hid_thermal_mc_to_fixed(int32_t mc)
{
    if (mc < FUXI_HID_THERMAL_MIN_MC) mc = FUXI_HID_THERMAL_MIN_MC;
    if (mc > FUXI_HID_THERMAL_MAX_MC) mc = FUXI_HID_THERMAL_MAX_MC;
    return (int32_t)(((int64_t)mc * 65536LL) / 1000LL);
}

/* Pick real SM8550 sensor reading (primary sensor with SM8550 AOSS TSENS fallback). */
static inline int32_t fuxi_hid_thermal_select_mc(unsigned index, int32_t xo_mc, int32_t mem_mc,
                                                 int32_t other_mc, int32_t none_sentinel)
{
    const int32_t primary = (index == 0u) ? xo_mc : ((index == 1u) ? mem_mc : none_sentinel);
    if (primary != none_sentinel) return primary;
    return other_mc;
}

static inline int fuxi_hid_thermal_matching_accepts(int has_event_type, uint32_t event_type)
{
    return (!has_event_type || event_type == FUXI_HID_EVENT_TYPE_TEMPERATURE) ? 1 : 0;
}

/* Clamp ReportInterval (us) to V57AP AppleTemperatureSensor bounds; 0 restores default 1 s. */
static inline uint32_t fuxi_hid_thermal_clamp_report_interval_us(uint32_t interval_us)
{
    if (interval_us == 0u) return FUXI_HID_THERMAL_DEFAULT_INTERVAL_US;
    if (interval_us < FUXI_HID_THERMAL_MIN_INTERVAL_US) return FUXI_HID_THERMAL_MIN_INTERVAL_US;
    if (interval_us > FUXI_HID_THERMAL_MAX_INTERVAL_US) return FUXI_HID_THERMAL_MAX_INTERVAL_US;
    return interval_us;
}

/* Last-valid reading cache so transient TSENS/SPMI misses do not return nullptr to thermalmonitord. */
typedef struct {
    int32_t last_mc;
    uint64_t last_valid_ns;
    uint8_t valid;
} FuxiHidThermalCache;

static inline void fuxi_hid_thermal_cache_init(FuxiHidThermalCache *c)
{
    if (!c) return;
    c->last_mc = 0;
    c->last_valid_ns = 0ull;
    c->valid = 0u;
}

/* Resolve live_mc against bounded-staleness cache.
 * Valid readings update the cache; transient none_sentinel returns cached value within max_age_ns. */
static inline int32_t fuxi_hid_thermal_cache_resolve(
    FuxiHidThermalCache *c,
    int32_t live_mc,
    int32_t none_sentinel,
    uint64_t now_ns,
    uint64_t max_age_ns)
{
    if (live_mc != none_sentinel) {
        if (c) {
            c->last_mc = live_mc;
            c->last_valid_ns = now_ns;
            c->valid = 1u;
        }
        return live_mc;
    }
    if (c && c->valid) {
        if (now_ns >= c->last_valid_ns && (now_ns - c->last_valid_ns) <= max_age_ns) {
            return c->last_mc;
        }
        if (now_ns < c->last_valid_ns && (c->last_valid_ns - now_ns) <= 100000000ull) {
            return c->last_mc;
        }
    }
    return none_sentinel;
}

#endif
