/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Host ASan+UBSan unit test for FuxiHidThermal V57AP thermalmonitord HID helpers. */
#include <assert.h>
#include <limits.h>
#include <stdio.h>
#include <string.h>

#include "FuxiHidThermal.h"

int main(void)
{
	/* 1. V57AP-Info.plist sensor metadata */
	const FuxiHidThermalSpec *s0 = fuxi_hid_thermal_spec(0u);
	const FuxiHidThermalSpec *s1 = fuxi_hid_thermal_spec(1u);
	assert(s0 && strcmp(s0->product, "Tarc") == 0 && s0->location_id == 0x54617263u);
	assert(s1 && strcmp(s1->product, "NAND CH0 temp") == 0 && s1->location_id == 0x544e306eu);
	assert(fuxi_hid_thermal_spec(2u) == NULL);

	/* 2. Q16.16 fixed-point conversion and clamping */
	assert(fuxi_hid_thermal_mc_to_fixed(0) == 0);
	assert(fuxi_hid_thermal_mc_to_fixed(35000) == 35 * 65536);
	assert(fuxi_hid_thermal_mc_to_fixed(35600) == (int32_t)((35600LL * 65536LL) / 1000LL));
	assert(fuxi_hid_thermal_mc_to_fixed(-10000) == -10 * 65536);
	assert(fuxi_hid_thermal_mc_to_fixed(-999999) == -40 * 65536);
	assert(fuxi_hid_thermal_mc_to_fixed(999999) == 150 * 65536);

	/* 3. Sensor selection + fallback to AOSS TSENS */
	assert(fuxi_hid_thermal_select_mc(0u, 36200, 41000, 44000, INT32_MIN) == 36200);
	assert(fuxi_hid_thermal_select_mc(0u, INT32_MIN, 41000, 44000, INT32_MIN) == 44000);
	assert(fuxi_hid_thermal_select_mc(1u, 36200, 41000, 44000, INT32_MIN) == 41000);
	assert(fuxi_hid_thermal_select_mc(1u, 36200, INT32_MIN, 44000, INT32_MIN) == 44000);
	assert(fuxi_hid_thermal_select_mc(0u, INT32_MIN, INT32_MIN, INT32_MIN, INT32_MIN) == INT32_MIN);

	/* 4. copyMatchingEvent acceptance */
	assert(fuxi_hid_thermal_matching_accepts(0, 0u) == 1);
	assert(fuxi_hid_thermal_matching_accepts(1, FUXI_HID_EVENT_TYPE_TEMPERATURE) == 1);
	assert(fuxi_hid_thermal_matching_accepts(1, 12u) == 0);

	/* 5. Continuous-time option bit (V57AP IOHIDEvent::_options bit 7) and ReportInterval bounds */
	assert(FUXI_HID_EVENT_OPT_CONTINUOUS_TIME == 0x80u);
	assert(fuxi_hid_thermal_clamp_report_interval_us(0u) == FUXI_HID_THERMAL_DEFAULT_INTERVAL_US);
	assert(fuxi_hid_thermal_clamp_report_interval_us(1000u) == FUXI_HID_THERMAL_MIN_INTERVAL_US);
	assert(fuxi_hid_thermal_clamp_report_interval_us(2000000u) == 2000000u);
	assert(fuxi_hid_thermal_clamp_report_interval_us(999999999u) == FUXI_HID_THERMAL_MAX_INTERVAL_US);

	/* 6. Bounded-staleness last-valid reading cache on transient THERMAL_NONE misses */
	FuxiHidThermalCache cache;
	fuxi_hid_thermal_cache_init(&cache);
	assert(fuxi_hid_thermal_cache_resolve(&cache, INT32_MIN, INT32_MIN, 1000000000ull, FUXI_HID_THERMAL_CACHE_MAX_AGE_NS) == INT32_MIN);
	assert(fuxi_hid_thermal_cache_resolve(&cache, 37500, INT32_MIN, 1000000000ull, FUXI_HID_THERMAL_CACHE_MAX_AGE_NS) == 37500);
	/* Transient read miss within 30 s returns cached 37.5 C */
	assert(fuxi_hid_thermal_cache_resolve(&cache, INT32_MIN, INT32_MIN, 15000000000ull, FUXI_HID_THERMAL_CACHE_MAX_AGE_NS) == 37500);
	assert(fuxi_hid_thermal_cache_resolve(&cache, INT32_MIN, INT32_MIN, 31000000000ull, FUXI_HID_THERMAL_CACHE_MAX_AGE_NS) == 37500);
	/* Expired (> 30 s) stops serving stale temperature */
	assert(fuxi_hid_thermal_cache_resolve(&cache, INT32_MIN, INT32_MIN, 31000000001ull, FUXI_HID_THERMAL_CACHE_MAX_AGE_NS) == INT32_MIN);
	/* Fresh sample refreshes cache */
	assert(fuxi_hid_thermal_cache_resolve(&cache, 41200, INT32_MIN, 32000000000ull, FUXI_HID_THERMAL_CACHE_MAX_AGE_NS) == 41200);
	assert(fuxi_hid_thermal_cache_resolve(&cache, INT32_MIN, INT32_MIN, 33000000000ull, FUXI_HID_THERMAL_CACHE_MAX_AGE_NS) == 41200);

	printf("PASS: fuxi_hid_thermal_host (V57AP Tarc/TN0n + Q16.16 + fallback + matching + interval + cache)\n");
	return 0;
}
