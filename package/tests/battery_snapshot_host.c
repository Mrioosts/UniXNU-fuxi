/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Host ASan/UBSan unit test for ShengBattmgr.c snapshot, single-cell BP4G SoC,
 * Mac USB SDP charging, BmCharge mAh unit guard, prop 11 thermal_fcc_ua ceiling,
 * 50W Qi wireless charging (BC_WLS_STATUS_GET 0x34 + XM_PROP_WLSCHARGE_CONTROL_LIMIT 0x47),
 * MaximumCapacityPercent, and AppleSmartBattery AdapterDetails descriptions.
 */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "ShengBattmgr.h"

static void
put32_le(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)(v & 0xffu);
	p[1] = (uint8_t)((v >> 8) & 0xffu);
	p[2] = (uint8_t)((v >> 16) & 0xffu);
	p[3] = (uint8_t)((v >> 24) & 0xffu);
}

static uint32_t
get32_le(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

typedef struct {
	int status;
	int cap_centi;
	int uv;
	int ua_discharge_pos;
	int temp_centi;
	int chg_counter_mah;
	int fg1_rem_mah;
	int fg1_full_mah;
	int usb_online;
	int usb_type;
	int usb_adapter;
	int real_type;
	int usb_limit_ua;
	int usb_uv;
	int usb_ua;
	int wls_online;
	int wls_uv;
	int wls_ua;
	int wls_max_ua;
	int full_uah;
	int design_uah;
	int cycles;
	int power_max_w;
	int pd_verified;
	int thermal_fcc_ceiling_ua;
} CycleSpec;

static void
feed_cycle_spec(ShengBattmgr *bm, const CycleSpec *c)
{
	sheng_battmgr_refresh(bm, 1);
	for (unsigned step = 0; step < 96; ++step) {
		uint8_t req[SHENG_BATTMGR_REQUEST_BYTES];
		uint32_t n = sheng_battmgr_next(bm, req);
		if (!n) break;
		uint32_t op = get32_le(req + 8);
		uint32_t prop = get32_le(req + 16);
		int32_t val = 0;
		/* Verify forbidden dual-cell/dock properties are NEVER requested on single-cell Xiaomi 13 */
		if (op == SHENG_BATTMGR_OP_BOARD_GET) {
			assert(prop != 0xa5u && prop != 0xa6u && prop != 0xa7u && prop != 0xe4u);
		}
		if (op == SHENG_BATTMGR_OP_BOARD_SET) {
			assert(prop != 0xe4u);
		}
		if (op == SHENG_BATTMGR_OP_BATTERY_GET) {
			switch (prop) {
			case 0:  val = c->status; break;
			case 2:  val = 1; break;
			case 4:  val = c->cap_centi; break;
			case 7:  val = c->uv; break;
			case 9:  val = c->ua_discharge_pos; break;
			case 11: val = c->thermal_fcc_ceiling_ua; break;
			case 13: val = c->temp_centi; break;
			case 15: val = c->chg_counter_mah; break;
			case 16: val = c->cycles; break;
			case 17: val = c->design_uah; break;
			case 18: val = c->full_uah; break;
			case 20: val = 2400; break; /* 40 min to full */
			case 21: val = 18000; break; /* 300 min to empty */
			default: val = 0; break;
			}
		} else if (op == SHENG_BATTMGR_OP_USB_GET) {
			switch (prop) {
			case 0: val = c->usb_online; break;
			case 1: val = c->usb_uv; break;
			case 3: val = c->usb_ua; break;
			case 4: val = c->usb_ua; break;
			case 5: val = c->usb_limit_ua > 0 ? c->usb_limit_ua : 500000; break;
			case 6: val = c->usb_type; break;
			case 7: val = c->usb_adapter != 0 ? c->usb_adapter : c->usb_type; break;
			default: val = 0; break;
			}
		} else if (op == SHENG_BATTMGR_OP_WLS_GET) {
			switch (prop) {
			case 0: val = c->wls_online; break;
			case 1: val = c->wls_uv; break;
			case 3: val = c->wls_ua; break;
			case 4: val = c->wls_max_ua; break;
			default: val = 0; break;
			}
		} else if (op == SHENG_BATTMGR_OP_BOARD_GET) {
			switch (prop) {
			case 0x07: val = c->real_type != 0 ? c->real_type : c->usb_type; break;
			case 0x18: val = c->pd_verified; break;
			case 0x33: val = c->power_max_w; break;
			case 0x8a: val = c->fg1_rem_mah; break;
			case 0x8b: val = c->fg1_full_mah; break;
			default: val = 0; break;
			}
		}
		uint8_t rsp[24];
		put32_le(rsp + 0, SHENG_BATTMGR_OWNER);
		put32_le(rsp + 4, SHENG_BATTMGR_TYPE_REQUEST);
		put32_le(rsp + 8, op);
		put32_le(rsp + 12, prop);
		put32_le(rsp + 16, (uint32_t)val);
		put32_le(rsp + 20, 0);
		int r = sheng_battmgr_receive(bm, rsp, sizeof(rsp));
		if (r == BmCycleDone) break;
	}
}

int
main(void)
{
	/* 1. MaximumCapacityPercent rounding & clamping */
	assert(sheng_battmgr_max_capacity_percent(0, 4500) == 0);
	assert(sheng_battmgr_max_capacity_percent(2940, 0) == 0);
	assert(sheng_battmgr_max_capacity_percent(-10, 4500) == 0);
	assert(sheng_battmgr_max_capacity_percent(2940, 4500) == 65);
	assert(sheng_battmgr_max_capacity_percent(3483, 4500) == 77);
	assert(sheng_battmgr_max_capacity_percent(4500, 4500) == 100);
	assert(sheng_battmgr_max_capacity_percent(4700, 4500) == 100);
	assert(sheng_battmgr_max_capacity_percent(1, 4500) == 1);

	/* 2. AdapterDetails.Description, V57AP wireless family table & AdapterPowerTier mapping */
	assert(SHENG_BATTMGR_FAMILY_WIRELESS == 0xe0024001u);
	assert((uint64_t)(int64_t)(int32_t)SHENG_BATTMGR_FAMILY_WIRELESS == 0xffffffffe0024001ULL);
	assert(sheng_battmgr_family_is_wireless(0xe0024001u) == 1);
	assert(sheng_battmgr_family_is_wireless(0xe0024002u) == 1);
	assert(sheng_battmgr_family_is_wireless(0xe0024004u) == 1);
	assert(sheng_battmgr_family_is_wireless(0xe0024005u) == 0); /* excluded in V57AP lookup table */
	assert(sheng_battmgr_family_is_wireless(0xe0024006u) == 1);
	assert(sheng_battmgr_family_is_wireless(0xe0024008u) == 1);
	assert(sheng_battmgr_family_is_wireless(0xe0024009u) == 0);
	assert(sheng_battmgr_family_is_wireless(0xe000400bu) == 0);
	assert(sheng_battmgr_family_is_wireless(0xe000400au) == 0);
	assert(sheng_battmgr_family_is_wireless(0u) == 0);
	assert(strcmp(sheng_battmgr_adapter_description(0xe0024001u), "wireless charger") == 0);
	assert(strcmp(sheng_battmgr_adapter_description(0xe0024008u), "wireless charger") == 0);
	assert(strcmp(sheng_battmgr_adapter_description(0xe000400au), "pd charger") == 0);
	assert(strcmp(sheng_battmgr_adapter_description(0xe0004004u), "usb charger") == 0);
	assert(strcmp(sheng_battmgr_adapter_description(0xe0004009u), "usb charger") == 0);
	assert(strcmp(sheng_battmgr_adapter_description(0xe0004000u), "usb host") == 0);
	assert(strcmp(sheng_battmgr_adapter_description(0xe0004005u), "usb host") == 0);
	assert(strcmp(sheng_battmgr_adapter_description(0xe0004007u), "unknown") == 0);
	assert(sheng_battmgr_adapter_power_tier(-5) == 0u);
	assert(sheng_battmgr_adapter_power_tier(0) == 0u);
	assert(sheng_battmgr_adapter_power_tier(1) == 1u);
	assert(sheng_battmgr_adapter_power_tier(6) == 1u);
	assert(sheng_battmgr_adapter_power_tier(7) == 1u);
	assert(sheng_battmgr_adapter_power_tier(8) == 2u);
	assert(sheng_battmgr_adapter_power_tier(67) == 2u);

	/* 3. Single-cell BP4G MiPPS 67W charging snapshot (no 50% halving, mAh unit preserved, prop 11 ceiling) */
	ShengBattmgr bm;
	ShengBatterySnapshot s;
	sheng_battmgr_init(&bm);
	assert(bm.sdp_limit_ua == 500000u);

	CycleSpec mipps = {
		.status = 1, .cap_centi = 8400, .uv = 4210000, .ua_discharge_pos = -3200000,
		.temp_centi = 2820, .chg_counter_mah = 3354, .fg1_rem_mah = 3354, .fg1_full_mah = 3990,
		.usb_online = 1, .usb_type = 8, .usb_uv = 11000000, .usb_ua = 6100000,
		.wls_online = 0, .wls_uv = -1000, .wls_ua = -1000, .wls_max_ua = -1000,
		.full_uah = 3990000, .design_uah = 4500000, .cycles = 420,
		.power_max_w = 67, .pd_verified = 1, .thermal_fcc_ceiling_ua = 10000000,
	};
	feed_cycle_spec(&bm, &mipps);
	sheng_battmgr_snapshot(&bm, &s);
	assert(s.present == 1);
	assert(s.external == 1 && s.usb_online == 1 && s.wireless == 0 && s.external_known == 1);
	assert(s.charging == 1 && s.fully_charged == 0);
	assert(s.percent == 84);
	assert(s.raw_mah == 3354);
	assert(s.voltage_mv == 4210 && s.current_ma == 3200);
	assert(s.full_mah == 3990 && s.design_mah == 4500 && s.cycles == 420);
	assert(s.adapter_family == 0xe000400au && s.adapter_watts == 67);
	assert(s.charger_vbus_mv == 11000 && s.charger_ibus_ma == 500);
	assert(s.time_to_full_min == 40);
	/* Prop 11 is thermal_fcc_ua (10 A), NOT level count: level max stays 15, FCC clamps to 10 A */
	assert(sheng_battmgr_thermal_level_max(&bm) == 15u);
	sheng_battmgr_set_fcc_ua(&bm, 12200000u);
	assert(bm.fcc_wanted == 10000000u);

	/* 4. Mac USB 2.0 SDP charging with net system draw (current_ma = -180 mA): MUST still show charging=1 */
	CycleSpec mac_sdp = {
		.status = 1, .cap_centi = 7200, .uv = 4080000, .ua_discharge_pos = 180000,
		.temp_centi = 3000, .chg_counter_mah = 2870, .fg1_rem_mah = 0, .fg1_full_mah = 0,
		.usb_online = 1, .usb_type = 1, .usb_uv = 5000000, .usb_ua = 500000,
		.wls_online = 0, .wls_uv = -1000, .wls_ua = -1000, .wls_max_ua = -1000,
		.full_uah = 3990000, .design_uah = 4500000, .cycles = 420,
		.power_max_w = 0, .pd_verified = 0, .thermal_fcc_ceiling_ua = 12200000,
	};
	feed_cycle_spec(&bm, &mac_sdp);
	sheng_battmgr_snapshot(&bm, &s);
	assert(s.external == 1 && s.usb_online == 1 && s.wireless == 0);
	assert(s.charging == 1 && s.current_ma == -180);
	assert(s.percent == 72 && s.raw_mah == 2870); /* BmCharge mAh unit preserved */
	assert(s.adapter_family == 0xe0004000u);
	assert(s.charger_vbus_mv == 5000 && s.charger_ibus_ma == 500);

	/* 5. 50W Qi wireless charging (IDT P9418, USB offline, -1000 sentinel guard, XM_PROP_WLSCHARGE_CONTROL_LIMIT 0x47) */
	CycleSpec qi_50w = {
		.status = 1, .cap_centi = 6100, .uv = 4010000, .ua_discharge_pos = -2100000,
		.temp_centi = 3400, .chg_counter_mah = 2430, .fg1_rem_mah = 2430, .fg1_full_mah = 3990,
		.usb_online = 0, .usb_type = 0, .usb_uv = 0, .usb_ua = 0,
		.wls_online = 1, .wls_uv = 19500000, .wls_ua = 2500000, .wls_max_ua = 2500000,
		.full_uah = 3990000, .design_uah = 4500000, .cycles = 420,
		.power_max_w = 50, .pd_verified = 0, .thermal_fcc_ceiling_ua = 12200000,
	};
	feed_cycle_spec(&bm, &qi_50w);
	sheng_battmgr_snapshot(&bm, &s);
	assert(s.external == 1 && s.usb_online == 0 && s.wireless == 1 && s.charging == 1);
	assert(s.adapter_family == 0xe0024001u && s.adapter_mv == 19500 && s.adapter_ma == 2500 && s.adapter_watts == 49);
	assert(s.charger_vbus_mv == 19500 && s.charger_ibus_ma == 2500);
	assert(sheng_battmgr_family_is_wireless(s.adapter_family) == 1);
	assert(strcmp(sheng_battmgr_adapter_description(s.adapter_family), "wireless charger") == 0);

	/* Verify wireless thermal level write sends OP_BOARD_SET (0x51) prop 0x47 */
	sheng_battmgr_set_wls_thermal_level(&bm, 7);
	uint8_t wreq[SHENG_BATTMGR_REQUEST_BYTES];
	assert(sheng_battmgr_next(&bm, wreq) == SHENG_BATTMGR_REQUEST_BYTES);
	assert(get32_le(wreq + 8) == SHENG_BATTMGR_OP_BOARD_SET);
	assert(get32_le(wreq + 16) == SHENG_BATTMGR_WLS_THERMAL_LEVEL);
	assert(get32_le(wreq + 20) == 7u);
	uint8_t wrsp[24];
	put32_le(wrsp + 0, SHENG_BATTMGR_OWNER);
	put32_le(wrsp + 4, SHENG_BATTMGR_TYPE_REQUEST);
	put32_le(wrsp + 8, SHENG_BATTMGR_OP_BOARD_SET);
	put32_le(wrsp + 12, SHENG_BATTMGR_WLS_THERMAL_LEVEL);
	put32_le(wrsp + 16, 7u);
	put32_le(wrsp + 20, 0u);
	assert(sheng_battmgr_receive(&bm, wrsp, sizeof(wrsp)) == BmAnswer);
	assert(bm.wls_thermal_acked == 7 && bm.wls_thermal_sets == 1);

	/* 6. Unplugged discharging snapshot + Qi -1000 sentinel stays 0 */
	CycleSpec unplugged = {
		.status = 2, .cap_centi = 1800, .uv = 3680000, .ua_discharge_pos = 950000,
		.temp_centi = 2950, .chg_counter_mah = 720, .fg1_rem_mah = 720, .fg1_full_mah = 3990,
		.usb_online = 0, .usb_type = 0, .usb_uv = 0, .usb_ua = 0,
		.wls_online = 0, .wls_uv = -1000, .wls_ua = -1000, .wls_max_ua = -1000,
		.full_uah = 3990000, .design_uah = 4500000, .cycles = 420,
		.power_max_w = 0, .pd_verified = 0, .thermal_fcc_ceiling_ua = 12200000,
	};
	feed_cycle_spec(&bm, &unplugged);
	sheng_battmgr_snapshot(&bm, &s);
	assert(s.external == 0 && s.usb_online == 0 && s.wireless == 0 && s.charging == 0);
	assert(s.percent == 18 && s.critical == 0 && s.current_ma == -950);
	assert(s.adapter_family == 0 && s.adapter_mv == 0 && s.adapter_ma == 0 && s.adapter_watts == 0);
	assert(s.charger_vbus_mv == 0 && s.charger_ibus_ma == 0);
	assert(s.time_to_empty_min == 300);

	/* 7. AdapterDetails nominal voltage snapping (eliminates mV ADC jitter poweradapter storm) */
	assert(sheng_battmgr_adapter_nominal_mv(-1000) == 0);
	assert(sheng_battmgr_adapter_nominal_mv(0) == 0);
	assert(sheng_battmgr_adapter_nominal_mv(5100) == 5000);
	assert(sheng_battmgr_adapter_nominal_mv(5111) == 5000);
	assert(sheng_battmgr_adapter_nominal_mv(5126) == 5000);
	assert(sheng_battmgr_adapter_nominal_mv(4400) == 5000);
	assert(sheng_battmgr_adapter_nominal_mv(5600) == 5000);
	assert(sheng_battmgr_adapter_nominal_mv(9050) == 9000);
	assert(sheng_battmgr_adapter_nominal_mv(11920) == 12000);
	assert(sheng_battmgr_adapter_nominal_mv(15100) == 15000);
	assert(sheng_battmgr_adapter_nominal_mv(19500) == 20000);
	assert(sheng_battmgr_adapter_nominal_mv(10980) == 11000);

	/* 8. Status notification gating (suppress unchanged jitter ticks < 30s; immediate on real change; 30s heartbeat) */
	const ShengBatteryStatusKey base = {
		.percent = 100, .external = 1, .charging = 0, .fully_charged = 1,
		.charge_inhibited = 0, .warn = 0, .critical = 0, .health_good = 1,
		.adapter_family = 0xe0004000u, .adapter_watts = 3,
		.adapter_nom_mv = sheng_battmgr_adapter_nominal_mv(5111), .adapter_ma = 500,
		.ac_pending_drop = 0,
		.slow_charging_reason = 0u,
		.temp_c = sheng_battmgr_quantize_temp_c(1, 2820),
	};
	/* First publish always notifies */
	assert(sheng_battmgr_should_notify_status(NULL, &base, 0, 1000u, 0u, SHENG_BATTMGR_STATUS_HEARTBEAT_MS) == 1);
	assert(sheng_battmgr_should_notify_status(&base, &base, 0, 1000u, 1000u, SHENG_BATTMGR_STATUS_HEARTBEAT_MS) == 1);
	/* Jitter-only ticks (5100 <-> 5111 <-> 5126 mV -> 5000 mV) suppressed below 30s heartbeat */
	ShengBatteryStatusKey jitter = base;
	jitter.adapter_nom_mv = sheng_battmgr_adapter_nominal_mv(5126);
	assert(sheng_battmgr_should_notify_status(&base, &jitter, 1, 3070u, 1000u, SHENG_BATTMGR_STATUS_HEARTBEAT_MS) == 0);
	assert(sheng_battmgr_should_notify_status(&base, &jitter, 1, 30999u, 1000u, SHENG_BATTMGR_STATUS_HEARTBEAT_MS) == 0);
	/* Non-monotonic timestamp safety (now < last) does not falsely trigger */
	assert(sheng_battmgr_should_notify_status(&base, &jitter, 1, 500u, 1000u, SHENG_BATTMGR_STATUS_HEARTBEAT_MS) == 0);
	/* 30s heartbeat fires cleanly */
	assert(sheng_battmgr_should_notify_status(&base, &jitter, 1, 31000u, 1000u, SHENG_BATTMGR_STATUS_HEARTBEAT_MS) == 1);
	/* Real state changes (percent, charging, external, adapter) trigger immediately */
	ShengBatteryStatusKey changed = base;
	changed.percent = 99;
	assert(sheng_battmgr_should_notify_status(&base, &changed, 1, 2000u, 1000u, SHENG_BATTMGR_STATUS_HEARTBEAT_MS) == 1);
	changed = base; changed.charging = 1;
	assert(sheng_battmgr_should_notify_status(&base, &changed, 1, 2000u, 1000u, SHENG_BATTMGR_STATUS_HEARTBEAT_MS) == 1);
	changed = base; changed.external = 0;
	assert(sheng_battmgr_should_notify_status(&base, &changed, 1, 2000u, 1000u, SHENG_BATTMGR_STATUS_HEARTBEAT_MS) == 1);
	changed = base; changed.adapter_nom_mv = 9000;
	assert(sheng_battmgr_should_notify_status(&base, &changed, 1, 2000u, 1000u, SHENG_BATTMGR_STATUS_HEARTBEAT_MS) == 1);
	changed = base; changed.adapter_watts = 67;
	assert(sheng_battmgr_should_notify_status(&base, &changed, 1, 2000u, 1000u, SHENG_BATTMGR_STATUS_HEARTBEAT_MS) == 1);
	changed = base; changed.adapter_family = 0xe000400au;
	assert(sheng_battmgr_should_notify_status(&base, &changed, 1, 2000u, 1000u, SHENG_BATTMGR_STATUS_HEARTBEAT_MS) == 1);
	changed = base; changed.ac_pending_drop = 1;
	assert(sheng_battmgr_should_notify_status(&base, &changed, 1, 2000u, 1000u, SHENG_BATTMGR_STATUS_HEARTBEAT_MS) == 1);
	/* SlowChargingReason and 1C-quantized temp changes trigger immediately without heartbeat lag */
	changed = base; changed.slow_charging_reason = 0x2u;
	assert(sheng_battmgr_should_notify_status(&base, &changed, 1, 2000u, 1000u, 180000u) == 1);
	changed = base; changed.temp_c = sheng_battmgr_quantize_temp_c(1, 2840); /* 28.2C -> 28.4C stays 28C */
	assert(sheng_battmgr_should_notify_status(&base, &changed, 1, 2000u, 1000u, 180000u) == 0);
	changed = base; changed.temp_c = sheng_battmgr_quantize_temp_c(1, 2910); /* 28C -> 29C triggers immediately */
	assert(sheng_battmgr_should_notify_status(&base, &changed, 1, 2000u, 1000u, 180000u) == 1);
	assert(sheng_battmgr_quantize_temp_c(0, 2910) == -1000);
	assert(sheng_battmgr_quantize_temp_c(1, -160) == -2);
	assert(sheng_battmgr_should_notify_status(&base, NULL, 1, 35000u, 1000u, SHENG_BATTMGR_STATUS_HEARTBEAT_MS) == 0);

	/* 9. SDP ICL debounce & sticky 500 mA recovery when upgrading to 9V PD */
	{
		ShengBattmgr lbm;
		sheng_battmgr_init(&lbm);

		/* 9a. Transient 1-cycle SDP (100 mA unconfigured) right at wall-charger attach MUST NOT write 500 mA */
		CycleSpec sdp_100ma = mac_sdp;
		sdp_100ma.usb_limit_ua = 100000;
		feed_cycle_spec(&lbm, &sdp_100ma);
		assert(lbm.limit_due == 0u && lbm.sdp_confirm == 1u);

		/* Upgrading to 9V PD on cycle 2 cancels SDP debounce cleanly */
		CycleSpec pd_9v = mipps;
		pd_9v.usb_type = 1;      /* Xiaomi 13 live ADSP reports BmUsbType=1 even on PD */
		pd_9v.usb_adapter = 6;
		pd_9v.real_type = 6;
		pd_9v.usb_uv = 9000000;
		pd_9v.usb_ua = 2000000;
		pd_9v.usb_limit_ua = 100000;
		feed_cycle_spec(&lbm, &pd_9v);
		assert(lbm.limit_due == 0u && lbm.sdp_confirm == 0u);

		/* 9b. High-voltage (>6V) with stale BmUsbType=1 never caps ICL to 500 mA */
		CycleSpec hv_stale = sdp_100ma;
		hv_stale.usb_uv = 9000000;
		feed_cycle_spec(&lbm, &hv_stale);
		feed_cycle_spec(&lbm, &hv_stale);
		feed_cycle_spec(&lbm, &hv_stale);
		assert(lbm.limit_due == 0u);

		/* 9c. Stable 5V Mac SDP (3 cycles) writes 500 mA ICL, then upgrading to 9V PD while ADSP
		 *     is still stuck at 500 mA lifts our vote back to BmUsbMax (2000 mA)! */
		feed_cycle_spec(&lbm, &sdp_100ma);
		assert(lbm.limit_due == 0u && lbm.sdp_confirm == 1u);
		feed_cycle_spec(&lbm, &sdp_100ma);
		assert(lbm.limit_due == 0u && lbm.sdp_confirm == 2u);
		feed_cycle_spec(&lbm, &sdp_100ma);
		assert(lbm.limit_due == 500000u);

		uint8_t lreq[SHENG_BATTMGR_REQUEST_BYTES];
		assert(sheng_battmgr_next(&lbm, lreq) == SHENG_BATTMGR_REQUEST_BYTES);
		assert(get32_le(lreq + 8) == SHENG_BATTMGR_OP_USB_SET);
		assert(get32_le(lreq + 16) == 5u && get32_le(lreq + 20) == 500000u);
		uint8_t lrsp[24];
		put32_le(lrsp + 0, SHENG_BATTMGR_OWNER);
		put32_le(lrsp + 4, SHENG_BATTMGR_TYPE_REQUEST);
		put32_le(lrsp + 8, SHENG_BATTMGR_OP_USB_SET);
		put32_le(lrsp + 12, 5u);
		put32_le(lrsp + 16, 500000u);
		put32_le(lrsp + 20, 0u);
		assert(sheng_battmgr_receive(&lbm, lrsp, sizeof(lrsp)) == BmAnswer);
		assert(lbm.limit_written_ua == 500000u && lbm.limit_sets == 1u);

		/* Drain the refresh triggered by USB_SET with 9V PD stuck at 500 mA ICL */
		CycleSpec pd_stuck = pd_9v;
		pd_stuck.usb_limit_ua = 500000;
		for (unsigned step = 0; step < 96; ++step) {
			uint8_t req[SHENG_BATTMGR_REQUEST_BYTES];
			uint32_t n = sheng_battmgr_next(&lbm, req);
			if (!n) break;
			uint32_t op = get32_le(req + 8), prop = get32_le(req + 16);
			int32_t val = 0;
			if (op == SHENG_BATTMGR_OP_USB_GET) {
				if (prop == 0) val = 1;
				else if (prop == 1) val = pd_stuck.usb_uv;
				else if (prop == 3 || prop == 4) val = pd_stuck.usb_ua;
				else if (prop == 5) val = pd_stuck.usb_limit_ua;
				else if (prop == 6) val = pd_stuck.usb_type;
				else if (prop == 7) val = pd_stuck.usb_adapter;
			} else if (op == SHENG_BATTMGR_OP_BOARD_GET && prop == 0x07u) {
				val = pd_stuck.real_type;
			}
			uint8_t rsp[24];
			put32_le(rsp + 0, SHENG_BATTMGR_OWNER);
			put32_le(rsp + 4, SHENG_BATTMGR_TYPE_REQUEST);
			put32_le(rsp + 8, op);
			put32_le(rsp + 12, prop);
			put32_le(rsp + 16, (uint32_t)val);
			put32_le(rsp + 20, 0u);
			if (sheng_battmgr_receive(&lbm, rsp, sizeof(rsp)) == BmCycleDone) break;
		}
		assert(lbm.limit_due == 2000000u);
		assert(sheng_battmgr_next(&lbm, lreq) == SHENG_BATTMGR_REQUEST_BYTES);
		assert(get32_le(lreq + 8) == SHENG_BATTMGR_OP_USB_SET && get32_le(lreq + 20) == 2000000u);
		put32_le(lrsp + 16, 2000000u);
		assert(sheng_battmgr_receive(&lbm, lrsp, sizeof(lrsp)) == BmAnswer);
		assert(lbm.limit_written_ua == 2000000u && lbm.limit_sets == 2u);

		/* 9d. Unplug resets limit tracking cleanly */
		feed_cycle_spec(&lbm, &unplugged);
		assert(lbm.limit_port == -1 && lbm.limit_tries == 0u && lbm.sdp_confirm == 0u && lbm.limit_written_ua == 0u);
	}

	/* 10. IOPMrootDomain AC sync, power-change detection, and ChargerData.SlowChargingReason */
	{
		int last_ext = -1, root_sent = -1;
		/* No root yet: defers sync until root appears */
		assert(sheng_battmgr_root_ac_sync(&root_sent, 1, 1, 0) == 0 && root_sent == -1);
		assert(sheng_battmgr_root_ac_sync(&root_sent, 1, 1, 1) == 1 && root_sent == 1);
		assert(sheng_battmgr_root_ac_sync(&root_sent, 1, 1, 1) == 0);
		assert(sheng_battmgr_power_change(&last_ext, 1, 1) == BmPowerSame && last_ext == 1);
		assert(sheng_battmgr_power_change(&last_ext, 1, 0) == BmPowerDisconnected && last_ext == 0);
		assert(sheng_battmgr_root_ac_sync(&root_sent, 1, 0, 1) == 1 && root_sent == 0);
		assert(sheng_battmgr_power_change(&last_ext, 1, 1) == BmPowerConnected && last_ext == 1);
		assert(sheng_battmgr_root_ac_sync(&root_sent, 1, 1, 1) == 1 && root_sent == 1);
		assert(sheng_battmgr_should_request_user_active(BmPowerSame, 1, 1) == 0);
		assert(sheng_battmgr_should_request_user_active(BmPowerConnected, 0, 1) == 0);
		assert(sheng_battmgr_should_request_user_active(BmPowerConnected, 1, 1) == 1);

		/* SlowChargingReason: 0 when off/fast, 0x1 for 500mA SDP, 0x2 for thermal limit, 0x3 for both */
		assert(sheng_battmgr_slow_charging_reason(0, 0, 0, 0u, 0, 0, 0u, 0u, 0, 0) == 0u);
		assert(sheng_battmgr_slow_charging_reason(1, 0, 0, 0xe0004000u, 2, 500, 5u, 1u, 0, 0) == 0u);
		assert(sheng_battmgr_slow_charging_reason(1, 1, 0, 0xe000400au, 67, 6100, 0u, 0u, 0, 0) == 0u);
		assert(sheng_battmgr_slow_charging_reason(1, 1, 0, 0xe0004000u, 2, 500, 0u, 0u, 0, 0) == 0x1u);
		assert(sheng_battmgr_slow_charging_reason(1, 1, 0, 0xe000400au, 67, 6100, 4u, 0u, 0, 0) == 0x2u);
		assert(sheng_battmgr_slow_charging_reason(1, 1, 0, 0xe0004000u, 2, 500, 4u, 1u, 0, 0) == 0x3u);
		assert(sheng_battmgr_slow_charging_reason(1, 1, 1, 0xe0024001u, 50, 2500, 0u, 0u, 0, 0) == 0u);
		assert(sheng_battmgr_slow_charging_reason(1, 1, 1, 0xe0024001u, 50, 2500, 0u, 0u, 0, 1) == 0x2u);
	}

	/* 11. PD Hard Reset guard persistence across brief UCSI vSafe0V disconnects & reset on >= 1500 ms unplug */
	{
		ShengHardResetGuard g;
		sheng_battmgr_hr_guard_init(&g);

		/* Initial attach gen=1 */
		assert(sheng_battmgr_hr_guard_ucsi(&g, 1, 1u, 0, 0u, 0, 0u, 1000u) == 0);
		sheng_battmgr_hr_guard_note_mipps(&g, 1200u);

		/* Hard Reset #1: UCSI briefly drops connected=0 + gen=2 at t=1500, BmUsbOnline=0 at t=1550 (must NOT double-count) */
		assert(sheng_battmgr_hr_guard_ucsi(&g, 0, 2u, 1, 1u, 1, 11u, 1500u) == 0);
		assert(g.resets == 1u && g.blocked == 0u && g.last_state == 11u);
		assert(sheng_battmgr_hr_guard_usb_drop(&g, 0, 1, 1, 0, 0, 0u, 1550u) == 0);
		assert(g.resets == 1u && g.blocked == 0u);

		/* Charger recovers VBUS after 300 ms (< 1500 ms): MUST preserve resets=1! */
		assert(sheng_battmgr_hr_guard_ucsi(&g, 1, 3u, 1, 2u, 0, 0u, 1800u) == 0);
		assert(g.resets == 1u && g.blocked == 0u);
		sheng_battmgr_hr_guard_usb_online(&g);

		/* Hard Reset #2 during MiPPS retry at t=2200 -> trips breaker (resets=2, blocked=1) */
		sheng_battmgr_hr_guard_note_mipps(&g, 2000u);
		assert(sheng_battmgr_hr_guard_ucsi(&g, 0, 4u, 1, 3u, 1, 12u, 2200u) == 1);
		assert(g.resets == 2u && g.blocked == 1u && g.last_state == 12u);

		/* Brief 400 ms vSafe0V recovery at t=2600 MUST keep blocked=1 (loop breaker holds standard PD) */
		assert(sheng_battmgr_hr_guard_ucsi(&g, 1, 5u, 1, 4u, 0, 0u, 2600u) == 0);
		assert(g.resets == 2u && g.blocked == 1u);

		/* Even another brief 1499 ms disconnect MUST NOT clear blocked=1 */
		assert(sheng_battmgr_hr_guard_ucsi(&g, 0, 6u, 1, 5u, 0, 0u, 10000u) == 0);
		assert(sheng_battmgr_hr_guard_ucsi(&g, 1, 7u, 1, 6u, 0, 0u, 11499u) == 0);
		assert(g.blocked == 1u);

		/* Confirmed physical unplug (>= 1500 ms continuous UCSI disconnect) resets guard cleanly */
		assert(sheng_battmgr_hr_guard_ucsi(&g, 0, 8u, 1, 7u, 0, 0u, 20000u) == 0);
		assert(sheng_battmgr_hr_guard_ucsi(&g, 1, 9u, 1, 8u, 0, 0u, 21500u) == 0);
		assert(g.resets == 0u && g.blocked == 0u && g.last_state == 0u);

		/* Coalesced generation bump (connected stays 1) during MiPPS also counts & trips cleanly */
		sheng_battmgr_hr_guard_note_mipps(&g, 22000u);
		assert(sheng_battmgr_hr_guard_ucsi(&g, 1, 10u, 1, 9u, 1, 8u, 22300u) == 0);
		assert(g.resets == 1u && g.blocked == 0u);
		/* Stale BmUsbOnline=0 from that coalesced drop does not double-count */
		assert(sheng_battmgr_hr_guard_usb_drop(&g, 1, 1, 1, 0, 0, 0u, 22350u) == 0);
		assert(g.resets == 1u && g.blocked == 0u);
		sheng_battmgr_hr_guard_usb_online(&g);
		sheng_battmgr_hr_guard_note_mipps(&g, 23000u);
		assert(sheng_battmgr_hr_guard_ucsi(&g, 1, 11u, 1, 10u, 1, 9u, 23200u) == 1);
		assert(g.resets == 2u && g.blocked == 1u);
	}

	/* 12. Adapter mA/W quantization jitter suppression & battery-mode 18-property poll skip */
	{
		ShengBatteryStatusKey qbase = base;
		qbase.adapter_watts = 29;
		qbase.adapter_ma = 2980;
		ShengBatteryStatusKey qjit = qbase;
		/* 1-20 mA noise & 29W<->30W rounding jitter MUST NOT fire updateStatus storm */
		qjit.adapter_ma = 3015;
		qjit.adapter_watts = 30;
		assert(sheng_battmgr_should_notify_status(&qbase, &qjit, 1, 2000u, 1000u, 180000u) == 0);
		/* Heartbeat disabled (0) stays suppressed */
		assert(sheng_battmgr_should_notify_status(&qbase, &qjit, 1, 999999u, 1000u, 0u) == 0);
		/* Crossing 100 mA bucket triggers immediately */
		qjit.adapter_ma = 3100;
		assert(sheng_battmgr_should_notify_status(&qbase, &qjit, 1, 2000u, 1000u, 180000u) == 1);
		/* Low-watt tier boundary (7W vs 8W) still triggers immediately */
		ShengBatteryStatusKey low7 = base, low8 = base;
		low7.adapter_watts = 7; low8.adapter_watts = 8;
		assert(sheng_battmgr_should_notify_status(&low7, &low8, 1, 2000u, 1000u, 180000u) == 1);

		/* Unplugged cycle skips all 18 USB/WLS/ext-only properties (19 slow responses, 12 fast responses) */
		ShengBattmgr u;
		sheng_battmgr_init(&u);
		feed_cycle_spec(&u, &unplugged);
		assert(u.responses == 19u);
		/* Fast unplugged cycle (slow=0) skips slow fields too -> 12 responses */
		const uint32_t before_fast = u.responses;
		sheng_battmgr_refresh(&u, 0);
		for (unsigned step = 0; step < 64; ++step) {
			uint8_t req[SHENG_BATTMGR_REQUEST_BYTES];
			if (!sheng_battmgr_next(&u, req)) break;
			uint32_t op = get32_le(req + 8), prop = get32_le(req + 16);
			uint8_t rsp[24];
			put32_le(rsp + 0, SHENG_BATTMGR_OWNER);
			put32_le(rsp + 4, SHENG_BATTMGR_TYPE_REQUEST);
			put32_le(rsp + 8, op);
			put32_le(rsp + 12, prop);
			put32_le(rsp + 16, 0u);
			put32_le(rsp + 20, 0u);
			if (sheng_battmgr_receive(&u, rsp, sizeof(rsp)) == BmCycleDone) break;
		}
		assert(u.responses - before_fast == 12u);

		/* After USB disconnect from 11V, BmUsbVoltage is polled ONCE to observe VBUS collapse, then skipped */
		feed_cycle_spec(&u, &mipps);
		const uint32_t before_drop = u.responses;
		feed_cycle_spec(&u, &unplugged);
		assert(u.responses - before_drop == 20u);
		assert(((u.valid >> BmUsbVoltage) & 1u) != 0 && u.value[BmUsbVoltage] == 0);
		const uint32_t before_steady = u.responses;
		feed_cycle_spec(&u, &unplugged);
		assert(u.responses - before_steady == 19u);
		assert(((u.valid >> BmUsbVoltage) & 1u) == 0);
	}

	printf("PASS: battery_snapshot_host (single-cell BP4G + Mac SDP + 50W Qi 0xe0024001 + prop 11 + WLS 0x47 + nominal mV + status notify + SDP ICL + root AC + slow-chg + HR guard + jitter/offline-skip)\n");
	return 0;
}
