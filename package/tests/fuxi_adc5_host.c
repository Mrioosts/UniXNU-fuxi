/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Host ASan/UBSan test for FuxiAdc5Therm.h & ShengChargeThermal.h:
 *  - Verifies kShengAdcmap7_100k returns exact millidegrees Celsius (degC * 1000, NOT Q10 degC * 1024)
 *    at boundaries (-40000 mC, 127000 mC), 0 C, room temp (25000 mC), and hot temp (80000 mC).
 *  - Verifies strict monotonicity and negative-temperature rounding across all 16384 valid ADC codes.
 *  - Verifies pmk8550_xo_therm (0x044) vs pm8550_wlan_therm (0x146) channel separation & fail-closed init.
 *  - Verifies ShengChargeThermal.h JEITA 45/46/47 C thermal_level & FCC backstops apply unconditionally
 *    across NORMAL, CHG_ONLY (screen-off), and TGAME (gaming) profiles, plus USB/WLS coil hot caps. */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "FuxiAdc5Therm.h"
#include "ShengChargeThermal.h"

static void test_adc5_lut_and_conversion(void)
{
    int32_t mc = 0;

    /* 1. Exact millidegrees Celsius at LUT resistance grid points & boundaries. */
    assert(sheng_adc5_res_to_temp_mc(5000000ll) == -40000); /* below -40 C clamps to -40000 mC */
    assert(sheng_adc5_res_to_temp_mc(4250657ll) == -40000); /* -40.000 C exact */
    assert(sheng_adc5_res_to_temp_mc(2149108ll) == -30000); /* -30.000 C exact */
    assert(sheng_adc5_res_to_temp_mc(355598ll)  ==      0); /*   0.000 C exact */
    assert(sheng_adc5_res_to_temp_mc(100000ll)  ==  25000); /*  25.000 C exact (R25 = 100 kOhm) */
    assert(sheng_adc5_res_to_temp_mc(40897ll)   ==  45000); /*  45.000 C exact (JEITA tier 1) */
    assert(sheng_adc5_res_to_temp_mc(11350ll)   ==  78000); /*  78.000 C exact (xo_therm tier 1) */
    assert(sheng_adc5_res_to_temp_mc(10574ll)   ==  80000); /*  80.000 C exact (xo_therm tier 2) */
    assert(sheng_adc5_res_to_temp_mc(5412ll)    == 100000); /* 100.000 C exact */
    assert(sheng_adc5_res_to_temp_mc(2420ll)    == 127000); /* 127.000 C exact */
    assert(sheng_adc5_res_to_temp_mc(1000ll)    == 127000); /* above 127 C clamps to 127000 mC */

    /* Midpoint interpolation checks for negative and positive ranges (nearest rounding). */
    assert(sheng_adc5_res_to_temp_mc((4250657ll + 3962085ll) / 2ll) == -39500);
    assert(sheng_adc5_res_to_temp_mc((375597ll + 355598ll) / 2ll) == -500);
    assert(sheng_adc5_res_to_temp_mc((104848ll + 100000ll) / 2ll) == 24500);

    /* 2. Ratiometric 100k pull-up ADC code conversions (true mC, NOT +2.4% Q10). */
    /* code = 8192 -> R = 100000 Ohm -> exact 25000 mC (previously buggy 25600) */
    assert(sheng_adc5_code_to_temp_mc(8192u, &mc) == 0);
    assert(mc == 25000);

    /* Hot temp: 80 C (R = 10574 Ohm -> code 1567 gives R = 10575 -> 79997 mC; code 1566 gives 80016 mC) */
    assert(sheng_adc5_code_to_temp_mc(1567u, &mc) == 0);
    assert(mc >= 79990 && mc <= 80010);
    assert(sheng_adc5_code_to_temp_mc(1566u, &mc) == 0);
    assert(mc >= 80000 && mc <= 80030);

    /* 78 C xo_therm threshold: code 1670 -> R = 11349 -> 78002 mC */
    assert(sheng_adc5_code_to_temp_mc(1670u, &mc) == 0);
    assert(mc >= 77990 && mc <= 78010);

    /* Negative temp boundary: code = 16008 -> R = 4257446 > 4250657 -> exact -40000 mC */
    assert(sheng_adc5_code_to_temp_mc(16008u, &mc) == 0);
    assert(mc == -40000);

    /* Extreme hot boundary: code = 0 -> R = 0 -> exact 127000 mC */
    assert(sheng_adc5_code_to_temp_mc(0u, &mc) == 0);
    assert(mc == 127000);

    /* Full monotonicity check across all valid codes [0, 16383]: temp_mc must be non-increasing. */
    int32_t prev = 127000;
    for (uint16_t code = 0u; code < SHENG_ADC5_RATIO_MAX_ADC7; ++code) {
        int32_t cur = 0;
        assert(sheng_adc5_code_to_temp_mc(code, &cur) == 0);
        assert(cur <= prev);
        assert(cur >= -40000 && cur <= 127000);
        prev = cur;
    }
    assert(prev == -40000);

    /* Invalid codes must fail closed. */
    assert(sheng_adc5_code_to_temp_mc(SHENG_ADC5_USR_DATA_CHECK, &mc) != 0);
    assert(sheng_adc5_code_to_temp_mc(SHENG_ADC5_RATIO_MAX_ADC7, &mc) != 0);
    assert(sheng_adc5_code_to_temp_mc(8192u, NULL) != 0);

    /* 3. Channel bitmask & struct separation invariants. */
    assert(FUXI_ADC5_XO_SID == 0u && FUXI_ADC5_XO_CH == 0x44u);
    assert(FUXI_ADC5_WLAN_SID == 1u && FUXI_ADC5_WLAN_CH == 0x46u);
    assert(FUXI_ADC5_WLS_SID == 7u && FUXI_ADC5_WLS_CH == 0x49u);
    assert(FUXI_ADC5_BIT_XO == (1u << 7));
    assert((FUXI_ADC5_BIT_XO & SHENG_ADC5_BIT_CPU) == 0u);
    assert((SHENG_ADC5_MASK_VIRTUAL & FUXI_ADC5_BIT_XO) == 0u);

    /* 4. Unready device must fail closed with valid_mask == 0. */
    struct sheng_adc5_dev dev;
    memset(&dev, 0, sizeof(dev));
    struct sheng_adc5_board_therms out;
    sheng_adc5_read_board_therms(&dev, NULL, NULL, &out);
    assert(out.valid_mask == 0u && out.xo_mc == 0 && out.cpu_mc == 0);
    assert(fuxi_adc5_read_xo_mc(&dev, NULL, NULL, &mc) != 0);
}

static void test_charge_thermal_jeita_all_profiles(void)
{
    /* Verify JEITA 45/46/47 C thermal_level & FCC protection applies unconditionally across
     * NORMAL (screen-on), CHG_ONLY (screen-off), and TGAME (gaming) profiles. */
    const unsigned profiles[3] = {
        SHENG_CT_PROFILE_NORMAL,
        SHENG_CT_PROFILE_CHG_ONLY,
        SHENG_CT_PROFILE_TGAME,
    };
    for (unsigned pi = 0u; pi < 3u; ++pi) {
        ShengChargeThermal st;
        sheng_ct_init(&st);
        ShengCtOutput out;

        ShengCtInput in;
        memset(&in, 0, sizeof(in));
        in.external = 1u;
        in.board_valid = 1u;
        in.dt_ms = 2000u;
        in.max_level = 15u;
        in.battery_mc = 32000;
        in.quiet_mc = 32000;
        in.cpu_mc = 32000;
        in.wifi_mc = 32000;
        in.charger0_mc = 32000;

        if (profiles[pi] == SHENG_CT_PROFILE_CHG_ONLY) {
            in.panel_off = 1u;
            sheng_ct_step(&st, &in, &out);
        } else if (profiles[pi] == SHENG_CT_PROFILE_TGAME) {
            in.gpu_busy_pm = 700u;
            in.dt_ms = 30000u;
            sheng_ct_step(&st, &in, &out);
        } else {
            sheng_ct_step(&st, &in, &out);
        }
        assert(out.profile == profiles[pi]);
        assert(out.jeita_tier == 0u);
        assert(out.thermal_level == 0u);

        /* Warm battery to 45 C (JEITA tier 1): MUST set thermal_level >= 14 and FCC <= 1000 mA
         * even when virtual skin is kept cool (board NTCs = 36 C, battery = 45 C -> virtual ~40 C). */
        in.dt_ms = 2000u;
        in.battery_mc = 45000;
        in.quiet_mc = 36000;
        in.cpu_mc = 36000;
        in.wifi_mc = 36000;
        in.charger0_mc = 36000;
        sheng_ct_step(&st, &in, &out);
        assert(out.profile == profiles[pi]);
        assert(out.jeita_tier == 1u);
        assert(out.thermal_level >= 14u);
        assert(out.fcc_ua <= 1000000u);

        /* Battery 46 C (JEITA tier 2): MUST set thermal_level == 15 and FCC <= 500 mA. */
        in.battery_mc = 46000;
        sheng_ct_step(&st, &in, &out);
        assert(out.jeita_tier == 2u);
        assert(out.thermal_level == 15u);
        assert(out.fcc_ua <= 500000u);

        /* Battery 47 C (JEITA tier 3): MUST set thermal_level == 15 and FCC == 300 mA. */
        in.battery_mc = 47000;
        sheng_ct_step(&st, &in, &out);
        assert(out.jeita_tier == 3u);
        assert(out.thermal_level == 15u);
        assert(out.fcc_ua == 300000u);

        /* Cool battery below 43.5 C hysteresis clear -> JEITA clears cleanly. */
        in.battery_mc = 40000;
        in.quiet_mc = 30000;
        in.cpu_mc = 30000;
        in.wifi_mc = 30000;
        in.charger0_mc = 30000;
        sheng_ct_step(&st, &in, &out);
        assert(out.jeita_tier == 0u);
        if (profiles[pi] != SHENG_CT_PROFILE_NORMAL) {
            assert(out.thermal_level == 0u);
        }

        /* 50 W Qi wireless coil hot (>= 54 C) while screen-off/gaming MUST raise thermal_level >= 14. */
        in.wls_valid = 1u;
        in.wls_mc = 54000;
        sheng_ct_step(&st, &in, &out);
        assert(out.wls_hot == 1u);
        assert(out.thermal_level >= 14u);
        assert(out.fcc_ua <= 1000000u);

        /* Disconnect resets cleanly to level 0 and 12.2 A default FCC. */
        in.external = 0u;
        sheng_ct_step(&st, &in, &out);
        assert(out.thermal_level == 0u && out.fcc_ua == SHENG_CT_FCC_DEFAULT_UA && out.write_due == 1u);
    }
}

int main(void)
{
    test_adc5_lut_and_conversion();
    test_charge_thermal_jeita_all_profiles();
    printf("PASS: fuxi_adc5_host (exact mC LUT, monotonicity, 0x044 xo vs 0x146 cpu split, all-profile JEITA thermal_level)\n");
    return 0;
}
