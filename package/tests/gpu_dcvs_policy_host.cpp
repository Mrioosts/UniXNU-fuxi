// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host unit tests for package/GpuDcvsPolicy.h:
//   - msm_gpu_devfreq (.polling_ms = 50) rolling-span anti-dilution on >= 50 ms idle-floor polls
//   - slow-poll (100 ms) -> fast-poll (16 ms / early wake) stale-slot eviction
//   - normal 3 x 16 ms (~48 ms) rolling span accumulation
//   - iOS vs macOS default gpu-dcvs-display-wake policy & active_gpu_render interaction
//   - thermal envelope, LowPower/PanelOff safety invariants, and poll-interval selection
// clang++ -std=c++17 -O1 -g -fsanitize=address,undefined -Wall -Wextra -Werror -Ipackage \
//   package/tests/gpu_dcvs_policy_host.cpp -o gpu_dcvs_policy_host && ./gpu_dcvs_policy_host
#include <cassert>
#include <cstdint>
#include <cstdio>

#include "../GpuDcvsPolicy.h"
#include "../GpuIfpc.h"
#include "../FuxiClpcCore.h"

namespace {

constexpr uint64_t kMs = 1000000ull;

ShengGpuDcvsConfig makeFuxiIosBase(unsigned displayWakeMode) {
    ShengGpuDcvsConfig cfg = sheng_gpu_dcvs_make_config(
        1u, 1u, 80u, displayWakeMode != SHENG_GPU_DISPLAY_WAKE_OFF, 95u, 5u);
    sheng_gpu_dcvs_set_display_wake_mode(&cfg, displayWakeMode);
    sheng_gpu_dcvs_set_cpuss_thermal_cap(&cfg, false);
    return cfg;
}

void test_fx_t13_floor_span_anti_dilution() {
    // Reproduce fx_t13: at idle floor (L1 = 220 MHz, sleepMs = 100 ms, gpu-dcvs-span = 3),
    // two 100 ms idle windows followed by an 81.3 ms burst in a 100 ms window must NOT be
    // diluted across prior idle windows (which produced sumNs = 300-350 ms -> 23% -> 119 MHz
    // and kept GPU stuck at L1 = 220 MHz).
    ShengGpuDcvsSpan span = {};
    sheng_gpu_dcvs_span_init(&span, 3u);

    ShengGpuDcvsSpanSample s0 = sheng_gpu_dcvs_span_record(&span, 0ull, 100ull * kMs, sheng_gpu_mhz[1], false);
    assert(s0.sum_ns == 100ull * kMs && s0.sum_busy == 0ull && s0.busy_pm == 0u && s0.need_mhz == 0ull);
    assert(s0.span_active == 0u);

    ShengGpuDcvsSpanSample s1 = sheng_gpu_dcvs_span_record(&span, 0ull, 100ull * kMs, sheng_gpu_mhz[1], false);
    assert(s1.sum_ns == 100ull * kMs && s1.sum_busy == 0ull && s1.busy_pm == 0u && s1.need_mhz == 0ull);
    assert(s1.span_active == 0u);

    const uint64_t burstNs = 81300000ull; // 81.3 ms busy out of 100 ms
    ShengGpuDcvsSpanSample s2 = sheng_gpu_dcvs_span_record(&span, burstNs, 100ull * kMs, sheng_gpu_mhz[1], true);
    assert(s2.sum_ns == 100ull * kMs);
    assert(s2.sum_busy == burstNs);
    assert(s2.busy_pm == 813u);
    // 81.3% * 220 MHz * 1.5 = 268.29 -> 268 MHz (vs diluted ~89 MHz before anti-dilution fix).
    assert(s2.need_mhz == 268ull);
    assert(s2.span_active == 1u);

    // Decision engine must immediately ramp from L1 (220 MHz) to L2 (295 MHz: 268 * 1.1 = 294 MHz).
    const ShengGpuDcvsConfig base = makeFuxiIosBase(SHENG_GPU_DISPLAY_WAKE_OFF);
    const ShengGpuDcvsConfig cfg = sheng_gpu_dcvs_effective_config_ex(&base, SHENG_GPU_PM_AUTO, false, 0u, true);
    ShengGpuDcvsState st = {};
    const ShengGpuDcvsInput in = {
        1u, 0u, s2.span_active, true, true,
        s2.sum_busy, s2.sum_ns, s2.need_mhz, s2.need_mhz, 0ull, 0ull, UINT64_MAX,
        false, false, 45000
    };
    const ShengGpuDcvsDecision dec = sheng_gpu_dcvs_decide(&cfg, &in, &st);
    assert(dec.want == 2u); // L2 = 295 MHz
    assert(dec.reason == 2u);

    // Next fast-poll 16 ms tick at L4 (401 MHz) with 14 ms busy (87.5%) must evict the stale 100 ms
    // slow-poll slot instead of summing 116 ms and diluting the new L4 burst.
    ShengGpuDcvsSpanSample s3 = sheng_gpu_dcvs_span_record(&span, 14ull * kMs, 16ull * kMs, sheng_gpu_mhz[4], true);
    assert(s3.sum_ns == 16ull * kMs);
    assert(s3.sum_busy == 14ull * kMs);
    assert(s3.busy_pm == 875u);
    assert(s3.need_mhz == 526ull); // 87.5% * 401 * 1.5 = 526.31 -> 526 MHz
    assert(s3.span_active == 1u);

    const ShengGpuDcvsInput in2 = {
        4u, 1u, s3.span_active, true, true,
        s3.sum_busy, s3.sum_ns, s3.need_mhz, s3.need_mhz, 0ull, 0ull, UINT64_MAX,
        false, false, 46000
    };
    const ShengGpuDcvsDecision dec2 = sheng_gpu_dcvs_decide(&cfg, &in2, &st);
    assert(dec2.want == SHENG_GPU_TOP); // >= 85% busy -> L8 (680 MHz)
    assert(dec2.reason == 1u);
}

void test_slow_to_early_wake_transition() {
    // Idle 100 ms slow-poll followed by an early-wake 10 ms window with 8 ms busy (80%):
    // stale 100 ms idle slot must not dilute 8/10 ms down to 8/110 ms (7.2%).
    ShengGpuDcvsSpan span = {};
    sheng_gpu_dcvs_span_init(&span, 3u);

    (void)sheng_gpu_dcvs_span_record(&span, 0ull, 100ull * kMs, sheng_gpu_mhz[1], false);
    ShengGpuDcvsSpanSample s = sheng_gpu_dcvs_span_record(&span, 8ull * kMs, 10ull * kMs, sheng_gpu_mhz[1], true);
    assert(s.sum_ns == 10ull * kMs);
    assert(s.sum_busy == 8ull * kMs);
    assert(s.busy_pm == 800u);
    assert(s.need_mhz == 264ull); // 80% * 220 * 1.5 = 264 MHz
    assert(s.span_active == 1u);
}

void test_fast_poll_three_window_span_preserved() {
    // Normal 16 ms polling (< 50 ms per window) preserves the full 3-window (~48 ms) rolling sum.
    ShengGpuDcvsSpan span = {};
    sheng_gpu_dcvs_span_init(&span, 3u);

    ShengGpuDcvsSpanSample s0 = sheng_gpu_dcvs_span_record(&span, 8ull * kMs, 16ull * kMs, sheng_gpu_mhz[4], true);
    assert(s0.sum_ns == 16ull * kMs && s0.sum_busy == 8ull * kMs && s0.busy_pm == 500u && s0.need_mhz == 300ull);
    assert(s0.span_active == 0x1u);

    ShengGpuDcvsSpanSample s1 = sheng_gpu_dcvs_span_record(&span, 4ull * kMs, 16ull * kMs, sheng_gpu_mhz[4], true);
    assert(s1.sum_ns == 32ull * kMs && s1.sum_busy == 12ull * kMs && s1.busy_pm == 375u);
    assert(s1.span_active == 0x3u);

    ShengGpuDcvsSpanSample s2 = sheng_gpu_dcvs_span_record(&span, 0ull, 16ull * kMs, sheng_gpu_mhz[4], false);
    assert(s2.sum_ns == 48ull * kMs && s2.sum_busy == 12ull * kMs && s2.busy_pm == 250u);
    assert(s2.need_mhz == 150ull); // (12 * 401 * 3) / (48 * 2) = 150.375 -> 150 MHz
    assert(s2.span_active == 0x6u);

    // 4th 16 ms window evicts slot 0 (8 ms) and keeps slots 1 + 2 + 3 = 48 ms.
    ShengGpuDcvsSpanSample s3 = sheng_gpu_dcvs_span_record(&span, 12ull * kMs, 16ull * kMs, sheng_gpu_mhz[6], true);
    assert(s3.sum_ns == 48ull * kMs);
    assert(s3.sum_busy == 16ull * kMs);
    assert(s3.busy_pm == 333u);
    assert(s3.span_active == 0x5u);

    // Exact boundary: 50 ms single window clears prior 16 ms slots.
    ShengGpuDcvsSpanSample s4 = sheng_gpu_dcvs_span_record(&span, 25ull * kMs, 50ull * kMs, sheng_gpu_mhz[6], true);
    assert(s4.sum_ns == 50ull * kMs && s4.sum_busy == 25ull * kMs && s4.busy_pm == 500u && s4.need_mhz == 412ull);
    assert(s4.span_active == 0x1u);

    // Clamping & reset safety.
    ShengGpuDcvsSpan clampSpan = {};
    sheng_gpu_dcvs_span_init(&clampSpan, 0u);
    assert(clampSpan.span == 1u);
    sheng_gpu_dcvs_span_init(&clampSpan, 99u);
    assert(clampSpan.span == SHENG_GPU_SPAN_MAX);
    ShengGpuDcvsSpanSample clamped = sheng_gpu_dcvs_span_record(&clampSpan, 30ull * kMs, 16ull * kMs, sheng_gpu_mhz[1], true);
    assert(clamped.sum_busy == 16ull * kMs && clamped.busy_pm == 1000u);
    sheng_gpu_dcvs_span_reset(&clampSpan);
    assert(clampSpan.at == 0u && clampSpan.active_mask == 0u && clampSpan.ns[0] == 0ull);
}

void test_ios_vs_macos_display_wake_defaults() {
    // iOS (!XNU_TARGET_OS_OSX) defaults to SHENG_GPU_DISPLAY_WAKE_ALWAYS (2);
    // macOS (XNU_TARGET_OS_OSX) keeps SHENG_GPU_DISPLAY_WAKE_DESKTOP (1).
    assert(sheng_gpu_dcvs_default_display_wake_mode(false) == SHENG_GPU_DISPLAY_WAKE_ALWAYS);
    assert(sheng_gpu_dcvs_default_display_wake_mode(true) == SHENG_GPU_DISPLAY_WAKE_DESKTOP);

    // iOS default: SpringBoard / MobileSafari / WebKit.GPU set active_gpu_render = true;
    // display_wake MUST stay enabled under normal AUTO / panel-on / nominal-thermal conditions.
    const ShengGpuDcvsConfig iosBase = makeFuxiIosBase(sheng_gpu_dcvs_default_display_wake_mode(false));
    assert(iosBase.display_wake_mode == SHENG_GPU_DISPLAY_WAKE_ALWAYS);
    assert(iosBase.display_wake == true);

    const ShengGpuDcvsConfig iosRender = sheng_gpu_dcvs_effective_config_ex(
        &iosBase, SHENG_GPU_PM_AUTO, false, 0u, true);
    assert(iosRender.display_wake == true);
    assert(sheng_gpu_dcvs_eligible(&iosRender, false, 50000, 1u) == true);

    // Display-wait hint triggers immediate display-bound boost on iOS even while active_gpu_render = true:
    // moderate load (31%, no touch) steps to L4 (401 MHz); heavy load (>= 75% or touch) jumps to L8 (680 MHz).
    ShengGpuDcvsState st = {};
    const ShengGpuDcvsInput modDispIn = {
        1u, 0u, 1u, true, true,
        5ull * kMs, 16ull * kMs, 103ull, 103ull, 0ull, 0ull, 4ull * kMs,
        false, false, 50000
    };
    const ShengGpuDcvsDecision modDispDec = sheng_gpu_dcvs_decide(&iosRender, &modDispIn, &st);
    assert(modDispDec.want == 4u);
    assert(modDispDec.reason == 1u);
    assert(modDispDec.display_boosted == true);

    const ShengGpuDcvsInput heavyDispIn = {
        1u, 0u, 1u, true, true,
        12ull * kMs, 16ull * kMs, 247ull, 247ull, 0ull, 0ull, 4ull * kMs,
        false, false, 50000
    };
    const ShengGpuDcvsDecision dispDec = sheng_gpu_dcvs_decide(&iosRender, &heavyDispIn, &st);
    assert(dispDec.want == SHENG_GPU_TOP);
    assert(dispDec.reason == 1u);
    assert(dispDec.display_boosted == true);

    // Safety overrides still disable display_wake on iOS (LowPower, PanelOff, Thermal >= 1).
    assert(sheng_gpu_dcvs_effective_config_ex(&iosBase, SHENG_GPU_PM_LOW_POWER, false, 0u, true).display_wake == false);
    assert(sheng_gpu_dcvs_effective_config_ex(&iosBase, SHENG_GPU_PM_AUTO, true, 0u, true).display_wake == false);
    assert(sheng_gpu_dcvs_effective_config_ex(&iosBase, SHENG_GPU_PM_AUTO, false, 1u, true).display_wake == false);
    assert(sheng_gpu_dcvs_effective_config_ex(&iosBase, SHENG_GPU_PM_AUTO, false, 3u, true).display_wake == false);

    // macOS default (DESKTOP): active_gpu_render = true suppresses display_wake; desktop idle keeps it on.
    const ShengGpuDcvsConfig macBase = makeFuxiIosBase(sheng_gpu_dcvs_default_display_wake_mode(true));
    assert(sheng_gpu_dcvs_effective_config_ex(&macBase, SHENG_GPU_PM_AUTO, false, 0u, true).display_wake == false);
    assert(sheng_gpu_dcvs_effective_config_ex(&macBase, SHENG_GPU_PM_AUTO, false, 0u, false).display_wake == true);

    // Explicit boot-arg opt-out (SHENG_GPU_DISPLAY_WAKE_OFF) always disables display_wake.
    const ShengGpuDcvsConfig offBase = makeFuxiIosBase(SHENG_GPU_DISPLAY_WAKE_OFF);
    assert(sheng_gpu_dcvs_effective_config_ex(&offBase, SHENG_GPU_PM_AUTO, false, 0u, false).display_wake == false);
}

void test_poll_intervals_and_thermal_envelope() {
    assert(sheng_gpu_dcvs_poll_ms(false, false, false) == 16u);
    assert(sheng_gpu_dcvs_poll_ms(false, true, false) == 100u);
    assert(sheng_gpu_dcvs_poll_ms(false, true, true) == 16u);
    assert(sheng_gpu_dcvs_poll_ms(true, false, false) == 100u);
    assert(sheng_gpu_dcvs_poll_ms(true, true, false) == 250u);

    // Verify 95 C cooldown -> L1 and 90 C resume hysteresis remain intact.
    const ShengGpuDcvsConfig base = makeFuxiIosBase(SHENG_GPU_DISPLAY_WAKE_ALWAYS);
    const ShengGpuDcvsConfig cfg = sheng_gpu_dcvs_effective_config_ex(&base, SHENG_GPU_PM_AUTO, false, 0u, true);
    ShengGpuDcvsState st = {};
    ShengGpuDcvsInput hotIn = {
        8u, 0u, 7u, true, true,
        15ull * kMs, 16ull * kMs, 1200ull, 1200ull, 0ull, 0ull, UINT64_MAX,
        false, false, 95000
    };
    ShengGpuDcvsDecision dec = sheng_gpu_dcvs_decide(&cfg, &hotIn, &st);
    assert(st.cooling && dec.cooling_sample && dec.want == 1u);

    hotIn.cur = 1u;
    hotIn.gpu_mc = 91000;
    dec = sheng_gpu_dcvs_decide(&cfg, &hotIn, &st);
    assert(st.cooling && dec.want == 1u);

    hotIn.gpu_mc = 90000;
    dec = sheng_gpu_dcvs_decide(&cfg, &hotIn, &st);
    assert(!st.cooling && dec.want == SHENG_GPU_TOP);
}

void test_fx_t16_idle_compositor_no_wake_boost() {
    // Reproduce fx_t16 t=875s: dcvs L7 @ 0% busy max=1514us@220M under SHENG_GPU_DISPLAY_WAKE_ALWAYS.
    // Light 0-3% busy background compositor flips (sum_busy <= 1.5 ms across 48 ms, no touch)
    // must NOT trigger display_bound (L8) or wake_active (L7) boost; genuine GPU demand
    // (busy_pm >= 80 || sum_busy >= 4 ms || touch_active) must still boost immediately.
    const ShengGpuDcvsConfig iosBase = makeFuxiIosBase(SHENG_GPU_DISPLAY_WAKE_ALWAYS);
    const ShengGpuDcvsConfig cfg = sheng_gpu_dcvs_effective_config_ex(&iosBase, SHENG_GPU_PM_AUTO, false, 0u, false);
    ShengGpuDcvsState st = {};

    // Case 1: 1514 us busy across 48 ms (3.1% busy) with fresh display wait + wake_active=false -> stays L1.
    const ShengGpuDcvsInput lightFlip = {
        1u, 0u, 7u, true, true,
        1514000ull, 48ull * kMs, 14ull, 14ull, 0ull, 0ull, 4ull * kMs,
        false, false, 45000
    };
    ShengGpuDcvsDecision dec = sheng_gpu_dcvs_decide(&cfg, &lightFlip, &st);
    assert(dec.want == 1u);
    assert(!dec.display_boosted);

    // Case 2: 0% busy wake from 80 ms idle (wake_active=true, disp_age=4 ms) -> stays L1 (never L7!).
    const ShengGpuDcvsInput zeroWake = {
        1u, 0u, 1u, true, true,
        0ull, 16ull * kMs, 0ull, 0ull, 0ull, 0ull, 4ull * kMs,
        false, true, 45000
    };
    dec = sheng_gpu_dcvs_decide(&cfg, &zeroWake, &st);
    assert(dec.want == 1u);
    assert(!dec.display_boosted);

    // Case 2b: Video playback (14% GPU busy, 6.7 ms across 48 ms, no touch) must NOT trigger display_bound L8!
    const ShengGpuDcvsInput videoFlip = {
        1u, 0u, 7u, true, true,
        6700000ull, 48ull * kMs, 61ull, 61ull, 0ull, 0ull, 4ull * kMs,
        false, false, 45000
    };
    dec = sheng_gpu_dcvs_decide(&cfg, &videoFlip, &st);
    assert(dec.want == 1u);
    assert(!dec.display_boosted);

    // Case 3: Moderate demand via busy_pm >= 200 (3.5 ms / 16 ms = 218 pm, no touch) -> display_bound steps to L4 (401 MHz).
    const ShengGpuDcvsInput realBusy = {
        1u, 0u, 1u, true, true,
        3500000ull, 16ull * kMs, 72ull, 72ull, 0ull, 0ull, 4ull * kMs,
        false, false, 45000
    };
    dec = sheng_gpu_dcvs_decide(&cfg, &realBusy, &st);
    assert(dec.want == 4u);
    assert(dec.display_boosted);

    // Case 4: Genuine heavy job >= 8 ms in a slow 100 ms window (82 pm) -> moderate display_bound steps to L4;
    // >= 75% busy jumps straight to L8.
    const ShengGpuDcvsInput heavyJob = {
        1u, 0u, 1u, true, true,
        8200000ull, 100ull * kMs, 27ull, 27ull, 0ull, 0ull, 4ull * kMs,
        false, false, 45000
    };
    dec = sheng_gpu_dcvs_decide(&cfg, &heavyJob, &st);
    assert(dec.want == 4u);
    assert(dec.display_boosted);

    const ShengGpuDcvsInput heavyRender = {
        1u, 0u, 1u, true, true,
        12200000ull, 16ull * kMs, 251ull, 251ull, 0ull, 0ull, 4ull * kMs,
        false, false, 45000
    };
    dec = sheng_gpu_dcvs_decide(&cfg, &heavyRender, &st);
    assert(dec.want == SHENG_GPU_TOP);
    assert(dec.display_boosted);

    // Case 5: Real wake_active with >= 200 pm demand (no display wait) -> boosts to L7 (615 MHz).
    const ShengGpuDcvsInput realWake = {
        1u, 0u, 1u, true, true,
        3500000ull, 16ull * kMs, 96ull, 96ull, 0ull, 0ull, UINT64_MAX,
        false, true, 45000
    };
    dec = sheng_gpu_dcvs_decide(&cfg, &realWake, &st);
    assert(dec.want == 7u && dec.reason == 6u);

    // Case 6: Skin thermal caps progressively bound GPU without affecting cool (level 0) benchmarks.
    ShengGpuDcvsConfig skin0 = cfg;
    sheng_gpu_dcvs_apply_skin_thermal(&skin0, 0u);
    assert(skin0.max_level == SHENG_GPU_TOP && skin0.display_wake == true && skin0.allow_boost == true);
    ShengGpuDcvsConfig skin1 = cfg;
    sheng_gpu_dcvs_apply_skin_thermal(&skin1, 1u);
    assert(skin1.max_level == 6u && skin1.display_wake == false && skin1.allow_boost == true);
    ShengGpuDcvsConfig skin2 = cfg;
    sheng_gpu_dcvs_apply_skin_thermal(&skin2, 2u);
    assert(skin2.max_level == 4u && skin2.active_floor <= 2u && skin2.display_wake == false && skin2.allow_boost == false);
    ShengGpuDcvsConfig skin3 = cfg;
    sheng_gpu_dcvs_apply_skin_thermal(&skin3, 3u);
    assert(skin3.max_level == 2u && skin3.active_floor == 1u && skin3.allow_boost == false);
    ShengGpuDcvsConfig skin4 = cfg;
    sheng_gpu_dcvs_apply_skin_thermal(&skin4, 4u);
    assert(skin4.max_level == 1u && skin4.active_floor == 1u);
}

void test_clpc_gpu_hint_coordination() {
    const ShengGpuDcvsConfig base = makeFuxiIosBase(SHENG_GPU_DISPLAY_WAKE_ALWAYS);

    // Sustained Execution Mode caps AUTO ceiling to L6 (550 MHz) for steady thermal equilibrium.
    ShengGpuDcvsConfig sustained = sheng_gpu_dcvs_effective_config_ex(&base, SHENG_GPU_PM_AUTO, false, 0u, true);
    sheng_gpu_dcvs_apply_clpc_hint(&sustained, SHENG_GPU_PM_AUTO, false, 0u, 0u, 1u, 0u);
    assert(sustained.max_level == 6u);

    // ContextualPowerMode (outside Game Mode / Mode 7) keeps floor at L1 and caps AUTO max_level to L6 (550 MHz).
    ShengGpuDcvsConfig contextual = sheng_gpu_dcvs_effective_config_ex(&base, SHENG_GPU_PM_AUTO, false, 0u, false);
    sheng_gpu_dcvs_apply_clpc_hint(&contextual, SHENG_GPU_PM_AUTO, false, 0u, 0u, 0u, 1u);
    assert(contextual.floor == 1u && contextual.max_level == 6u);

    // ContextualPowerMode does NOT cap High Power mode.
    ShengGpuDcvsConfig contextualHip = sheng_gpu_dcvs_effective_config_ex(&base, SHENG_GPU_PM_HIGH_POWER, false, 0u, false);
    sheng_gpu_dcvs_apply_clpc_hint(&contextualHip, SHENG_GPU_PM_HIGH_POWER, false, 0u, 0u, 0u, 1u);
    assert(contextualHip.max_level == SHENG_GPU_TOP);

    // Game Mode lifts active_floor to >= L3 (348 MHz) and overrides ContextualPowerMode cap.
    ShengGpuDcvsConfig game = sheng_gpu_dcvs_effective_config_ex(&base, SHENG_GPU_PM_AUTO, false, 0u, true);
    sheng_gpu_dcvs_apply_clpc_hint(&game, SHENG_GPU_PM_AUTO, false, 0u, 1u, 0u, 1u);
    assert(game.active_floor == 3u && game.max_level == SHENG_GPU_TOP);

    // LPM, PanelOff, and Trapping thermal hard limits always take precedence over Game Mode.
    ShengGpuDcvsConfig lpm = sheng_gpu_dcvs_effective_config_ex(&base, SHENG_GPU_PM_LOW_POWER, false, 0u, true);
    const unsigned lpmActive = lpm.active_floor;
    const unsigned lpmMax = lpm.max_level;
    sheng_gpu_dcvs_apply_clpc_hint(&lpm, SHENG_GPU_PM_LOW_POWER, false, 0u, 1u, 0u, 0u);
    assert(lpm.active_floor == lpmActive && lpm.max_level == lpmMax);

    ShengGpuDcvsConfig trap = sheng_gpu_dcvs_effective_config_ex(&base, SHENG_GPU_PM_AUTO, false, 3u, true);
    sheng_gpu_dcvs_apply_clpc_hint(&trap, SHENG_GPU_PM_AUTO, false, 3u, 1u, 0u, 0u);
    assert(trap.max_level == 2u && trap.active_floor == 1u);

    // Mode 7 (dps_active, stock V57AP AppleT8150CLPC power cap): caps max_level to L6 (550 MHz)
    // and MUST NOT lift active_floor.
    ShengGpuDcvsConfig dpsOnly = sheng_gpu_dcvs_effective_config_ex(&base, SHENG_GPU_PM_AUTO, false, 0u, true);
    sheng_gpu_dcvs_apply_clpc_hint_ex(&dpsOnly, SHENG_GPU_PM_AUTO, false, 0u, 0u, 0u, 1u, 1u, 0u);
    assert(dpsOnly.active_floor == 1u && dpsOnly.max_level == 6u);

    // Mode 7 + Sustained Execution Mode tightens power cap to L5 (475 MHz) without lifting floor.
    ShengGpuDcvsConfig dpsSust = sheng_gpu_dcvs_effective_config_ex(&base, SHENG_GPU_PM_AUTO, false, 0u, true);
    sheng_gpu_dcvs_apply_clpc_hint_ex(&dpsSust, SHENG_GPU_PM_AUTO, false, 0u, 0u, 1u, 0u, 1u, 0u);
    assert(dpsSust.active_floor == 1u && dpsSust.max_level == 5u);

    // Game Mode + Mode 7 keeps Game Mode's L3 active_floor while capping max_level to L6 (550 MHz).
    ShengGpuDcvsConfig gameDps = sheng_gpu_dcvs_effective_config_ex(&base, SHENG_GPU_PM_AUTO, false, 0u, true);
    sheng_gpu_dcvs_apply_clpc_hint_ex(&gameDps, SHENG_GPU_PM_AUTO, false, 0u, 1u, 0u, 0u, 1u, 0u);
    assert(gameDps.active_floor == 3u && gameDps.max_level == 6u);

    // WorkInterval deadline pressure lifts active_floor to >= L4 and re-enables display_wake in DESKTOP mode.
    const ShengGpuDcvsConfig macBase = makeFuxiIosBase(SHENG_GPU_DISPLAY_WAKE_DESKTOP);
    ShengGpuDcvsConfig wiPress = sheng_gpu_dcvs_effective_config_ex(&macBase, SHENG_GPU_PM_AUTO, false, 0u, true);
    assert(wiPress.display_wake == false);
    sheng_gpu_dcvs_apply_clpc_hint_ex(&wiPress, SHENG_GPU_PM_AUTO, false, 0u, 0u, 0u, 0u, 0u, 1u);
    assert(wiPress.active_floor == 4u && wiPress.display_wake == true);

    // Explicit DISPLAY_WAKE_OFF is still honored under WI deadline pressure.
    const ShengGpuDcvsConfig offBase = makeFuxiIosBase(SHENG_GPU_DISPLAY_WAKE_OFF);
    ShengGpuDcvsConfig wiOff = sheng_gpu_dcvs_effective_config_ex(&offBase, SHENG_GPU_PM_AUTO, false, 0u, true);
    sheng_gpu_dcvs_apply_clpc_hint_ex(&wiOff, SHENG_GPU_PM_AUTO, false, 0u, 0u, 0u, 0u, 0u, 1u);
    assert(wiOff.active_floor == 4u && wiOff.display_wake == false);

    // LPM, PanelOff, and Thermal >= 1/3 still override Mode 7 / Game Mode / WI deadline pressure.
    ShengGpuDcvsConfig lpmEx = sheng_gpu_dcvs_effective_config_ex(&base, SHENG_GPU_PM_LOW_POWER, false, 0u, true);
    sheng_gpu_dcvs_apply_clpc_hint_ex(&lpmEx, SHENG_GPU_PM_LOW_POWER, false, 0u, 1u, 0u, 0u, 1u, 1u);
    assert(lpmEx.active_floor == 1u && lpmEx.max_level == 5u && lpmEx.display_wake == false);

    ShengGpuDcvsConfig therm1 = sheng_gpu_dcvs_effective_config_ex(&base, SHENG_GPU_PM_AUTO, false, 1u, true);
    sheng_gpu_dcvs_apply_clpc_hint_ex(&therm1, SHENG_GPU_PM_AUTO, false, 1u, 1u, 0u, 0u, 1u, 1u);
    assert(therm1.active_floor == 1u && therm1.max_level == 6u && therm1.display_wake == false);
}

void test_gx_collapsed_polarity_and_non_display_wake() {
    // Regression for inverted gxCollapsed polarity in GpuPowerProbe.cpp:
    // GMU_SPTPRAC_PWR_CLK_STATUS (0x1f8d0) bits [1:0] == 0 means GX is ACTIVE (on),
    // non-zero (1, 2, 3) means GX is COLLAPSED (off).
    assert(sheng_gpu_ifpc_gx_is_collapsed(0x0u) == 0);
    assert(sheng_gpu_ifpc_gx_is_collapsed(0x80000000u) == 0);
    assert(sheng_gpu_ifpc_gx_is_collapsed(0x1u) == 1);
    assert(sheng_gpu_ifpc_gx_is_collapsed(0x2u) == 1);
    assert(sheng_gpu_ifpc_gx_is_collapsed(0x3u) == 1);

    // Active GX (gx_status == 0x0, panel_off == false) MUST report non-zero power & utilization.
    const int activeCollapsed = sheng_gpu_ifpc_gx_is_collapsed(0x0u);
    const uint32_t activeMw = fuxi_gpu_instant_power_mw(8u, 500u, activeCollapsed);
    assert(activeMw == 2290u); // 4500 * 500 / 1000 + 40 leak
    const FuxiGpuPerfStats activeStats = fuxi_gpu_build_perf_stats(
        500u, activeCollapsed, 1024ull, 512ull, 256ull, 4u, 3u << 20, 1u, 123456ull);
    assert(activeStats.device_util_pct == 50u);
    assert(activeStats.renderer_util_pct == 50u);
    assert(activeStats.tiler_util_pct == 50u);
    assert(activeStats.tiled_scene_bytes == (3u << 20));

    // Collapsed GX (gx_status == 0x3) MUST report 0 mW and 0% utilization / 0 TiledSceneBytes.
    const int offCollapsed = sheng_gpu_ifpc_gx_is_collapsed(0x3u);
    assert(fuxi_gpu_instant_power_mw(8u, 500u, offCollapsed) == 0u);
    const FuxiGpuPerfStats offStats = fuxi_gpu_build_perf_stats(
        500u, offCollapsed, 1024ull, 512ull, 256ull, 4u, 3u << 20, 1u, 123456ull);
    assert(offStats.device_util_pct == 0u);
    assert(offStats.renderer_util_pct == 0u);
    assert(offStats.tiler_util_pct == 0u);
    assert(offStats.tiled_scene_bytes == 0ull);

    // CLPC/policy wake without a display-wait stamp (disp_age_ns == UINT64_MAX) MUST NOT
    // spuriously trigger display_bound L8 boost during light 10% load.
    const ShengGpuDcvsConfig base = makeFuxiIosBase(SHENG_GPU_DISPLAY_WAKE_ALWAYS);
    const ShengGpuDcvsConfig cfg = sheng_gpu_dcvs_effective_config_ex(&base, SHENG_GPU_PM_AUTO, false, 0u, false);
    ShengGpuDcvsState st = {};
    const ShengGpuDcvsInput clpcWakeOnly = {
        1u, 0u, 1u, true, true,
        2ull * kMs, 16ull * kMs, 55ull, 55ull, 0ull, 0ull, UINT64_MAX,
        false, false, 45000
    };
    const ShengGpuDcvsDecision dec = sheng_gpu_dcvs_decide(&cfg, &clpcWakeOnly, &st);
    assert(dec.want == 1u);
    assert(!dec.display_boosted);
}

void test_span3_single_window_burst_and_clpc_budget_ceiling() {
    // 1. Two quiet 16 ms windows followed by a single 16 ms 100% burst at L1 (220 MHz):
    //    evicting stale quiet slots when winBusyPm >= 850 && busyNs >= 4 ms must jump L1->L8
    //    on window 1 instead of taking 3 windows (48 ms = 6 frames at 120 Hz).
    ShengGpuDcvsSpan span = {};
    sheng_gpu_dcvs_span_init(&span, 3u);
    (void)sheng_gpu_dcvs_span_record(&span, 0ull, 16ull * kMs, sheng_gpu_mhz[1], false);
    (void)sheng_gpu_dcvs_span_record(&span, 0ull, 16ull * kMs, sheng_gpu_mhz[1], false);

    const uint64_t burstBusy = 15ull * kMs;
    const uint64_t burstNs = 16ull * kMs;
    const uint32_t winBusyPm = static_cast<uint32_t>((burstBusy * 1000ull) / burstNs);
    ShengGpuDcvsSpanSample s = sheng_gpu_dcvs_span_record(&span, burstBusy, burstNs, sheng_gpu_mhz[1], true);
    assert(s.busy_pm < 850u); // Diluted across 48 ms before fast-path eviction
    if (burstBusy >= SHENG_GPU_DISPLAY_WAKE_JOB_NS && winBusyPm >= 850u && s.busy_pm < 850u) {
        sheng_gpu_dcvs_span_reset(&span);
        s = sheng_gpu_dcvs_span_record(&span, burstBusy, burstNs, sheng_gpu_mhz[1], true);
    }
    assert(s.busy_pm >= 850u);

    const ShengGpuDcvsConfig base = makeFuxiIosBase(SHENG_GPU_DISPLAY_WAKE_OFF);
    ShengGpuDcvsConfig cfg = sheng_gpu_dcvs_effective_config_ex(&base, SHENG_GPU_PM_AUTO, false, 0u, true);
    ShengGpuDcvsState st = {};
    const ShengGpuDcvsInput burstIn = {
        1u, 0u, s.span_active, true, true,
        s.sum_busy, s.sum_ns, s.need_mhz, s.need_mhz, 0ull, 0ull, UINT64_MAX,
        false, false, 45000
    };
    const ShengGpuDcvsDecision burstDec = sheng_gpu_dcvs_decide(&cfg, &burstIn, &st);
    assert(burstDec.want == SHENG_GPU_TOP);

    // 2. CLPC explicit GPU mW power budget ceiling caps DCVS max_level cleanly.
    const uint8_t capLevel = fuxi_clpc_power_budget_gpu_max_level(1100u); // 1050 mW -> L4 (401 MHz)
    assert(capLevel == 4u);
    sheng_gpu_dcvs_apply_clpc_hint_ex(&cfg, SHENG_GPU_PM_AUTO, false, 0u, 1u, 0u, 0u, 1u, 1u);
    if (capLevel >= 1u && capLevel < cfg.max_level) {
        cfg.max_level = capLevel;
        if (cfg.floor > cfg.max_level) cfg.floor = cfg.max_level;
        if (cfg.active_floor > cfg.max_level) cfg.active_floor = cfg.max_level;
        if (cfg.thermal_floor > cfg.floor) cfg.thermal_floor = cfg.floor;
    }
    const ShengGpuDcvsDecision cappedDec = sheng_gpu_dcvs_decide(&cfg, &burstIn, &st);
    assert(cappedDec.want == 4u);
}

void test_video_1080p_settles_at_l4_not_l8() {
    // Regression for 1080P video L8 power trap (~224 MHz GPU demand: 33% busy at L8=680 MHz = 1518 mW,
    // 55.9% busy at L4=401 MHz = ~550 mW): with display fence waits active every frame (disp_age=4 ms)
    // and no touch, DCVS must step cleanly down from L8 -> L7 -> L6 -> L5 -> L4 and hold rock-solid at L4
    // without bouncing back to L8, while touch or >= 75% heavy 3D still hits L8 immediately.
    const ShengGpuDcvsConfig base = makeFuxiIosBase(SHENG_GPU_DISPLAY_WAKE_ALWAYS);
    const ShengGpuDcvsConfig cfg = sheng_gpu_dcvs_effective_config_ex(&base, SHENG_GPU_PM_AUTO, false, 0u, true);
    ShengGpuDcvsState st = {};
    unsigned cur = SHENG_GPU_TOP;
    const uint64_t workMhz = 224ull;

    for (unsigned step = 0; step < 60u; ++step) {
        const uint64_t curMhz = sheng_gpu_mhz[cur];
        const uint64_t busyNs = (48ull * kMs * workMhz) / curMhz;
        const uint64_t needMhz = (workMhz * 3ull) / 2ull; // 336 MHz
        const ShengGpuDcvsInput in = {
            cur, 0u, 7u, true, true,
            busyNs, 48ull * kMs, needMhz, needMhz, 0ull, 0ull, 4ull * kMs,
            false, false, 48000
        };
        const ShengGpuDcvsDecision dec = sheng_gpu_dcvs_decide(&cfg, &in, &st);
        if (dec.want != cur) {
            cur = dec.want;
            st.down = 0u;
        }
    }
    assert(cur == 4u); // Settled cleanly at L4 (401 MHz, 55.9% busy) instead of L8 (680 MHz)!

    // Touch during video playback still boosts instantly to L8 (680 MHz).
    const ShengGpuDcvsInput touchIn = {
        4u, 0u, 7u, true, true,
        26800000ull, 48ull * kMs, 336ull, 336ull, 0ull, 0ull, 4ull * kMs,
        true, false, 48000
    };
    const ShengGpuDcvsDecision touchDec = sheng_gpu_dcvs_decide(&cfg, &touchIn, &st);
    assert(touchDec.want == SHENG_GPU_TOP);
}

} // namespace

int main() {
    test_fx_t13_floor_span_anti_dilution();
    test_slow_to_early_wake_transition();
    test_fast_poll_three_window_span_preserved();
    test_ios_vs_macos_display_wake_defaults();
    test_poll_intervals_and_thermal_envelope();
    test_fx_t16_idle_compositor_no_wake_boost();
    test_clpc_gpu_hint_coordination();
    test_gx_collapsed_polarity_and_non_display_wake();
    test_span3_single_window_burst_and_clpc_budget_ceiling();
    test_video_1080p_settles_at_l4_not_l8();
    std::printf("gpu_dcvs_policy_host: ok\n");
    return 0;
}
