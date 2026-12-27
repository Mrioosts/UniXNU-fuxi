/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Host ASan+UBSan unit tests for FuxiClpcCore.h (native XNU perfcontrol / AppleCLPC / SFI / GPU power). */
#include <stdio.h>
#include <stdlib.h>
#include "FuxiClpcCore.h"

static int failures = 0;

#define CHECK(cond, msg) do { \
    if (!(cond)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, msg); \
        ++failures; \
    } \
} while (0)

static void test_topology_and_tiers(void)
{
    CHECK(fuxi_clpc_cpu_to_domain(0) == 0u, "cpu0 -> d0 (A510)");
    CHECK(fuxi_clpc_cpu_to_domain(2) == 0u, "cpu2 -> d0 (A510)");
    CHECK(fuxi_clpc_cpu_to_domain(3) == 1u, "cpu3 -> d1 (Gold)");
    CHECK(fuxi_clpc_cpu_to_domain(6) == 1u, "cpu6 -> d1 (Gold)");
    CHECK(fuxi_clpc_cpu_to_domain(7) == 2u, "cpu7 -> d2 (Prime)");

    CHECK(fuxi_clpc_class_to_tier(FUXI_PCL_IDLE) == FUXI_CLPC_TIER_IDLE, "IDLE tier");
    CHECK(fuxi_clpc_class_to_tier(FUXI_PCL_BACKGROUND) == FUXI_CLPC_TIER_BG, "BG tier");
    CHECK(fuxi_clpc_class_to_tier(FUXI_PCL_UTILITY) == FUXI_CLPC_TIER_BG, "UTILITY tier");
    CHECK(fuxi_clpc_class_to_tier(FUXI_PCL_NONUI) == FUXI_CLPC_TIER_NORMAL, "NONUI tier");
    CHECK(fuxi_clpc_class_to_tier(FUXI_PCL_KERNEL) == FUXI_CLPC_TIER_NORMAL, "KERNEL tier");
    CHECK(fuxi_clpc_class_to_tier(FUXI_PCL_USER_INITIATED) == FUXI_CLPC_TIER_INTERACTIVE, "IN tier");
    CHECK(fuxi_clpc_class_to_tier(FUXI_PCL_UI) == FUXI_CLPC_TIER_INTERACTIVE, "UI tier");
    CHECK(fuxi_clpc_class_to_tier(FUXI_PCL_ABOVEUI) == FUXI_CLPC_TIER_INTERACTIVE, "ABOVEUI tier");
    CHECK(fuxi_clpc_class_to_tier(FUXI_PCL_REALTIME) == FUXI_CLPC_TIER_INTERACTIVE, "RT tier");
}

static void test_work_interval_budget(void)
{
    int missed = -1;
    CHECK(fuxi_clpc_wi_is_render(FUXI_WI_TYPE_CA_RENDER | 0x3u) == 1, "CA_RENDER is render");
    CHECK(fuxi_clpc_wi_is_render(FUXI_WI_TYPE_CA_CLIENT) == 1, "CA_CLIENT is render");
    CHECK(fuxi_clpc_wi_is_render(FUXI_WI_TYPE_COREAUDIO) == 0, "COREAUDIO is not render");
    CHECK(fuxi_clpc_wi_is_audio(FUXI_WI_TYPE_COREAUDIO) == 1, "COREAUDIO is audio");

    /* 120 Hz frame: 8.33 ms = 200000 ticks @ 24 MHz. Finish at 4.16 ms -> 500 pm, not missed. */
    uint32_t pm = fuxi_clpc_wi_budget_pm(1000000ull, 1100000ull, 1200000ull, &missed);
    CHECK(pm == 500u && missed == 0, "50% frame budget");

    /* Overrun: finish at 1250000 > deadline 1200000 -> 1250 pm, missed=1. */
    pm = fuxi_clpc_wi_budget_pm(1000000ull, 1250000ull, 1200000ull, &missed);
    CHECK(pm == 1250u && missed == 1, "125% frame overrun");

    /* Extreme overrun clamps cleanly at 2000 pm. */
    pm = fuxi_clpc_wi_budget_pm(1000000ull, 5000000ull, 1200000ull, &missed);
    CHECK(pm == 2000u && missed == 1, "extreme overrun clamped to 2000 pm");

    /* Malformed timestamps return 0 without dividing by zero. */
    pm = fuxi_clpc_wi_budget_pm(1200000ull, 1300000ull, 1200000ull, &missed);
    CHECK(pm == 0u && missed == 0, "zero budget guarded");
}

static void test_domain_advice(void)
{
    FuxiClpcWindowHint h = {0};
    h.active = 1u;
    h.bg_cap_enabled = 1u;
    h.wi_enabled = 1u;
    h.dom_tier[0] = FUXI_CLPC_TIER_BG;
    h.dom_tier[1] = FUXI_CLPC_TIER_BG;
    h.dom_tier[2] = FUXI_CLPC_TIER_IDLE;

    /* BG-only domains get efficiency ceilings and turbo block. */
    FuxiClpcDomainAdvice a0 = fuxi_clpc_domain_advice(0, &h, 0, 0, 0);
    FuxiClpcDomainAdvice a1 = fuxi_clpc_domain_advice(1, &h, 0, 0, 0);
    FuxiClpcDomainAdvice a2 = fuxi_clpc_domain_advice(2, &h, 0, 0, 0);
    CHECK(a0.max_pct == 65u && a0.block_turbo == 1u && a0.min_pct == 0u, "d0 BG cap 65%");
    CHECK(a1.max_pct == 55u && a1.block_turbo == 1u && a1.min_pct == 0u, "d1 BG cap 55%");
    CHECK(a2.max_pct == 45u && a2.block_turbo == 1u && a2.min_pct == 0u, "d2 IDLE/BG cap 45%");

    /* Interactive thread on d1 immediately removes BG cap. */
    h.dom_tier[1] = FUXI_CLPC_TIER_INTERACTIVE;
    a1 = fuxi_clpc_domain_advice(1, &h, 0, 0, 0);
    CHECK(a1.max_pct == 100u && a1.block_turbo == 0u, "interactive lifts BG cap");

    /* Easy 120 Hz render WorkInterval (<50% budget) imposes no forced lift. */
    h.render_wi_active = 1u;
    h.wi_util_pm = 420u;
    h.wi_overruns = 0u;
    a1 = fuxi_clpc_domain_advice(1, &h, 0, 0, 0);
    CHECK(a1.min_pct == 0u && a1.urgent_lift == 0u, "easy render frame stays quiet");

    /* Render deadline overrun triggers urgent lift (80% P, 60% E) even if domain only saw BG. */
    h.wi_util_pm = 1120u;
    h.wi_overruns = 1u;
    a0 = fuxi_clpc_domain_advice(0, &h, 0, 0, 0);
    a1 = fuxi_clpc_domain_advice(1, &h, 0, 0, 0);
    CHECK(a0.max_pct == 100u && a0.min_pct == 60u && a0.urgent_lift == 1u, "overrun lifts d0 to 60%");
    CHECK(a1.max_pct == 100u && a1.min_pct == 80u && a1.urgent_lift == 1u, "overrun lifts d1 to 80%");

    /* Runnable scheduling latency spike (>= 4 ms NORMAL) lifts P/Prime to 75%. */
    h.render_wi_active = 0u;
    h.wi_overruns = 0u;
    h.wi_util_pm = 0u;
    h.normal_lat_us = 5000u;
    a1 = fuxi_clpc_domain_advice(1, &h, 0, 0, 0);
    CHECK(a1.min_pct == 75u && a1.urgent_lift == 1u, "sched latency lifts P to 75%");
}

static void test_sfi_policy(void)
{
    FuxiClpcSfiPolicy s = fuxi_clpc_compute_sfi(0, 0, 0, 0);
    CHECK(s.window_us == 0ull && s.bg_offtime_us == 0ull && s.utility_offtime_us == 0ull, "nominal auto SFI off");

    s = fuxi_clpc_compute_sfi(0, 1, 0, 0);
    CHECK(s.window_us == 20000ull && s.bg_offtime_us == 10000ull && s.utility_offtime_us == 2000ull, "LPM SFI");

    s = fuxi_clpc_compute_sfi(0, 0, 1, 0);
    CHECK(s.window_us == 20000ull && s.bg_offtime_us == 8000ull && s.utility_offtime_us == 0ull, "Game Mode BG SFI");

    s = fuxi_clpc_compute_sfi(0, 0, 1, 1);
    CHECK(s.window_us == 0ull, "Game Mode SFI suppressed when panel off");

    s = fuxi_clpc_compute_sfi(2, 0, 0, 0);
    CHECK(s.window_us == 20000ull && s.bg_offtime_us == 12000ull && s.utility_offtime_us == 4000ull, "Heavy thermal SFI");

    s = fuxi_clpc_compute_sfi(4, 1, 1, 0);
    CHECK(s.window_us == 20000ull && s.bg_offtime_us == 16000ull && s.utility_offtime_us == 12000ull, "Critical thermal SFI wins");
}

static void test_user_client_state(void)
{
    FuxiClpcUserState st;
    fuxi_clpc_user_init(&st);
    uint64_t out = 99u;

    /* Mode 1 = Low Power Mode (flags bit 0 = isGet, bit 1 = value). */
    CHECK(fuxi_clpc_user_handle_mode(&st, FUXI_CLPC_MODE_LOW_POWER, (1ull << 1), &out) == 0, "set LPM on");
    CHECK(out == 1ull && fuxi_clpc_effective_power_mode(&st) == FUXI_CLPC_PM_LOW_POWER, "LPM active");

    /* Mode 4 = HiP Mode on while LPM on -> LPM still wins. */
    CHECK(fuxi_clpc_user_handle_mode(&st, FUXI_CLPC_MODE_HIGH_POWER, (1ull << 1), &out) == 0, "set HiP on");
    CHECK(fuxi_clpc_effective_power_mode(&st) == FUXI_CLPC_PM_LOW_POWER, "LPM overrides HiP");

    /* Turn LPM off -> HiP takes effect. */
    CHECK(fuxi_clpc_user_handle_mode(&st, FUXI_CLPC_MODE_LOW_POWER, 0ull, &out) == 0, "set LPM off");
    CHECK(out == 0ull && fuxi_clpc_effective_power_mode(&st) == FUXI_CLPC_PM_HIGH_POWER, "HiP active");

    /* Get HiP Mode (isGet = 1, val = 0 must NOT overwrite stored state). */
    CHECK(fuxi_clpc_user_handle_mode(&st, FUXI_CLPC_MODE_HIGH_POWER, 1ull, &out) == 0, "get HiP");
    CHECK(out == 1ull, "get preserves HiP=1");

    /* Mode 5 returns unsupported (-2), matching AppleT8150CLPC. */
    CHECK(fuxi_clpc_user_handle_mode(&st, FUXI_CLPC_MODE_UNSUPPORTED_5, 0ull, &out) == -2, "mode 5 unsupported");

    /* sel 9 ContextualPowerMode. */
    CHECK(fuxi_clpc_user_handle_contextual(&st, 1ull, (1ull << 1), &out) == 0 && out == 1ull, "contextual on");
    CHECK(fuxi_clpc_user_handle_contextual(&st, 2ull, 0ull, &out) == -2, "contextual mode != 1 unsupported");

    /* Per-PID Game Mode & DPS (sel 2 & sel 8). */
    CHECK(fuxi_clpc_user_handle_pid_policy(&st, 0, 1234, FUXI_CLPC_PID_TYPE_GAME_MODE, 1) == 0, "sel2 game pid 1234 on");
    CHECK(fuxi_clpc_user_handle_pid_policy(&st, 0, 1234, FUXI_CLPC_PID_TYPE_DPS_SEL2, 1) == 0, "sel2 dps pid 1234 on");
    CHECK(fuxi_clpc_user_handle_pid_policy(&st, 1, 5678, FUXI_CLPC_PID_TYPE_DPS_SEL8, 1) == 0, "sel8 dps pid 5678 on");
    CHECK(st.game_mode_count == 1u && st.dps_count == 2u, "refcounts match");

    CHECK(fuxi_clpc_user_handle_pid_policy(&st, 0, 1234, FUXI_CLPC_PID_TYPE_GAME_MODE, 0) == 0, "sel2 game pid 1234 off");
    CHECK(st.game_mode_count == 0u && st.dps_count == 2u, "game cleared, dps kept");

    /* Invalid types rejected. */
    CHECK(fuxi_clpc_user_handle_pid_policy(&st, 0, 1234, 4, 1) == -1, "sel2 rejects type 4");
    CHECK(fuxi_clpc_user_handle_pid_policy(&st, 1, 1234, 9, 1) == -1, "sel8 rejects type 9");
}

static void test_gpu_power_estimator(void)
{
    CHECK(fuxi_gpu_instant_power_mw(8, 1000, 1) == 0u, "collapsed IFPC -> 0 mW");
    CHECK(fuxi_gpu_instant_power_mw(8, 1000, 0) == 4500u, "L8 100% -> 4500 mW");
    CHECK(fuxi_gpu_instant_power_mw(1, 500, 0) == 200u, "L1 50% -> 160+40=200 mW");

    uint32_t f = 0u;
    f = fuxi_gpu_filter_power_mw(f, 1000u);
    CHECK(f == 250u, "EWMA step 1 from 0 to 1000");
    f = fuxi_gpu_filter_power_mw(3u, 0u);
    CHECK(f == 0u, "EWMA decays cleanly to 0");

    /* Standard AGXAccelerator PerformanceStatistics snapshot math. */
    FuxiGpuPerfStats ps = fuxi_gpu_build_perf_stats(
        476u, 0, 2048ull, 4096ull, 1024ull, 4u, 3145728ull, 2u, 12345678ull);
    CHECK(ps.device_util_pct == 48u && ps.renderer_util_pct == 48u && ps.tiler_util_pct == 48u, "47.6% rounds to 48%");
    CHECK(ps.in_use_sysmem_bytes == (6144ull << 10), "in-use = user BO + pool BO");
    CHECK(ps.driver_sysmem_bytes == ((1024ull << 10) + (4ull << 14)), "driver = imports + kernel BOs");
    CHECK(ps.alloc_sysmem_bytes == ps.in_use_sysmem_bytes + ps.driver_sysmem_bytes, "alloc = in-use + driver");
    CHECK(ps.allocated_pb_bytes == (4096ull << 10), "PB size = pool alive bytes");
    CHECK(ps.tiled_scene_bytes == 3145728ull && ps.split_scene_count == 0ull, "GMEM reported while active");
    CHECK(ps.recovery_count == 2u && ps.last_recovery_time_us == 12345678ull, "recovery telemetry preserved");

    FuxiGpuPerfStats idlePs = fuxi_gpu_build_perf_stats(
        999u, 1, 0ull, 0ull, 0ull, 0u, 3145728ull, 0u, 0ull);
    CHECK(idlePs.device_util_pct == 0u && idlePs.tiled_scene_bytes == 0ull, "GX collapsed reports 0% & 0 GMEM");
}

int main(void)
{
    test_topology_and_tiers();
    test_work_interval_budget();
    test_domain_advice();
    test_sfi_policy();
    test_user_client_state();
    test_gpu_power_estimator();
    if (failures) {
        fprintf(stderr, "fuxi_clpc_host: %d failure(s)\n", failures);
        return 1;
    }
    printf("fuxi_clpc_host: all checks passed\n");
    return 0;
}
