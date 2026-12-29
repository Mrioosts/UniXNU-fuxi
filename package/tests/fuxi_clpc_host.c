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
    CHECK(FUXI_CLPC_INIT_TIER == FUXI_CLPC_TIER_IDLE, "initial CPU tier is IDLE (not NORMAL/BALANCED)");
    CHECK(FUXI_CLPC_PROP_VERSION == 2u, "AppleCLPC #clpc-version property is 2 (V57AP)");
    CHECK(FUXI_CLPC_ABI_VERSION == 3u, "AppleCLPCUserClient sel 1 ABI version is 3 (V57AP)");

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

static void test_selector_entitlement_matrix(void)
{
    /* Verify exact V57AP AppleT8150CLPC 10-selector privilege codes [2, 1, 3, 0, 3, 4, 6, 3, 3, 7]. */
    static const uint8_t kExpected[10] = {2u, 1u, 3u, 0u, 3u, 4u, 6u, 3u, 3u, 7u};
    for (uint32_t s = 0u; s < 10u; ++s) {
        CHECK(fuxi_clpc_selector_priv_code(s) == kExpected[s], "selector priv code matches V57AP");
    }
    CHECK(fuxi_clpc_selector_priv_code(10u) == FUXI_CLPC_PRIV_DENY, "out-of-range selector denied");

    const FuxiClpcClientPrivs none = {0, 0, 0, 0, 0};
    const FuxiClpcClientPrivs root_only = {1, 0, 0, 0, 0};
    const FuxiClpcClientPrivs analysis_only = {0, 1, 0, 0, 0};
    const FuxiClpcClientPrivs root_analysis = {1, 1, 0, 0, 0};
    const FuxiClpcClientPrivs policy_only = {0, 0, 1, 0, 0};
    const FuxiClpcClientPrivs root_policy = {1, 0, 1, 0, 0};
    const FuxiClpcClientPrivs reporting_only = {0, 0, 0, 1, 0};
    const FuxiClpcClientPrivs seeding_only = {0, 0, 0, 0, 1};
    const FuxiClpcClientPrivs root_seeding = {1, 0, 0, 0, 1};
    const FuxiClpcClientPrivs all = {1, 1, 1, 1, 1};

    /* sel 0: root && analysis */
    CHECK(fuxi_clpc_selector_allowed(0u, &none) == 0, "sel 0 denies unprivileged");
    CHECK(fuxi_clpc_selector_allowed(0u, &root_only) == 0, "sel 0 denies root without analysis");
    CHECK(fuxi_clpc_selector_allowed(0u, &analysis_only) == 0, "sel 0 denies analysis without root");
    CHECK(fuxi_clpc_selector_allowed(0u, &reporting_only) == 0, "sel 0 denies reporting-only");
    CHECK(fuxi_clpc_selector_allowed(0u, &root_analysis) == 1, "sel 0 allows root && analysis");

    /* sel 1: UNRESTRICTED (getVersion -> 3) */
    CHECK(fuxi_clpc_selector_allowed(1u, NULL) == 1, "sel 1 allows NULL privs");
    CHECK(fuxi_clpc_selector_allowed(1u, &none) == 1, "sel 1 allows unprivileged");

    /* sel 3: ALWAYS denied (even with root + all entitlements) */
    CHECK(fuxi_clpc_selector_allowed(3u, &none) == 0, "sel 3 denies unprivileged");
    CHECK(fuxi_clpc_selector_allowed(3u, &all) == 0, "sel 3 denies all-entitled root");

    /* sel 2, 4, 7, 8: root && policy */
    const uint32_t root_policy_sels[4] = {2u, 4u, 7u, 8u};
    for (unsigned i = 0u; i < 4u; ++i) {
        const uint32_t s = root_policy_sels[i];
        CHECK(fuxi_clpc_selector_allowed(s, &none) == 0, "sel 2/4/7/8 denies unprivileged");
        CHECK(fuxi_clpc_selector_allowed(s, &root_only) == 0, "sel 2/4/7/8 denies root without policy");
        CHECK(fuxi_clpc_selector_allowed(s, &policy_only) == 0, "sel 2/4/7/8 denies policy without root");
        CHECK(fuxi_clpc_selector_allowed(s, &root_policy) == 1, "sel 2/4/7/8 allows root && policy");
    }

    /* sel 5: reporting (no root required) */
    CHECK(fuxi_clpc_selector_allowed(5u, &none) == 0, "sel 5 denies unprivileged");
    CHECK(fuxi_clpc_selector_allowed(5u, &root_seeding) == 0, "sel 5 denies root && seeding");
    CHECK(fuxi_clpc_selector_allowed(5u, &reporting_only) == 1, "sel 5 allows reporting without root");

    /* sel 6: root && seeding */
    CHECK(fuxi_clpc_selector_allowed(6u, &seeding_only) == 0, "sel 6 denies seeding without root");
    CHECK(fuxi_clpc_selector_allowed(6u, &reporting_only) == 0, "sel 6 denies reporting-only");
    CHECK(fuxi_clpc_selector_allowed(6u, &root_seeding) == 1, "sel 6 allows root && seeding");

    /* sel 9: policy (no root required) */
    CHECK(fuxi_clpc_selector_allowed(9u, &none) == 0, "sel 9 denies unprivileged");
    CHECK(fuxi_clpc_selector_allowed(9u, &root_only) == 0, "sel 9 denies root without policy");
    CHECK(fuxi_clpc_selector_allowed(9u, &policy_only) == 1, "sel 9 allows policy without root");

    /* sel >= 10: denied */
    CHECK(fuxi_clpc_selector_allowed(10u, &all) == 0, "sel 10 denied");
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

    /* BG-only domains get efficiency ceilings and turbo block; IDLE (0) MUST NOT be capped as BG! */
    FuxiClpcDomainAdvice a0 = fuxi_clpc_domain_advice(0, &h, 0, 0, 0);
    FuxiClpcDomainAdvice a1 = fuxi_clpc_domain_advice(1, &h, 0, 0, 0);
    FuxiClpcDomainAdvice a2 = fuxi_clpc_domain_advice(2, &h, 0, 0, 0);
    CHECK(a0.max_pct == 65u && a0.block_turbo == 1u && a0.min_pct == 0u, "d0 BG cap 65%");
    CHECK(a1.max_pct == 55u && a1.block_turbo == 1u && a1.min_pct == 0u, "d1 BG cap 55%");
    CHECK(a2.max_pct == 100u && a2.block_turbo == 0u && a2.min_pct == 0u, "d2 IDLE is NOT capped as BG");

    /* Actual BG-only work on d2 gets the 45% BG cap and turbo block. */
    h.dom_tier[2] = FUXI_CLPC_TIER_BG;
    a2 = fuxi_clpc_domain_advice(2, &h, 0, 0, 0);
    CHECK(a2.max_pct == 45u && a2.block_turbo == 1u && a2.min_pct == 0u, "d2 BG cap 45%");
    h.dom_tier[2] = FUXI_CLPC_TIER_IDLE;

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

    /* Per-domain scheduler latency isolation: E-cluster congestion MUST NOT lift P/Prime! */
    h.render_wi_active = 0u;
    h.wi_overruns = 0u;
    h.wi_util_pm = 0u;
    h.dom_tier[2] = FUXI_CLPC_TIER_NORMAL;
    h.dom_lat_valid = 1u;
    h.dom_normal_lat_us[0] = 9000u; /* E-cluster congested */
    h.dom_normal_lat_us[1] = 0u;
    h.dom_normal_lat_us[2] = 0u;
    a1 = fuxi_clpc_domain_advice(1, &h, 0, 0, 0);
    a2 = fuxi_clpc_domain_advice(2, &h, 0, 0, 0);
    CHECK(a1.min_pct == 0u && a1.urgent_lift == 0u, "E-cluster latency does not lift Gold");
    CHECK(a2.min_pct == 0u && a2.urgent_lift == 0u, "E-cluster latency does not lift Prime");

    /* Per-domain Gold congestion lifts Gold to 75% without lifting Prime. */
    h.dom_normal_lat_us[1] = 5000u;
    a1 = fuxi_clpc_domain_advice(1, &h, 0, 0, 0);
    a2 = fuxi_clpc_domain_advice(2, &h, 0, 0, 0);
    CHECK(a1.min_pct == 75u && a1.urgent_lift == 1u, "Gold latency lifts Gold to 75%");
    CHECK(a2.min_pct == 0u && a2.urgent_lift == 0u, "Gold latency does not lift Prime");

    /* Active mW power budget caps CPU ceiling and bounds any lift floor (never boosts!). */
    h.dom_normal_lat_us[1] = 5000u;
    h.game_mode = 1u;
    h.cpu_budget_mw = 3500u; /* tight 3.5 W budget -> d0=80%, d1=70%, d2=60%, block_turbo=1 */
    a1 = fuxi_clpc_domain_advice(1, &h, 0, 0, 0);
    a2 = fuxi_clpc_domain_advice(2, &h, 0, 0, 0);
    CHECK(a1.max_pct == 70u && a1.min_pct == 70u && a1.block_turbo == 1u, "3500 mW budget caps d1 at 70%");
    CHECK(a2.max_pct == 60u && a2.min_pct == 60u && a2.block_turbo == 1u, "3500 mW budget caps d2 at 60%");

    /* Dynamic Power Scaling (sel 4 Mode 7 / dps_active): power/frequency cap, never a floor lift! */
    h.cpu_budget_mw = 0u;
    h.dom_normal_lat_us[1] = 0u;
    h.game_mode = 0u;
    h.dps_active = 1u;
    h.dom_tier[0] = FUXI_CLPC_TIER_NORMAL;
    h.dom_tier[1] = FUXI_CLPC_TIER_NORMAL;
    h.dom_tier[2] = FUXI_CLPC_TIER_NORMAL;
    a0 = fuxi_clpc_domain_advice(0, &h, 0, 0, 0);
    a1 = fuxi_clpc_domain_advice(1, &h, 0, 0, 0);
    a2 = fuxi_clpc_domain_advice(2, &h, 0, 0, 0);
    CHECK(a0.max_pct == 90u && a0.min_pct == 0u && a0.block_turbo == 1u, "DPS caps d0 at 90% with no floor lift");
    CHECK(a1.max_pct == 80u && a1.min_pct == 0u && a1.block_turbo == 1u, "DPS caps d1 at 80% with no floor lift");
    CHECK(a2.max_pct == 75u && a2.min_pct == 0u && a2.block_turbo == 1u, "DPS caps d2 at 75% with no floor lift");
    /* DPS also bounds any render overrun lift floor to max_pct. */
    h.render_wi_active = 1u;
    h.wi_overruns = 1u;
    a2 = fuxi_clpc_domain_advice(2, &h, 0, 0, 0);
    CHECK(a2.max_pct == 75u && a2.min_pct == 75u && a2.block_turbo == 1u, "DPS bounds render lift floor to 75%");
    h.render_wi_active = 0u;
    h.wi_overruns = 0u;
    h.dps_active = 0u;

    /* Sustained Execution Mode trims P/Prime peaks and blocks turbo. */
    h.sustained_mode = 1u;
    a1 = fuxi_clpc_domain_advice(1, &h, 0, 0, 0);
    a2 = fuxi_clpc_domain_advice(2, &h, 0, 0, 0);
    CHECK(a1.max_pct == 85u && a1.block_turbo == 1u, "sustained caps d1 at 85%");
    CHECK(a2.max_pct == 80u && a2.block_turbo == 1u, "sustained caps d2 at 80%");

    /* ContextualPowerMode (sel 9) is set during normal foreground use and must NOT cap CPU/turbo. */
    h.sustained_mode = 0u;
    h.contextual_lpm = 1u;
    a1 = fuxi_clpc_domain_advice(1, &h, 0, 0, 0);
    a2 = fuxi_clpc_domain_advice(2, &h, 0, 0, 0);
    CHECK(a1.max_pct == 100u && a1.block_turbo == 0u, "contextual power mode does not cap d1");
    CHECK(a2.max_pct == 100u && a2.block_turbo == 0u, "contextual power mode does not cap d2");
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

static void test_user_client_modes_and_game_mode(void)
{
    FuxiClpcUserState st;
    fuxi_clpc_user_init(&st);
    uint64_t out = 99u;
    const uint64_t aux0[4] = {0ull, 0ull, 0ull, 0ull};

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

    /* Mode 0 invalid; Mode 5 returns unsupported (-2), matching AppleT8150CLPC. */
    CHECK(fuxi_clpc_user_handle_mode(&st, 0ull, 0ull, &out) == -1, "mode 0 invalid");
    CHECK(fuxi_clpc_user_handle_mode(&st, FUXI_CLPC_MODE_UNSUPPORTED_5, 0ull, &out) == -2, "mode 5 unsupported");

    /* REAL Game Mode = sel 4 Mode 2 with per-client ownership and refcounting. */
    const int cA = fuxi_clpc_user_client_alloc(&st);
    const int cB = fuxi_clpc_user_client_alloc(&st);
    CHECK(cA >= 0 && cB >= 0 && cA != cB, "allocated two distinct client slots");

    CHECK(fuxi_clpc_user_handle_mode_ex(&st, cA, FUXI_CLPC_MODE_GAME_MODE, (1ull << 1), aux0, &out) == 0, "cA sets Mode 2 Game Mode");
    CHECK(out == 1ull && st.game_mode_count == 1u && st.modes[FUXI_CLPC_MODE_GAME_MODE] == 1u, "Game Mode active (refcount=1)");

    CHECK(fuxi_clpc_user_handle_mode_ex(&st, cB, FUXI_CLPC_MODE_GAME_MODE, (1ull << 1), aux0, &out) == 0, "cB sets Mode 2 Game Mode");
    CHECK(out == 1ull && st.game_mode_count == 2u, "Game Mode refcount=2");

    /* cA disables Game Mode -> cB keeps it alive (refcount=1). */
    CHECK(fuxi_clpc_user_handle_mode_ex(&st, cA, FUXI_CLPC_MODE_GAME_MODE, 0ull, aux0, &out) == 0, "cA clears Mode 2");
    CHECK(out == 1ull && st.game_mode_count == 1u, "cB retains Game Mode");

    /* cB closes abnormally -> releaseClientSlot clears Game Mode cleanly! */
    CHECK(fuxi_clpc_user_client_release(&st, cB) == 1, "cB close reports state change");
    CHECK(st.game_mode_count == 0u && st.modes[FUXI_CLPC_MODE_GAME_MODE] == 0u, "cB close releases Game Mode");

    /* Mode 2 with scIn[2]=1 clears CPU game mode (val & ~scIn[2]) while keeping requested/GPU
     * game mode (val & 1) active for AGXAccelerator and 1-bit GET/SET output (V57AP 0x097f49a4/0x097f4a28). */
    const uint64_t aux_mask[4] = {1ull, 0ull, 0ull, 0ull};
    CHECK(fuxi_clpc_user_handle_mode_ex(&st, cA, FUXI_CLPC_MODE_GAME_MODE, (1ull << 1), aux_mask, &out) == 0, "Mode 2 masked");
    CHECK(out == 1ull && st.game_mode_count == 0u && st.modes[FUXI_CLPC_MODE_GAME_MODE] == 0u && st.game_mode_requested == 1u,
          "Mode 2 scIn[2]=1 clears CPU count while keeping GPU/requested=1 and 1-bit out=1");
    CHECK(fuxi_clpc_user_handle_mode_ex(&st, cA, FUXI_CLPC_MODE_GAME_MODE, 1ull, aux0, &out) == 0 && out == 1ull,
          "Mode 2 GET returns requested/GPU bit (1)");
    CHECK(fuxi_clpc_user_client_release(&st, cA) == 1, "cA close clears requested flag");
    CHECK(st.game_mode_requested == 0u && st.game_mode_count == 0u, "requested cleared on release");
    CHECK(fuxi_clpc_user_handle_mode_ex(&st, -1, FUXI_CLPC_MODE_GAME_MODE, 1ull, aux0, &out) == 0 && out == 0ull,
          "Mode 2 GET returns 0 after release");

    /* Mode 3 (Sustained Execution Mode): scIn[2]&1 selects dev opt-in (1) vs auto (2),
     * while sel 4 scalar output is 1-bit masked (state != 0 ? 1 : 0, V57AP 0x097f4ab8 & 0x097e2a80). */
    CHECK(fuxi_clpc_user_handle_mode_ex(&st, -1, FUXI_CLPC_MODE_SUSTAINED, (1ull << 1), aux0, &out) == 0, "Mode 3 dev opt-in");
    CHECK(out == 1ull && st.modes[FUXI_CLPC_MODE_SUSTAINED] == 1u, "Mode 3 state=1, out=1");
    const uint64_t aux_auto[4] = {1ull, 0ull, 0ull, 0ull};
    CHECK(fuxi_clpc_user_handle_mode_ex(&st, -1, FUXI_CLPC_MODE_SUSTAINED, (1ull << 1), aux_auto, &out) == 0, "Mode 3 auto");
    CHECK(out == 1ull && st.modes[FUXI_CLPC_MODE_SUSTAINED] == 2u, "Mode 3 state=2, 1-bit out=1");
    CHECK(fuxi_clpc_user_handle_mode_ex(&st, -1, FUXI_CLPC_MODE_SUSTAINED, 1ull, aux0, &out) == 0 && out == 1ull, "Mode 3 get returns 1-bit 1");
    CHECK(fuxi_clpc_user_handle_mode_ex(&st, -1, FUXI_CLPC_MODE_SUSTAINED, 0ull, aux0, &out) == 0 && out == 0ull, "Mode 3 off");

    /* Mode 7 (DPS): enabling accepts ONLY {1, 2, 4, 8, 16} (rejects 0, 3, 5, 32 with -1 -> 0xe00002c2). */
    static const uint64_t kMode7Good[5] = {1ull, 2ull, 4ull, 8ull, 16ull};
    static const uint64_t kMode7Bad[4] = {0ull, 3ull, 5ull, 32ull};
    for (unsigned i = 0u; i < 4u; ++i) {
        const uint64_t aux_bad[4] = {kMode7Bad[i], 0ull, 0ull, 0ull};
        CHECK(fuxi_clpc_user_handle_mode_ex(&st, -1, FUXI_CLPC_MODE_7, (1ull << 1), aux_bad, &out) == -1,
              "Mode 7 rejects invalid scIn[2] (0/3/5/32)");
    }
    for (unsigned i = 0u; i < 5u; ++i) {
        const uint64_t aux_ok[4] = {kMode7Good[i], 0ull, 0ull, 0ull};
        CHECK(fuxi_clpc_user_handle_mode_ex(&st, -1, FUXI_CLPC_MODE_7, (1ull << 1), aux_ok, &out) == 0 &&
              out == 1ull && st.mode7_arg == kMode7Good[i],
              "Mode 7 accepts {1,2,4,8,16} with 1-bit out=1");
    }
    const uint64_t aux_m7_bad[4] = {3ull, 0ull, 0ull, 0ull};
    CHECK(fuxi_clpc_user_handle_mode_ex(&st, -1, FUXI_CLPC_MODE_7, 0ull, aux_m7_bad, &out) == 0 &&
          out == 0ull && st.modes[FUXI_CLPC_MODE_7] == 0u && st.mode7_arg == 0ull, "Mode 7 off");

    /* Mode 10 & Mode 11: store scIn[2] directly (NOT flags>>1), and return 1-bit output (val != 0 ? 1 : 0). */
    const uint64_t aux_m10[4] = {3ull, 0ull, 0ull, 0ull};
    const uint64_t aux_m11[4] = {0x1234ull, 0ull, 0ull, 0ull};
    CHECK(fuxi_clpc_user_handle_mode_ex(&st, -1, FUXI_CLPC_MODE_LPM_SUBTIER, 0ull, aux_m10, &out) == 0, "Mode 10 set via scIn[2]=3");
    CHECK(out == 1ull && st.mode10_val == 3ull, "Mode 10 stored scIn[2]=3 with 1-bit out=1");
    CHECK(fuxi_clpc_user_handle_mode_ex(&st, -1, FUXI_CLPC_MODE_LPM_SUBTIER, 1ull, aux0, &out) == 0 && out == 1ull, "Mode 10 get returns 1-bit 1");
    CHECK(fuxi_clpc_user_handle_mode_ex(&st, -1, FUXI_CLPC_MODE_LPM_SUBTIER, 0ull, aux0, &out) == 0 && out == 0ull && st.mode10_val == 0ull, "Mode 10 clear returns 0");

    CHECK(fuxi_clpc_user_handle_mode_ex(&st, -1, FUXI_CLPC_MODE_11, 0ull, aux_m11, &out) == 0, "Mode 11 set via scIn[2]=0x1234");
    CHECK(out == 1ull && st.mode11_val == 0x1234ull, "Mode 11 stored scIn[2]=0x1234 with 1-bit out=1");
    CHECK(fuxi_clpc_user_handle_mode_ex(&st, -1, FUXI_CLPC_MODE_11, 1ull, aux0, &out) == 0 && out == 1ull, "Mode 11 get returns 1-bit 1");
    CHECK(fuxi_clpc_user_handle_mode_ex(&st, -1, FUXI_CLPC_MODE_11, 0ull, aux0, &out) == 0 && out == 0ull && st.mode11_val == 0ull, "Mode 11 clear returns 0");

    /* sel 9 ContextualPowerMode. */
    CHECK(fuxi_clpc_user_handle_contextual(&st, 1ull, (1ull << 1), &out) == 0 && out == 1ull, "contextual on");
    CHECK(fuxi_clpc_user_handle_contextual(&st, 2ull, 0ull, &out) == -2, "contextual mode != 1 unsupported");

    /* Client slot exhaustion returns -1 cleanly without touching standalone_* fields, and release frees slots. */
    FuxiClpcUserState fullSt;
    fuxi_clpc_user_init(&fullSt);
    int slots[FUXI_CLPC_MAX_CLIENTS];
    for (unsigned i = 0u; i < FUXI_CLPC_MAX_CLIENTS; ++i) {
        slots[i] = fuxi_clpc_user_client_alloc(&fullSt);
        CHECK(slots[i] == (int)i, "alloc fills all client slots");
    }
    CHECK(fuxi_clpc_user_client_alloc(&fullSt) == -1, "alloc returns -1 when table full");
    CHECK(fuxi_clpc_user_handle_mode_ex(&fullSt, slots[0], FUXI_CLPC_MODE_GAME_MODE, (1ull << 1), aux0, &out) == 0,
          "slot 0 claims Game Mode");
    CHECK(fullSt.standalone_game_mode == 0u && fullSt.game_mode_count == 1u, "standalone_game_mode untouched");
    CHECK(fuxi_clpc_user_client_release(&fullSt, slots[0]) == 1, "releasing slot 0 clears Game Mode");
    CHECK(fullSt.game_mode_count == 0u && fuxi_clpc_user_client_alloc(&fullSt) == 0, "freed slot 0 reused");
}

static void test_power_budget_and_set_properties(void)
{
    FuxiClpcUserState st;
    fuxi_clpc_user_init(&st);

    const int cTherm = fuxi_clpc_user_client_alloc(&st);
    const int cPower = fuxi_clpc_user_client_alloc(&st);
    CHECK(cTherm >= 0 && cPower >= 0, "allocated budget clients");

    /* Exact V57AP sel 2 routing: type 5 -> CPU budget, type 9 -> GPU budget; applies ONLY when
     * scIn[2] == 2, and silently returns success (0) without mutating budgets for other scIn[2]. */
    CHECK(fuxi_clpc_user_handle_power_budget(&st, cTherm, 0, 3500ull, FUXI_CLPC_BUDGET_SEL2_TYPE_CPU, 0ull) == 0,
          "sel 2 scIn[2]=0 silently succeeds");
    CHECK(fuxi_clpc_user_handle_power_budget(&st, cTherm, 0, 3500ull, FUXI_CLPC_BUDGET_SEL2_TYPE_GPU, 1ull) == 0,
          "sel 2 scIn[2]=1 silently succeeds");
    CHECK(fuxi_clpc_user_handle_power_budget(&st, cTherm, 0, 3500ull, FUXI_CLPC_BUDGET_SEL2_TYPE_GPU, 3ull) == 0,
          "sel 2 scIn[2]=3 silently succeeds");
    CHECK(st.active_cpu_budget_mw == 0u && st.active_gpu_budget_mw == 0u && st.active_pkg_budget_mw == 0u,
          "sel 2 with scIn[2]!=2 does NOT apply budgets");

    /* sel 2 type 5 with scIn[2]==2 routes to CPU budget (never enables Game Mode!). */
    CHECK(fuxi_clpc_user_handle_power_budget(&st, cTherm, 0, 3500ull, FUXI_CLPC_BUDGET_SEL2_TYPE_CPU, FUXI_CLPC_BUDGET_SEL2_APPLY) == 0,
          "sel 2 type 5 scIn[2]=2 sets 3500 mW CPU budget");
    CHECK(st.game_mode_count == 0u && st.modes[FUXI_CLPC_MODE_GAME_MODE] == 0u,
          "sel 2 NEVER enables Game Mode");
    CHECK(st.active_cpu_budget_mw == 3500u && st.active_gpu_budget_mw == 0u && st.active_pkg_budget_mw == 0u,
          "sel 2 type 5 sets CPU budget only (3500 mW)");
    uint8_t block_turbo = 0u;
    CHECK(fuxi_clpc_power_budget_cpu_cap_pct(1, st.active_cpu_budget_mw, &block_turbo) == 70u && block_turbo == 1u,
          "3500 mW caps Gold at 70% and blocks turbo");

    /* sel 2 type 9 with scIn[2]==2 routes to GPU budget (matching sel 8 type 5). */
    CHECK(fuxi_clpc_user_handle_power_budget(&st, cTherm, 0, 2100ull, FUXI_CLPC_BUDGET_SEL2_TYPE_GPU, FUXI_CLPC_BUDGET_SEL2_APPLY) == 0,
          "sel 2 type 9 scIn[2]=2 sets 2100 mW GPU budget");
    CHECK(st.active_cpu_budget_mw == 3500u && st.active_gpu_budget_mw == 2100u,
          "sel 2 type 9 sets GPU budget (2100 mW) alongside CPU budget (3500 mW)");
    CHECK(fuxi_clpc_power_budget_gpu_max_level(st.active_gpu_budget_mw) == 5u,
          "2100 mW GPU budget caps Adreno 740 to L5 (475 MHz)");

    /* Second client sets tighter CPU budget via sel 8 type 4 (2000 mW) -> strictest min wins. */
    CHECK(fuxi_clpc_user_handle_power_budget(&st, cPower, 1, 2000ull, FUXI_CLPC_BUDGET_TYPE_CPU, 0ull) == 0,
          "sel 8 type 4 sets 2000 mW CPU budget");
    CHECK(st.active_cpu_budget_mw == 2000u && st.active_gpu_budget_mw == 2100u,
          "strictest CPU budget wins while GPU stays at 2100 mW");
    CHECK(fuxi_clpc_power_budget_cpu_cap_pct(2, st.active_cpu_budget_mw, &block_turbo) == 50u,
          "2000 mW caps Prime at 50%");

    /* sel 8 type 12 returns -2 (kIOReturnUnsupported), matching V57AP 0x097ebcc4. */
    CHECK(fuxi_clpc_user_handle_power_budget(&st, cPower, 1, 2000ull, FUXI_CLPC_BUDGET_TYPE_UNSUP_12, 0ull) == -2,
          "sel 8 type 12 returns unsupported");
    /* Validation checks: sel 2 rejects type 4; sel 8 rejects type 9; upper-32-bit bits rejected. */
    CHECK(fuxi_clpc_user_handle_power_budget(&st, cTherm, 0, 3500ull, FUXI_CLPC_BUDGET_TYPE_CPU, FUXI_CLPC_BUDGET_SEL2_APPLY) == -1,
          "sel 2 rejects type 4");
    CHECK(fuxi_clpc_user_handle_power_budget(&st, cPower, 1, 3500ull, FUXI_CLPC_BUDGET_SEL2_TYPE_GPU, 0ull) == -1,
          "sel 8 rejects type 9");
    CHECK(fuxi_clpc_user_handle_power_budget(&st, cPower, 1, (1ull << 33), FUXI_CLPC_BUDGET_TYPE_CPU, 0ull) == -1,
          "upper 32-bit overflow rejected");

    /* sel 8 with 0 mW clears cPower's CPU cap -> falls back to cTherm's 3500 mW. */
    CHECK(fuxi_clpc_user_handle_power_budget(&st, cPower, 1, 0ull, FUXI_CLPC_BUDGET_TYPE_CPU, 0ull) == 0,
          "sel 8 clears cPower CPU budget");
    CHECK(st.active_cpu_budget_mw == 3500u, "CPU budget relaxes to cTherm 3500 mW");

    /* sel 8(0, type=4) clears cTherm's CPU budget and sel 8(0, type=5) clears cTherm's GPU budget. */
    CHECK(fuxi_clpc_user_handle_power_budget(&st, cTherm, 1, 0ull, FUXI_CLPC_BUDGET_TYPE_CPU, 0ull) == 0,
          "sel 8(0, type=4) clears cTherm CPU budget");
    CHECK(fuxi_clpc_user_handle_power_budget(&st, cTherm, 1, 0ull, FUXI_CLPC_BUDGET_TYPE_GPU, 0ull) == 0,
          "sel 8(0, type=5) clears cTherm GPU budget");
    CHECK(st.active_cpu_budget_mw == 0u && st.active_gpu_budget_mw == 0u && st.active_pkg_budget_mw == 0u,
          "all budgets cleared");
    CHECK(fuxi_clpc_power_budget_gpu_max_level(0u) == 8u, "uncapped GPU max level is L8");

    /* Client close releases active budgets automatically. */
    CHECK(fuxi_clpc_user_handle_power_budget(&st, cTherm, 0, 2500ull, FUXI_CLPC_BUDGET_SEL2_TYPE_GPU, FUXI_CLPC_BUDGET_SEL2_APPLY) == 0,
          "sel 2 sets 2500 mW GPU budget");
    CHECK(st.active_gpu_budget_mw == 2500u, "2500 mW GPU active before close");
    CHECK(fuxi_clpc_user_client_release(&st, cTherm) == 1, "cTherm close reports change");
    CHECK(st.active_pkg_budget_mw == 0u && st.active_cpu_budget_mw == 0u && st.active_gpu_budget_mw == 0u,
          "cTherm close clears budget cleanly");
    (void)fuxi_clpc_user_client_release(&st, cPower);

    /* AppleCLPC::setProperties package_target_1s & package_target_100ms. */
    CHECK(fuxi_clpc_user_set_package_target(&st, 0, 5000ull) == 0, "set package_target_1s = 5000 mW");
    CHECK(st.package_target_1s_mw == 5000u && st.active_pkg_budget_mw == 5000u && st.active_gpu_budget_mw == 3000u,
          "package_target_1s active");
    CHECK(fuxi_clpc_user_set_package_target(&st, 1, 2800ull) == 0, "set package_target_100ms = 2800 mW");
    CHECK(st.package_target_100ms_mw == 2800u && st.active_pkg_budget_mw == 2800u,
          "tighter package_target_100ms wins");
    CHECK(fuxi_clpc_user_set_package_target(&st, 1, 0xffffffffull) == 0, "unlimited sentinel clears 100ms target");
    CHECK(st.package_target_100ms_mw == 0u && st.active_pkg_budget_mw == 5000u,
          "clearing 100ms relaxes to 1s target");
    CHECK(fuxi_clpc_user_set_package_target(&st, 0, 0ull) == 0 && st.active_pkg_budget_mw == 0u,
          "0 clears 1s target");
    CHECK(fuxi_clpc_user_set_package_target(&st, 0, 500000ull) == -1,
          "out-of-range mW target rejected");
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
    test_selector_entitlement_matrix();
    test_work_interval_budget();
    test_domain_advice();
    test_sfi_policy();
    test_user_client_modes_and_game_mode();
    test_power_budget_and_set_properties();
    test_gpu_power_estimator();
    if (failures) {
        fprintf(stderr, "fuxi_clpc_host: %d failure(s)\n", failures);
        return 1;
    }
    printf("fuxi_clpc_host: all checks passed\n");
    return 0;
}
