/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Pure-C native Apple CLPC / XNU perfcontrol policy & state machine for Xiaomi 13 (fuxi, SM8550).
 *
 * Maps real iOS 27 V57AP (iPhone 17) resource-scheduling signals onto SM8550 hardware:
 *   1. XNU sched_perfcontrol callouts (csw, state_update, work_interval_notify, thread_group_*)
 *      -> per-SM8550-domain QoS urgency tier, per-domain scheduling latency, BG-only efficiency
 *         ceilings, and WorkInterval frame deadline headroom (no global max_runnable_latency).
 *   2. XNU Selective Forced Idle (SFI) targets driven by thermal pressure, Low Power Mode, and Game Mode.
 *   3. AppleCLPCUserClient 10-selector V57AP AppleT8150CLPC ABI:
 *      - Stock privilege matrix [2, 1, 3, 0, 3, 4, 6, 3, 3, 7] (0xfffffe00077a7a88)
 *      - sel 1: unrestricted ABI version (3)
 *      - sel 2 & sel 8: power/thermal budget targets in mW (capping CPU/GPU ceilings, never Game Mode!)
 *      - sel 4: system modes 1..11 forwarding scalarInput[2..5] (Mode 2 = true refcounted Game Mode,
 *               Mode 3 = Sustained dev/auto, Mode 7 allowlist, Mode 10/11 direct scIn[2])
 *      - sel 9: global ContextualPowerMode
 *      - AppleCLPC::setProperties: package_target_1s / package_target_100ms mW targets
 *   4. Adreno 740 SM8550 FilteredGPUPower mW EWMA estimator for thermalmonitord.
 *
 * Shared verbatim by FuxiClpc.cpp, CpuFreqProbe.cpp, GpuPowerProbe.cpp, and host ASan+UBSan tests
 * (package/tests/fuxi_clpc_host.c). Performs zero MMIO or kernel locking. */
#ifndef FUXI_CLPC_CORE_H
#define FUXI_CLPC_CORE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Exact XNU 12377 perfcontrol_class_t values (osfmk/kern/kern_types.h). */
enum {
    FUXI_PCL_IDLE           = 1u,
    FUXI_PCL_KERNEL         = 2u,
    FUXI_PCL_REALTIME       = 3u,
    FUXI_PCL_BACKGROUND     = 4u,
    FUXI_PCL_UTILITY        = 5u,
    FUXI_PCL_NONUI          = 6u,
    FUXI_PCL_UI             = 7u,
    FUXI_PCL_ABOVEUI        = 8u,
    FUXI_PCL_USER_INITIATED = 9u,
    FUXI_PCL_MAX            = 10u,
};

/* Collapsed urgency tier for per-domain OPP arbitration. */
enum {
    FUXI_CLPC_TIER_IDLE        = 0u,
    FUXI_CLPC_TIER_BG          = 1u, /* BACKGROUND, UTILITY */
    FUXI_CLPC_TIER_NORMAL      = 2u, /* NONUI, KERNEL */
    FUXI_CLPC_TIER_INTERACTIVE = 3u, /* USER_INITIATED, UI, ABOVEUI, REALTIME */
    FUXI_CLPC_INIT_TIER        = FUXI_CLPC_TIER_IDLE,
};

/* Exact XNU 12377 WORK_INTERVAL_TYPE_* values (bsd/sys/work_interval.h). */
enum {
    FUXI_WI_TYPE_MASK            = 0xF0000000u,
    FUXI_WI_TYPE_DEFAULT         = 0x0u << 28,
    FUXI_WI_TYPE_COREAUDIO       = 0x1u << 28,
    FUXI_WI_TYPE_CA_RENDER       = 0x2u << 28, /* COREANIMATION / CA_RENDER_SERVER */
    FUXI_WI_TYPE_CA_CLIENT       = 0x3u << 28,
    FUXI_WI_TYPE_HID_DELIVERY    = 0x4u << 28,
    FUXI_WI_TYPE_COREMEDIA       = 0x5u << 28,
    FUXI_WI_TYPE_ARKIT           = 0x6u << 28,
    FUXI_WI_TYPE_FRAME_COMP      = 0x7u << 28,
};

/* Exact V57AP AppleT8150CLPC 10-selector privilege codes (0xfffffe00077a7a88 -> 0xfffffe00097e25f8). */
enum {
    FUXI_CLPC_SELECTORS         = 10u,
    FUXI_CLPC_PRIV_DENY         = 0u, /* sel 3: always denied (kIOReturnNotPrivileged) */
    FUXI_CLPC_PRIV_OPEN         = 1u, /* sel 1: unrestricted (getVersion -> 3) */
    FUXI_CLPC_PRIV_ROOT_ANALYS  = 2u, /* sel 0: root && com.apple.private.clpc.analysis */
    FUXI_CLPC_PRIV_ROOT_POLICY  = 3u, /* sel 2, 4, 7, 8: root && com.apple.private.clpc.policy */
    FUXI_CLPC_PRIV_REPORTING    = 4u, /* sel 5: com.apple.private.clpc.reporting */
    FUXI_CLPC_PRIV_ROOT_SEEDING = 6u, /* sel 6: root && com.apple.private.clpc.seeding */
    FUXI_CLPC_PRIV_POLICY       = 7u, /* sel 9: com.apple.private.clpc.policy */
};

/* Exact V57AP AppleT8150CLPC AppleCLPCUserClient mode IDs (sel 4: 1..11) and power budget types (sel 2/8). */
enum {
    FUXI_CLPC_PROP_VERSION         = 2u,  /* AppleCLPC "#clpc-version" IORegistry property (V57AP) */
    FUXI_CLPC_ABI_VERSION          = 3u,  /* AppleCLPCUserClient sel 1 getVersion() (V57AP) */
    FUXI_CLPC_MODE_MIN             = 1u,
    FUXI_CLPC_MODE_LOW_POWER       = 1u,  /* Low Power Mode */
    FUXI_CLPC_MODE_GAME_MODE       = 2u,  /* System Game Mode (V57AP 0x097f49a4) */
    FUXI_CLPC_MODE_SUSTAINED       = 3u,  /* Sustained Execution Mode: scIn[2]&1 ? auto(2) : dev(1) */
    FUXI_CLPC_MODE_HIGH_POWER      = 4u,  /* HiP Mode */
    FUXI_CLPC_MODE_UNSUPPORTED_5   = 5u,  /* Always kIOReturnUnsupported */
    FUXI_CLPC_MODE_TASKING         = 6u,  /* Tasking Mode */
    FUXI_CLPC_MODE_7               = 7u,  /* Dynamic Power Scaling (DPS): validated scIn[2] in {1,2,4,8,16} */
    FUXI_CLPC_MODE_8               = 8u,
    FUXI_CLPC_MODE_ASSISTANT       = 9u,  /* Assistant Mode */
    FUXI_CLPC_MODE_LPM_SUBTIER     = 10u, /* Direct 64-bit value from scIn[2] (LPM budget sub-tier) */
    FUXI_CLPC_MODE_11              = 11u, /* Direct 64-bit value from scIn[2] */
    FUXI_CLPC_MODE_MAX             = 11u,

    FUXI_CLPC_BUDGET_TYPE_CPU      = 4u,  /* sel 8: CPU/SoC mW budget */
    FUXI_CLPC_BUDGET_TYPE_GPU      = 5u,  /* sel 8: GPU mW budget */
    FUXI_CLPC_BUDGET_SEL2_TYPE_CPU = 5u,  /* sel 2: CPU/SoC mW budget (routes to CPU like sel 8 type 4) */
    FUXI_CLPC_BUDGET_SEL2_TYPE_GPU = 9u,  /* sel 2: GPU mW budget (routes to GPU like sel 8 type 5) */
    FUXI_CLPC_BUDGET_TYPE_UNSUP_12 = 12u, /* sel 8: returns kIOReturnUnsupported */
    FUXI_CLPC_BUDGET_SEL2_APPLY    = 2u,  /* sel 2: only scIn[2] == 2 applies; other scIn[2] succeed silently */
    FUXI_CLPC_BUDGET_MAX_MW        = 100000u, /* 100 W upper bound for explicit mW targets */
    FUXI_CLPC_BUDGET_UNLIMITED_MW  = 0xffffffffu,

    FUXI_CLPC_MAX_CLIENTS          = 64u,

    FUXI_CLPC_PM_AUTO              = 0u,
    FUXI_CLPC_PM_LOW_POWER         = 1u,
    FUXI_CLPC_PM_HIGH_POWER        = 2u,
};

enum {
    FUXI_CLPC_CPUS    = 8u,
    FUXI_CLPC_DOMAINS = 3u,
};

/* Cached entitlement & privilege flags for an AppleCLPCUserClient instance. */
typedef struct {
    uint8_t has_root;
    uint8_t has_analysis;
    uint8_t has_policy;
    uint8_t has_reporting;
    uint8_t has_seeding;
} FuxiClpcClientPrivs;

static inline uint8_t fuxi_clpc_selector_priv_code(uint32_t selector)
{
    static const uint8_t kEntitlements[FUXI_CLPC_SELECTORS] = {
        FUXI_CLPC_PRIV_ROOT_ANALYS,  /* 0: 2 (root && analysis) */
        FUXI_CLPC_PRIV_OPEN,         /* 1: 1 (unrestricted) */
        FUXI_CLPC_PRIV_ROOT_POLICY,  /* 2: 3 (root && policy) */
        FUXI_CLPC_PRIV_DENY,         /* 3: 0 (always denied) */
        FUXI_CLPC_PRIV_ROOT_POLICY,  /* 4: 3 (root && policy) */
        FUXI_CLPC_PRIV_REPORTING,    /* 5: 4 (reporting) */
        FUXI_CLPC_PRIV_ROOT_SEEDING, /* 6: 6 (root && seeding) */
        FUXI_CLPC_PRIV_ROOT_POLICY,  /* 7: 3 (root && policy) */
        FUXI_CLPC_PRIV_ROOT_POLICY,  /* 8: 3 (root && policy) */
        FUXI_CLPC_PRIV_POLICY,       /* 9: 7 (policy) */
    };
    if (selector >= FUXI_CLPC_SELECTORS) return FUXI_CLPC_PRIV_DENY;
    return kEntitlements[selector];
}

/* Evaluate stock V57AP AppleCLPCUserClient privilege check. Returns 1 if allowed, 0 if denied. */
static inline int fuxi_clpc_selector_allowed(uint32_t selector, const FuxiClpcClientPrivs *p)
{
    if (selector >= FUXI_CLPC_SELECTORS) return 0;
    const uint8_t code = fuxi_clpc_selector_priv_code(selector);
    if (code == FUXI_CLPC_PRIV_OPEN) return 1;
    if (!p) return 0;
    switch (code) {
    case FUXI_CLPC_PRIV_DENY:
        return 0;
    case FUXI_CLPC_PRIV_ROOT_ANALYS:
        return (p->has_root && p->has_analysis) ? 1 : 0;
    case FUXI_CLPC_PRIV_ROOT_POLICY:
        return (p->has_root && p->has_policy) ? 1 : 0;
    case FUXI_CLPC_PRIV_REPORTING:
        return p->has_reporting ? 1 : 0;
    case FUXI_CLPC_PRIV_ROOT_SEEDING:
        return (p->has_root && p->has_seeding) ? 1 : 0;
    case FUXI_CLPC_PRIV_POLICY:
        return p->has_policy ? 1 : 0;
    default:
        return 0;
    }
}

static inline unsigned fuxi_clpc_cpu_to_domain(uint32_t cpu_id)
{
    if (cpu_id < 3u) return 0u; /* A510 E-cluster */
    if (cpu_id < 7u) return 1u; /* A715+A710 Gold */
    return 2u;                  /* Cortex-X3 Prime */
}

static inline uint32_t fuxi_clpc_class_to_tier(uint32_t perfctl_class)
{
    switch (perfctl_class) {
    case FUXI_PCL_IDLE:
        return FUXI_CLPC_TIER_IDLE;
    case FUXI_PCL_BACKGROUND:
    case FUXI_PCL_UTILITY:
        return FUXI_CLPC_TIER_BG;
    case FUXI_PCL_NONUI:
    case FUXI_PCL_KERNEL:
        return FUXI_CLPC_TIER_NORMAL;
    case FUXI_PCL_REALTIME:
    case FUXI_PCL_UI:
    case FUXI_PCL_ABOVEUI:
    case FUXI_PCL_USER_INITIATED:
        return FUXI_CLPC_TIER_INTERACTIVE;
    default:
        return FUXI_CLPC_TIER_NORMAL;
    }
}

static inline int fuxi_clpc_wi_is_render(uint32_t create_flags)
{
    const uint32_t t = create_flags & FUXI_WI_TYPE_MASK;
    return (t == FUXI_WI_TYPE_CA_RENDER ||
            t == FUXI_WI_TYPE_CA_CLIENT ||
            t == FUXI_WI_TYPE_HID_DELIVERY ||
            t == FUXI_WI_TYPE_ARKIT ||
            t == FUXI_WI_TYPE_FRAME_COMP) ? 1 : 0;
}

static inline int fuxi_clpc_wi_is_audio(uint32_t create_flags)
{
    return ((create_flags & FUXI_WI_TYPE_MASK) == FUXI_WI_TYPE_COREAUDIO) ? 1 : 0;
}

/* Compute WorkInterval budget utilization in permille (0..2000); sets *missed = 1 if finish > deadline. */
static inline uint32_t fuxi_clpc_wi_budget_pm(
    uint64_t start,
    uint64_t finish,
    uint64_t deadline,
    int *missed)
{
    if (missed) *missed = 0;
    if (deadline <= start || finish <= start) return 0u;
    if (finish > deadline && missed) *missed = 1;
    const uint64_t budget = deadline - start;
    const uint64_t spent = finish - start;
    if (spent >= budget * 2ull) return 2000u;
    return (uint32_t)((spent * 1000ull) / budget);
}

/* Convert an active CPU/SoC power budget (mW, 0 = uncapped) into a per-domain non-turbo % ceiling. */
static inline uint8_t fuxi_clpc_power_budget_cpu_cap_pct(
    unsigned domain,
    uint32_t budget_mw,
    uint8_t *block_turbo_out)
{
    if (block_turbo_out) *block_turbo_out = 0u;
    if (domain >= FUXI_CLPC_DOMAINS || budget_mw == 0u || budget_mw >= 8000u) return 100u;
    if (block_turbo_out) *block_turbo_out = 1u;
    if (budget_mw >= 6000u) {
        static const uint8_t kCap[FUXI_CLPC_DOMAINS] = {100u, 90u, 85u};
        return kCap[domain];
    }
    if (budget_mw >= 4500u) {
        static const uint8_t kCap[FUXI_CLPC_DOMAINS] = {90u, 80u, 75u};
        return kCap[domain];
    }
    if (budget_mw >= 3000u) {
        static const uint8_t kCap[FUXI_CLPC_DOMAINS] = {80u, 70u, 60u};
        return kCap[domain];
    }
    if (budget_mw >= 1800u) {
        static const uint8_t kCap[FUXI_CLPC_DOMAINS] = {70u, 60u, 50u};
        return kCap[domain];
    }
    {
        static const uint8_t kCap[FUXI_CLPC_DOMAINS] = {60u, 50u, 45u};
        return kCap[domain];
    }
}

/* Dynamic Power Scaling (sel 4 Mode 7) per-domain non-turbo % ceiling (power/frequency cap, never a floor lift). */
static inline uint8_t fuxi_clpc_dps_cpu_cap_pct(unsigned domain)
{
    static const uint8_t kDpsCap[FUXI_CLPC_DOMAINS] = {90u, 80u, 75u};
    if (domain >= FUXI_CLPC_DOMAINS) return 100u;
    return kDpsCap[domain];
}

/* Convert an active GPU power budget (mW, 0 = uncapped) into an Adreno 740 OPP ceiling (1..8). */
static inline uint8_t fuxi_clpc_power_budget_gpu_max_level(uint32_t gpu_budget_mw)
{
    static const uint16_t kOppMaxMw[9] = {0u, 320u, 520u, 740u, 1050u, 1600u, 2400u, 3350u, 4500u};
    if (gpu_budget_mw == 0u || gpu_budget_mw >= kOppMaxMw[8]) return 8u;
    uint8_t best = 1u;
    for (uint8_t l = 2u; l <= 8u; ++l) {
        if (gpu_budget_mw >= kOppMaxMw[l]) best = l;
    }
    return best;
}

/* Per-window CLPC governor snapshot exported atomically from FuxiClpc.cpp to CpuFreqProbe.cpp. */
typedef struct {
    uint8_t active;                      /* 1 once sched_perfcontrol_register_callbacks succeeded */
    uint8_t bg_cap_enabled;              /* boot-arg clpc-bg-cap (default 1) */
    uint8_t wi_enabled;                  /* boot-arg clpc-wi (default 1) */
    uint8_t game_mode;                   /* 1 when sel 4 Mode 2 Game Mode is active */
    uint8_t dps_active;                  /* 1 when Mode 7 is active */
    uint8_t sustained_mode;              /* 1 when Sustained Execution Mode (sel 4 Mode 3) active */
    uint8_t contextual_lpm;              /* 1 when ContextualPowerMode (sel 9) active */
    uint8_t render_wi_active;            /* 1 when a render/UI WorkInterval notified within 120 ms */
    uint8_t audio_wi_active;             /* 1 when a CoreAudio WorkInterval notified within 120 ms */
    uint8_t dom_tier[FUXI_CLPC_DOMAINS]; /* max urgency tier seen on each domain in this window */
    uint32_t wi_util_pm;                 /* max render WI budget utilization in this window (0..2000) */
    uint32_t wi_overruns;                /* render WI deadline misses in this window */
    uint32_t audio_overruns;             /* CoreAudio WI deadline misses in this window */
    uint32_t normal_lat_us;              /* max P/Prime NORMAL scheduling latency (us) */
    uint32_t rt_lat_us;                  /* max P/Prime REALTIME scheduling latency (us) */
    uint8_t dom_lat_valid;               /* 1 when per-domain csw latency arrays are populated */
    uint32_t dom_normal_lat_us[FUXI_CLPC_DOMAINS]; /* per-domain NORMAL csw latency (us) */
    uint32_t dom_rt_lat_us[FUXI_CLPC_DOMAINS];     /* per-domain REALTIME csw latency (us) */
    uint32_t cpu_budget_mw;              /* effective CPU/SoC power budget cap (mW, 0 = uncapped) */
    uint32_t gpu_budget_mw;              /* effective GPU power budget cap (mW, 0 = uncapped) */
    uint32_t pkg_budget_mw;              /* effective whole-package budget cap (mW, 0 = uncapped) */
} FuxiClpcWindowHint;

/* Output advice for one SM8550 CPU frequency domain. */
typedef struct {
    uint8_t max_pct;      /* Efficiency/budget ceiling (% of non-turbo max): 100 = uncapped */
    uint8_t min_pct;      /* Deadline/latency floor (% of effMax): 0 = no lift */
    uint8_t block_turbo;  /* 1 = block turbo OPP for BG-only / power-budgeted / sustained domain */
    uint8_t urgent_lift;  /* 1 = deadline miss / high latency requires immediate lift */
} FuxiClpcDomainAdvice;

/* Compute per-domain CPU frequency guidance from native XNU CLPC telemetry.
 * Strictly advisory and bounded so hardware thermal ceilings (ThermalPolicy.h) always take final precedence. */
static inline FuxiClpcDomainAdvice fuxi_clpc_domain_advice(
    unsigned domain,
    const FuxiClpcWindowHint *h,
    int boost,
    int panel_off,
    int active_gpu_load)
{
    FuxiClpcDomainAdvice out = {100u, 0u, 0u, 0u};
    if (!h || !h->active || domain >= FUXI_CLPC_DOMAINS) return out;

    const uint8_t tier = h->dom_tier[domain];

    /* 0. Active mW power/thermal budget (sel 2/8 or setProperties package_target_1s/100ms)
     *    and Dynamic Power Scaling (sel 4 Mode 7): strictly cap OPP ceiling and disable turbo. */
    uint8_t budget_no_turbo = 0u;
    const uint8_t budget_pct = fuxi_clpc_power_budget_cpu_cap_pct(domain, h->cpu_budget_mw, &budget_no_turbo);
    if (budget_pct < out.max_pct) out.max_pct = budget_pct;
    if (budget_no_turbo) out.block_turbo = 1u;
    if (h->dps_active) {
        const uint8_t dps_pct = fuxi_clpc_dps_cpu_cap_pct(domain);
        if (dps_pct < out.max_pct) out.max_pct = dps_pct;
        out.block_turbo = 1u;
    }

    /* 1. BG/Utility-only domain ceiling: prevent background indexing/sync daemons from slamming
     *    SM8550 A510/A715/X3 to max OPP when only BG/Utility work ran on that cluster.
     *    IDLE (0) MUST NOT match: an idle cluster (e.g. Prime X3 between frames) must remain
     *    uncapped for non-touch system animations rather than getting pinned at 45%. */
    if (h->bg_cap_enabled && tier == FUXI_CLPC_TIER_BG &&
        !boost && !h->game_mode && !active_gpu_load &&
        !(h->wi_enabled && h->render_wi_active && (h->wi_overruns > 0u || h->wi_util_pm >= 650u))) {
        static const uint8_t kBgCapPct[FUXI_CLPC_DOMAINS] = {65u, 55u, 45u};
        if (kBgCapPct[domain] < out.max_pct) out.max_pct = kBgCapPct[domain];
        out.block_turbo = 1u;
        return out;
    }

    if (panel_off) return out;

    /* 1b. Sustained Execution Mode (sel 4 Mode 3):
     *     trim P/Prime peaks and disable turbo to avoid thermal oscillation.
     *     NOTE: ContextualPowerMode (sel 9) is asserted routinely by ospredictiond /
     *     powerexperienced during normal active foreground use and must NOT act as
     *     quasi-LPM throttling; reserve throttling for real LPM (Mode 1), Sustained
     *     Mode (Mode 3), and explicit mW budgets (sel 2/8). */
    if (h->sustained_mode) {
        static const uint8_t kSustCap[FUXI_CLPC_DOMAINS] = {100u, 85u, 80u};
        if (kSustCap[domain] < out.max_pct) out.max_pct = kSustCap[domain];
        out.block_turbo = 1u;
    }

    /* 2. Native WorkInterval deadline feedback (real Apple CLPC closed-loop frame pacing):
     *    only lift OPP floors when real CoreAnimation / UIKit / Metal frames approach or miss
     *    their vsync deadline, rather than blindly boosting on light 1-2% compositor flips. */
    if (h->wi_enabled && h->render_wi_active) {
        if (h->wi_overruns > 0u || h->wi_util_pm >= 850u) {
            out.min_pct = (domain == 0u) ? 60u : 80u;
            out.urgent_lift = 1u;
        } else if (h->wi_util_pm >= 650u) {
            out.min_pct = (domain == 0u) ? 50u : 65u;
        }
    }

    /* 3. Audio RT deadline overrun protection: protect E/Gold headroom for IOAudio2 RT thread. */
    if (h->wi_enabled && h->audio_wi_active && h->audio_overruns > 0u && domain <= 1u) {
        if (out.min_pct < 65u) out.min_pct = 65u;
        out.urgent_lift = 1u;
    }

    /* 4. Per-domain scheduler latency pressure: lift P/Prime only from that domain's own csw
     *    latency (when dom_lat_valid == 1), never letting E-cluster congestion lift P/Prime. */
    if (domain > 0u && tier >= FUXI_CLPC_TIER_NORMAL) {
        const uint32_t norm_lat = h->dom_lat_valid ? h->dom_normal_lat_us[domain] : h->normal_lat_us;
        const uint32_t rt_lat = h->dom_lat_valid ? h->dom_rt_lat_us[domain] : h->rt_lat_us;
        if (rt_lat >= 1000u || norm_lat >= 4000u) {
            if (out.min_pct < 75u) out.min_pct = 75u;
            out.urgent_lift = 1u;
        }
    }

    /* 5. Game Mode active floor (from sel 4 Mode 2): keep P/Prime responsive. */
    if (h->game_mode && domain > 0u && tier >= FUXI_CLPC_TIER_NORMAL) {
        if (out.min_pct < 60u) out.min_pct = 60u;
    }

    /* Active power budget / sustained ceilings always bound lift floors. */
    if (out.min_pct > out.max_pct) out.min_pct = out.max_pct;

    return out;
}

/* Native XNU Selective Forced Idle (SFI) policy mapped from thermal pressure, LPM, and Game Mode. */
typedef struct {
    uint64_t window_us;
    uint64_t bg_offtime_us;
    uint64_t utility_offtime_us;
} FuxiClpcSfiPolicy;

static inline FuxiClpcSfiPolicy fuxi_clpc_compute_sfi(
    uint32_t thermal_level,
    int low_power_mode,
    int game_mode,
    int panel_off)
{
    FuxiClpcSfiPolicy p = {0ull, 0ull, 0ull};
    const uint64_t kWinUs = 20000ull; /* 20 ms SFI window (standard Apple CLPC cadence) */

    if (thermal_level >= 4u) {
        p.bg_offtime_us = 16000ull;      /* 80% off */
        p.utility_offtime_us = 12000ull; /* 60% off */
    } else if (thermal_level == 3u) {
        p.bg_offtime_us = 15000ull;      /* 75% off */
        p.utility_offtime_us = 8000ull;  /* 40% off */
    } else if (thermal_level == 2u) {
        p.bg_offtime_us = 12000ull;      /* 60% off */
        p.utility_offtime_us = 4000ull;  /* 20% off */
    } else if (thermal_level == 1u) {
        p.bg_offtime_us = 6000ull;       /* 30% off */
    }

    if (low_power_mode) {
        if (p.bg_offtime_us < 10000ull) p.bg_offtime_us = 10000ull;      /* >= 50% BG throttle */
        if (p.utility_offtime_us < 2000ull) p.utility_offtime_us = 2000ull;
    }

    /* iOS Game Mode (screen on): throttle background daemons via SFI so games stay smooth. */
    if (game_mode && !panel_off) {
        if (p.bg_offtime_us < 8000ull) p.bg_offtime_us = 8000ull;        /* >= 40% BG throttle */
    }

    if (p.bg_offtime_us > 0ull || p.utility_offtime_us > 0ull) {
        p.window_us = kWinUs;
    }
    return p;
}

/* Per-AppleCLPCUserClient ownership slot so clientClose() releases Game Mode and mW budgets cleanly. */
typedef struct {
    uint8_t in_use;
    uint8_t game_mode_claimed;
    uint8_t game_mode_requested;
    uint8_t reserved;
    uint32_t budget_cpu_mw;
    uint32_t budget_gpu_mw;
    uint32_t budget_pkg_mw;
} FuxiClpcClientSlot;

/* AppleCLPCUserClient mode & power-budget policy state (V57AP AppleT8150CLPC ABI). */
typedef struct {
    uint8_t modes[FUXI_CLPC_MODE_MAX + 1u]; /* 1-indexed modes 1..11 (sel 4) */
    uint8_t contextual_global;              /* sel 9 mode 1 */
    uint8_t standalone_game_mode;           /* direct Mode 2 claim when client_slot < 0 */
    uint8_t standalone_game_requested;
    uint8_t game_mode_requested;
    uint64_t mode7_arg;                     /* sel 4 Mode 7 validated scIn[2] */
    uint64_t mode10_val;                    /* sel 4 Mode 10 direct scIn[2] */
    uint64_t mode11_val;                    /* sel 4 Mode 11 direct scIn[2] */
    uint32_t game_mode_count;               /* active Mode 2 claimants */
    uint32_t package_target_1s_mw;          /* setProperties("package_target_1s"), 0 = unset */
    uint32_t package_target_100ms_mw;       /* setProperties("package_target_100ms"), 0 = unset */
    uint32_t standalone_cpu_budget_mw;      /* direct sel 2/8 when client_slot < 0 */
    uint32_t standalone_gpu_budget_mw;
    uint32_t standalone_pkg_budget_mw;
    uint32_t active_cpu_budget_mw;          /* strictest (min non-zero) CPU/SoC budget (mW) */
    uint32_t active_gpu_budget_mw;          /* strictest (min non-zero) GPU budget (mW) */
    uint32_t active_pkg_budget_mw;          /* strictest (min non-zero) package budget (mW) */
    FuxiClpcClientSlot clients[FUXI_CLPC_MAX_CLIENTS];
} FuxiClpcUserState;

static inline uint32_t fuxi_clpc_min_nonzero_u32(uint32_t a, uint32_t b)
{
    if (a == 0u) return b;
    if (b == 0u) return a;
    return a < b ? a : b;
}

static inline int fuxi_clpc_power_budget_mw_valid(uint64_t val)
{
    if (val == 0ull || val == (uint64_t)FUXI_CLPC_BUDGET_UNLIMITED_MW) return 1;
    return (val <= (uint64_t)FUXI_CLPC_BUDGET_MAX_MW) ? 1 : 0;
}

static inline uint32_t fuxi_clpc_normalize_budget_mw(uint64_t val)
{
    if (val == 0ull || val >= (uint64_t)FUXI_CLPC_BUDGET_UNLIMITED_MW) return 0u;
    return (uint32_t)val;
}

static inline void fuxi_clpc_user_init(FuxiClpcUserState *st)
{
    if (!st) return;
    for (unsigned i = 0u; i <= FUXI_CLPC_MODE_MAX; ++i) st->modes[i] = 0u;
    st->contextual_global = 0u;
    st->standalone_game_mode = 0u;
    st->standalone_game_requested = 0u;
    st->game_mode_requested = 0u;
    st->mode7_arg = 0ull;
    st->mode10_val = 0ull;
    st->mode11_val = 0ull;
    st->game_mode_count = 0u;
    st->package_target_1s_mw = 0u;
    st->package_target_100ms_mw = 0u;
    st->standalone_cpu_budget_mw = 0u;
    st->standalone_gpu_budget_mw = 0u;
    st->standalone_pkg_budget_mw = 0u;
    st->active_cpu_budget_mw = 0u;
    st->active_gpu_budget_mw = 0u;
    st->active_pkg_budget_mw = 0u;
    for (unsigned i = 0u; i < FUXI_CLPC_MAX_CLIENTS; ++i) {
        st->clients[i].in_use = 0u;
        st->clients[i].game_mode_claimed = 0u;
        st->clients[i].game_mode_requested = 0u;
        st->clients[i].reserved = 0u;
        st->clients[i].budget_cpu_mw = 0u;
        st->clients[i].budget_gpu_mw = 0u;
        st->clients[i].budget_pkg_mw = 0u;
    }
}

static inline void fuxi_clpc_user_recompute(FuxiClpcUserState *st)
{
    if (!st) return;
    uint32_t gm = st->standalone_game_mode ? 1u : 0u;
    uint8_t gm_req = st->standalone_game_requested ? 1u : 0u;
    uint32_t cpu_mw = st->standalone_cpu_budget_mw;
    uint32_t gpu_mw = st->standalone_gpu_budget_mw;
    uint32_t pkg_mw = st->standalone_pkg_budget_mw;
    pkg_mw = fuxi_clpc_min_nonzero_u32(pkg_mw, st->package_target_1s_mw);
    pkg_mw = fuxi_clpc_min_nonzero_u32(pkg_mw, st->package_target_100ms_mw);

    for (unsigned i = 0u; i < FUXI_CLPC_MAX_CLIENTS; ++i) {
        if (!st->clients[i].in_use) continue;
        if (st->clients[i].game_mode_claimed) ++gm;
        if (st->clients[i].game_mode_requested) gm_req = 1u;
        cpu_mw = fuxi_clpc_min_nonzero_u32(cpu_mw, st->clients[i].budget_cpu_mw);
        gpu_mw = fuxi_clpc_min_nonzero_u32(gpu_mw, st->clients[i].budget_gpu_mw);
        pkg_mw = fuxi_clpc_min_nonzero_u32(pkg_mw, st->clients[i].budget_pkg_mw);
    }

    st->active_pkg_budget_mw = pkg_mw;
    st->active_cpu_budget_mw = fuxi_clpc_min_nonzero_u32(cpu_mw, pkg_mw);
    if (pkg_mw > 0u) {
        uint32_t pkg_gpu_mw = (pkg_mw * 60u) / 100u;
        if (pkg_gpu_mw == 0u) pkg_gpu_mw = 1u;
        st->active_gpu_budget_mw = fuxi_clpc_min_nonzero_u32(gpu_mw, pkg_gpu_mw);
    } else {
        st->active_gpu_budget_mw = gpu_mw;
    }

    st->game_mode_count = gm;
    st->game_mode_requested = gm_req;
    st->modes[FUXI_CLPC_MODE_GAME_MODE] = (gm > 0u) ? 1u : 0u;
}

/* Allocate a client tracking slot (0..FUXI_CLPC_MAX_CLIENTS-1), or -1 if full. */
static inline int fuxi_clpc_user_client_alloc(FuxiClpcUserState *st)
{
    if (!st) return -1;
    for (unsigned i = 0u; i < FUXI_CLPC_MAX_CLIENTS; ++i) {
        if (!st->clients[i].in_use) {
            st->clients[i].in_use = 1u;
            st->clients[i].game_mode_claimed = 0u;
            st->clients[i].game_mode_requested = 0u;
            st->clients[i].reserved = 0u;
            st->clients[i].budget_cpu_mw = 0u;
            st->clients[i].budget_gpu_mw = 0u;
            st->clients[i].budget_pkg_mw = 0u;
            return (int)i;
        }
    }
    return -1;
}

/* Release a client slot on clientClose()/stop(), clearing its Game Mode claim and power budgets.
 * Returns 1 if effective state changed, 0 otherwise. */
static inline int fuxi_clpc_user_client_release(FuxiClpcUserState *st, int client_slot)
{
    if (!st || client_slot < 0 || (unsigned)client_slot >= FUXI_CLPC_MAX_CLIENTS) return 0;
    FuxiClpcClientSlot *slot = &st->clients[(unsigned)client_slot];
    if (!slot->in_use) return 0;
    const int had_claims = (slot->game_mode_claimed != 0u ||
                            slot->game_mode_requested != 0u ||
                            slot->budget_cpu_mw != 0u ||
                            slot->budget_gpu_mw != 0u ||
                            slot->budget_pkg_mw != 0u);
    slot->in_use = 0u;
    slot->game_mode_claimed = 0u;
    slot->game_mode_requested = 0u;
    slot->budget_cpu_mw = 0u;
    slot->budget_gpu_mw = 0u;
    slot->budget_pkg_mw = 0u;
    if (had_claims) fuxi_clpc_user_recompute(st);
    return had_claims;
}

static inline int fuxi_clpc_mode7_arg_valid(uint64_t v)
{
    /* Exact V57AP AppleT8150CLPC 0x097f4bf0..0x097f4c6c: accept ONLY {1, 2, 4, 8, 16}. */
    return (v == 1ull || v == 2ull || v == 4ull || v == 8ull || v == 16ull) ? 1 : 0;
}

/* Handle sel 4 (system modes 1..11) with full scalarInput[2..5] support (aux[0..3]).
 * Returns 0 on success, -1 invalid argument, -2 unsupported mode (5).
 * Matches V57AP AppleT8150CLPC 0x097e2a80: scalarOutput[0] is always 1-bit masked (& 1). */
static inline int fuxi_clpc_user_handle_mode_ex(
    FuxiClpcUserState *st,
    int client_slot,
    uint64_t mode,
    uint64_t flags,
    const uint64_t aux[4],
    uint64_t *out_val)
{
    if (!st || mode < FUXI_CLPC_MODE_MIN || mode > FUXI_CLPC_MODE_MAX) return -1;
    if (mode == FUXI_CLPC_MODE_UNSUPPORTED_5) return -2;

    const int is_get = (int)(flags & 1ull);
    const uint8_t val = (uint8_t)((flags >> 1) & 1ull);
    const uint64_t arg2 = aux ? aux[0] : 0ull;

    if (mode == FUXI_CLPC_MODE_GAME_MODE) {
        if (!is_get) {
            /* V57AP 0x097f49a4: CPU game mode = val & ~(scIn[2] & 1);
             * requested / AGXAccelerator game mode = val & 1 (stored at +0x36c1). */
            const uint8_t effective = (val && ((arg2 & 1ull) == 0ull)) ? 1u : 0u;
            if (client_slot >= 0 && (unsigned)client_slot < FUXI_CLPC_MAX_CLIENTS &&
                st->clients[(unsigned)client_slot].in_use) {
                st->clients[(unsigned)client_slot].game_mode_claimed = effective;
                st->clients[(unsigned)client_slot].game_mode_requested = val;
            } else {
                st->standalone_game_mode = effective;
                st->standalone_game_requested = val;
            }
            fuxi_clpc_user_recompute(st);
        }
        /* V57AP 0x097f4a28 & 0x097e2a80: Mode 2 returns requested/GPU bit (1-bit masked). */
        if (out_val) *out_val = (uint64_t)(st->game_mode_requested & 1u);
        return 0;
    }

    if (mode == FUXI_CLPC_MODE_SUSTAINED) {
        if (!is_get) {
            /* V57AP 0x097f4a48: val==0 -> off(0); val==1 -> scIn[2]&1 ? auto(2) : dev opt-in(1). */
            st->modes[mode] = val ? ((arg2 & 1ull) ? 2u : 1u) : 0u;
        }
        /* V57AP 0x097f4ab8 & 0x097e2a80: returns 1-bit enabled state (state != 0 ? 1 : 0). */
        if (out_val) *out_val = (st->modes[mode] != 0u) ? 1ull : 0ull;
        return 0;
    }

    if (mode == FUXI_CLPC_MODE_7) {
        if (!is_get) {
            if (val && !fuxi_clpc_mode7_arg_valid(arg2)) return -1;
            st->modes[mode] = val;
            st->mode7_arg = val ? arg2 : 0ull;
        }
        if (out_val) *out_val = (uint64_t)(st->modes[mode] & 1u);
        return 0;
    }

    if (mode == FUXI_CLPC_MODE_LPM_SUBTIER) {
        /* V57AP 0x097f4da8 / 0x097f4e50: stores scIn[2] directly; GET/output is 1-bit (val != 0). */
        if (!is_get) {
            st->mode10_val = arg2;
            st->modes[mode] = (arg2 != 0ull) ? 1u : 0u;
        }
        if (out_val) *out_val = (uint64_t)(st->modes[mode] & 1u);
        return 0;
    }

    if (mode == FUXI_CLPC_MODE_11) {
        /* V57AP 0x097f4e6c / 0x097f4e7c: stores scIn[2] directly; GET/output is 1-bit (val != 0). */
        if (!is_get) {
            st->mode11_val = arg2;
            st->modes[mode] = (arg2 != 0ull) ? 1u : 0u;
        }
        if (out_val) *out_val = (uint64_t)(st->modes[mode] & 1u);
        return 0;
    }

    if (!is_get) {
        st->modes[mode] = val;
    }
    if (out_val) *out_val = (uint64_t)(st->modes[mode] & 1u);
    return 0;
}

/* Convenience wrapper for sel 4 calls with zeroed aux[0..3] and standalone ownership. */
static inline int fuxi_clpc_user_handle_mode(
    FuxiClpcUserState *st,
    uint64_t mode,
    uint64_t flags,
    uint64_t *out_val)
{
    const uint64_t zero_aux[4] = {0ull, 0ull, 0ull, 0ull};
    return fuxi_clpc_user_handle_mode_ex(st, -1, mode, flags, zero_aux, out_val);
}

/* Handle sel 9 (global ContextualPowerMode, mode == 1). Returns 0 on success, -2 unsupported mode. */
static inline int fuxi_clpc_user_handle_contextual(
    FuxiClpcUserState *st,
    uint64_t mode,
    uint64_t flags,
    uint64_t *out_val)
{
    if (!st || mode != 1ull) return -2;
    const int is_get = (int)(flags & 1ull);
    const uint8_t val = (uint8_t)((flags >> 1) & 1ull);
    if (!is_get) {
        st->contextual_global = val;
    }
    if (out_val) *out_val = (uint64_t)(st->contextual_global & 1u);
    return 0;
}

/* Handle sel 2 (type 5 -> CPU budget, type 9 -> GPU budget; applies only when scIn[2] == 2,
 * silently returning success for other scIn[2]) and sel 8 (type 4 -> CPU budget, type 5 -> GPU budget,
 * type 12 -> unsupported) power/thermal budgets in mW (V57AP 0x097e29a8 / 0x097e1ba4).
 * Budget 0 or 0xffffffff clears the client's budget.
 * Returns 0 on success, -1 bad argument, -2 unsupported (sel 8 type 12). */
static inline int fuxi_clpc_user_handle_power_budget(
    FuxiClpcUserState *st,
    int client_slot,
    int is_sel8,
    uint64_t budget_mw_u64,
    uint64_t type,
    uint64_t aux)
{
    if (!st) return -1;
    /* V57AP 0x097e1bc8: (scIn[0] | scIn[2]) >> 32 must be 0. */
    if (((budget_mw_u64 | aux) >> 32) != 0ull) return -1;

    uint32_t *cpu_dst = &st->standalone_cpu_budget_mw;
    uint32_t *gpu_dst = &st->standalone_gpu_budget_mw;
    if (client_slot >= 0 && (unsigned)client_slot < FUXI_CLPC_MAX_CLIENTS &&
        st->clients[(unsigned)client_slot].in_use) {
        cpu_dst = &st->clients[(unsigned)client_slot].budget_cpu_mw;
        gpu_dst = &st->clients[(unsigned)client_slot].budget_gpu_mw;
    }

    if (!is_sel8) {
        if (type != FUXI_CLPC_BUDGET_SEL2_TYPE_CPU && type != FUXI_CLPC_BUDGET_SEL2_TYPE_GPU) return -1;
        /* V57AP sel 2 only applies when scIn[2] == 2; other scIn[2] values silently succeed. */
        if (aux != FUXI_CLPC_BUDGET_SEL2_APPLY) return 0;
        if (!fuxi_clpc_power_budget_mw_valid(budget_mw_u64)) return -1;
        const uint32_t mw = fuxi_clpc_normalize_budget_mw(budget_mw_u64);
        if (type == FUXI_CLPC_BUDGET_SEL2_TYPE_CPU) {
            *cpu_dst = mw;
        } else {
            *gpu_dst = mw;
        }
        fuxi_clpc_user_recompute(st);
        return 0;
    }

    /* sel 8: type in {4, 5, 12} (mask 0x1030 in V57AP). */
    if (type == FUXI_CLPC_BUDGET_TYPE_UNSUP_12) return -2;
    if (type != FUXI_CLPC_BUDGET_TYPE_CPU && type != FUXI_CLPC_BUDGET_TYPE_GPU) return -1;
    if (!fuxi_clpc_power_budget_mw_valid(budget_mw_u64)) return -1;
    const uint32_t mw = fuxi_clpc_normalize_budget_mw(budget_mw_u64);
    if (type == FUXI_CLPC_BUDGET_TYPE_CPU) {
        *cpu_dst = mw;
    } else {
        *gpu_dst = mw;
    }
    fuxi_clpc_user_recompute(st);
    return 0;
}

/* Handle AppleCLPC::setProperties("package_target_1s" / "package_target_100ms") in mW.
 * Returns 0 on success, -1 invalid value. */
static inline int fuxi_clpc_user_set_package_target(
    FuxiClpcUserState *st,
    int is_100ms,
    uint64_t target_mw_u64)
{
    if (!st || !fuxi_clpc_power_budget_mw_valid(target_mw_u64)) return -1;
    const uint32_t mw = fuxi_clpc_normalize_budget_mw(target_mw_u64);
    if (is_100ms) {
        st->package_target_100ms_mw = mw;
    } else {
        st->package_target_1s_mw = mw;
    }
    fuxi_clpc_user_recompute(st);
    return 0;
}

/* Effective ShengPowerPolicy mode from AppleCLPCUserClient mode bits (LPM always overrides HiP). */
static inline uint32_t fuxi_clpc_effective_power_mode(const FuxiClpcUserState *st)
{
    if (!st) return FUXI_CLPC_PM_AUTO;
    if (st->modes[FUXI_CLPC_MODE_LOW_POWER]) return FUXI_CLPC_PM_LOW_POWER;
    if (st->modes[FUXI_CLPC_MODE_HIGH_POWER]) return FUXI_CLPC_PM_HIGH_POWER;
    return FUXI_CLPC_PM_AUTO;
}

/* SM8550 Adreno 740 realistic FilteredGPUPower (mW) estimator for AGXAccelerator / thermalmonitord. */
enum { FUXI_GPU_MAX_POWER_MW = 4500u };

/* Lock-free AppleCLPC -> AGXAccelerator/GpuPowerProbe policy snapshot (V57AP AppleT8150CLPC parity). */
typedef struct {
    uint8_t game_mode;            /* sel 4 Mode 2 Game Mode active */
    uint8_t sustained_mode;       /* powerexperienced Sustained Execution Mode active */
    uint8_t contextual_lpm;       /* powerexperienced ContextualPowerMode active */
    uint8_t dps_active;           /* Mode 7 active */
    uint8_t wi_deadline_pressure; /* native XNU render WorkInterval overrun or >= 85% budget within 120 ms */
    uint8_t gpu_budget_max_level; /* OPP ceiling from active mW budget (8 = uncapped, 1..8 capped) */
    uint32_t gpu_budget_mw;       /* active GPU power budget in mW (0 = uncapped) */
} FuxiClpcGpuHint;

/* Standard Apple IOGPUStatistics / AGXAccelerator PerformanceStatistics snapshot (V57AP 24A446 keys). */
typedef struct {
    uint64_t device_util_pct;       /* "Device Utilization %" (0..100) */
    uint64_t renderer_util_pct;     /* "Renderer Utilization %" (0..100) */
    uint64_t tiler_util_pct;        /* "Tiler Utilization %" (0..100) */
    uint64_t in_use_sysmem_bytes;   /* "In use system memory" (user BOs + pool BOs) */
    uint64_t driver_sysmem_bytes;   /* "In use system memory (driver)" (imports + kernel BOs) */
    uint64_t alloc_sysmem_bytes;    /* "Alloc system memory" (total allocated GPU memory) */
    uint64_t allocated_pb_bytes;    /* "Allocated PB Size" (active GPU pool backing bytes) */
    uint64_t tiled_scene_bytes;     /* "TiledSceneBytes" (GMEM bytes while active) */
    uint64_t split_scene_count;     /* "SplitSceneCount" */
    uint64_t recovery_count;        /* "recoveryCount" / "GPU Restart Count" */
    uint64_t last_recovery_time_us; /* "lastRecoveryTime" / "Last GPU Restart" */
} FuxiGpuPerfStats;

static inline FuxiGpuPerfStats fuxi_gpu_build_perf_stats(
    uint32_t busy_pm,
    int gx_collapsed,
    uint64_t user_bo_kib,
    uint64_t pool_alive_kib,
    uint64_t import_kib,
    uint32_t kernel_bo_count,
    uint64_t gmem_bytes,
    uint32_t recovery_count,
    uint64_t last_recovery_time_us)
{
    FuxiGpuPerfStats st;
    uint32_t pct = 0u;
    if (!gx_collapsed) {
        if (busy_pm > 1000u) busy_pm = 1000u;
        pct = (busy_pm + 5u) / 10u;
        if (pct > 100u) pct = 100u;
    }
    st.device_util_pct = pct;
    st.renderer_util_pct = pct;
    st.tiler_util_pct = pct;
    /* NativeAdrenoMemory systemBytes tracks non-pool user BOs; pool_alive_kib tracks pool BOs. */
    const uint64_t user_bytes = user_bo_kib << 10;
    const uint64_t pool_bytes = pool_alive_kib << 10;
    const uint64_t import_bytes = import_kib << 10;
    const uint64_t kern_bytes = (uint64_t)kernel_bo_count << 14; /* 16 KiB conservative unit per kernel BO */
    st.in_use_sysmem_bytes = user_bytes + pool_bytes;
    st.driver_sysmem_bytes = import_bytes + kern_bytes;
    st.alloc_sysmem_bytes = st.in_use_sysmem_bytes + st.driver_sysmem_bytes;
    st.allocated_pb_bytes = pool_bytes;
    st.tiled_scene_bytes = (pct > 0u) ? gmem_bytes : 0ull;
    st.split_scene_count = 0ull;
    st.recovery_count = recovery_count;
    st.last_recovery_time_us = last_recovery_time_us;
    return st;
}

static inline uint32_t fuxi_gpu_instant_power_mw(unsigned opp_level, uint32_t busy_pm, int collapsed)
{
    static const uint16_t kOppMaxMw[9] = {0u, 320u, 520u, 740u, 1050u, 1600u, 2400u, 3350u, 4500u};
    if (collapsed || opp_level == 0u) return 0u;
    if (opp_level > 8u) opp_level = 8u;
    if (busy_pm > 1000u) busy_pm = 1000u;
    const uint32_t dyn = ((uint32_t)kOppMaxMw[opp_level] * busy_pm) / 1000u;
    const uint32_t leak = (busy_pm > 0u) ? 40u : 0u;
    const uint32_t total = dyn + leak;
    return total > FUXI_GPU_MAX_POWER_MW ? FUXI_GPU_MAX_POWER_MW : total;
}

static inline uint32_t fuxi_gpu_filter_power_mw(uint32_t prev_mw, uint32_t inst_mw)
{
    /* Alpha = 1/4 EWMA with integer rounding; drops cleanly to 0 when sustained idle. */
    if (inst_mw == 0u && prev_mw < 4u) return 0u;
    return (prev_mw * 3u + inst_mw + 2u) / 4u;
}

#ifdef __cplusplus
}
#endif
#endif /* FUXI_CLPC_CORE_H */
