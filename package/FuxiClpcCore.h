/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Pure-C native Apple CLPC / XNU perfcontrol policy & state machine for Xiaomi 13 (fuxi, SM8550).
 *
 * Maps real iOS 27 V57AP (iPhone 17) resource-scheduling signals onto SM8550 hardware:
 *   1. XNU sched_perfcontrol callouts (csw, state_update, work_interval_notify, max_runnable_latency)
 *      -> per-SM8550-domain QoS urgency tier, BG-only efficiency ceilings, and WorkInterval frame
 *         deadline headroom (replacing blind busy-% guessing).
 *   2. XNU Selective Forced Idle (SFI) targets driven by thermal pressure, Low Power Mode, and Game Mode.
 *   3. AppleCLPCUserClient mode/per-PID policy state (V57AP AppleT8150CLPC 10-selector ABI:
 *      powerexperienced Low Power / HiP / Sustained / Contextual modes, gamepolicyd Game Mode / DPS).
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

/* Exact V57AP AppleT8150CLPC AppleCLPCUserClient mode IDs (sel 4: 1..11, sel 2/8: per-PID). */
enum {
    FUXI_CLPC_ABI_VERSION          = 3u,
    FUXI_CLPC_MODE_MIN             = 1u,
    FUXI_CLPC_MODE_LOW_POWER       = 1u,
    FUXI_CLPC_MODE_SUSTAINED       = 3u,
    FUXI_CLPC_MODE_HIGH_POWER      = 4u, /* HiP Mode */
    FUXI_CLPC_MODE_UNSUPPORTED_5   = 5u,
    FUXI_CLPC_MODE_TASKING         = 6u,
    FUXI_CLPC_MODE_ASSISTANT       = 9u,
    FUXI_CLPC_MODE_MAX             = 11u,

    FUXI_CLPC_PID_TYPE_CONTEXTUAL  = 4u,
    FUXI_CLPC_PID_TYPE_GAME_MODE   = 5u,
    FUXI_CLPC_PID_TYPE_DPS_SEL2    = 9u,
    FUXI_CLPC_PID_TYPE_DPS_SEL8    = 12u,
    FUXI_CLPC_PID_SLOTS            = 16u,

    FUXI_CLPC_PM_AUTO              = 0u,
    FUXI_CLPC_PM_LOW_POWER         = 1u,
    FUXI_CLPC_PM_HIGH_POWER        = 2u,
};

enum {
    FUXI_CLPC_CPUS    = 8u,
    FUXI_CLPC_DOMAINS = 3u,
};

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

/* Per-window CLPC governor snapshot exported atomically from FuxiClpc.cpp to CpuFreqProbe.cpp. */
typedef struct {
    uint8_t active;                      /* 1 once sched_perfcontrol_register_callbacks succeeded */
    uint8_t bg_cap_enabled;              /* boot-arg clpc-bg-cap (default 1) */
    uint8_t wi_enabled;                  /* boot-arg clpc-wi (default 1) */
    uint8_t game_mode;                   /* 1 when gamepolicyd marked >= 1 active game PID */
    uint8_t dps_active;                  /* 1 when gamepolicyd enabled DPS */
    uint8_t sustained_mode;              /* 1 when Sustained Execution Mode active */
    uint8_t contextual_lpm;              /* 1 when ContextualPowerMode active */
    uint8_t render_wi_active;            /* 1 when a render/UI WorkInterval notified within 120 ms */
    uint8_t audio_wi_active;             /* 1 when a CoreAudio WorkInterval notified within 120 ms */
    uint8_t dom_tier[FUXI_CLPC_DOMAINS]; /* max urgency tier seen on each domain in this window */
    uint32_t wi_util_pm;                 /* max render WI budget utilization in this window (0..2000) */
    uint32_t wi_overruns;                /* render WI deadline misses in this window */
    uint32_t audio_overruns;             /* CoreAudio WI deadline misses in this window */
    uint32_t normal_lat_us;              /* max NORMAL runnable scheduling latency (us) */
    uint32_t rt_lat_us;                  /* max REALTIME runnable scheduling latency (us) */
} FuxiClpcWindowHint;

/* Output advice for one SM8550 CPU frequency domain. */
typedef struct {
    uint8_t max_pct;      /* Efficiency ceiling (% of non-turbo max): 100 = uncapped */
    uint8_t min_pct;      /* Deadline/latency floor (% of effMax): 0 = no lift */
    uint8_t block_turbo;  /* 1 = block turbo OPP for BG-only domain */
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

    /* 1. BG/Utility-only domain ceiling: prevent background indexing/sync daemons from slamming
     *    SM8550 A510/A715/X3 to max OPP when zero NORMAL/INTERACTIVE work ran on that cluster. */
    if (h->bg_cap_enabled && tier <= FUXI_CLPC_TIER_BG &&
        !boost && !h->game_mode && !active_gpu_load &&
        !(h->wi_enabled && h->render_wi_active && (h->wi_overruns > 0u || h->wi_util_pm >= 650u))) {
        static const uint8_t kBgCapPct[FUXI_CLPC_DOMAINS] = {65u, 55u, 45u};
        out.max_pct = kBgCapPct[domain];
        out.block_turbo = 1u;
        return out;
    }

    if (panel_off) return out;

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

    /* 4. Scheduler runnable-latency pressure: lift P/Prime when runnable threads wait too long. */
    if (domain > 0u && tier >= FUXI_CLPC_TIER_NORMAL) {
        if (h->rt_lat_us >= 1000u || h->normal_lat_us >= 4000u) {
            if (out.min_pct < 75u) out.min_pct = 75u;
            out.urgent_lift = 1u;
        }
    }

    /* 5. Game Mode active floor (from gamepolicyd via AppleCLPC): keep P/Prime responsive. */
    if (h->game_mode && domain > 0u && tier >= FUXI_CLPC_TIER_NORMAL) {
        if (out.min_pct < 60u) out.min_pct = 60u;
    }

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

/* AppleCLPCUserClient mode & per-PID policy state (V57AP AppleT8150CLPC ABI). */
typedef struct {
    int32_t pid;
    uint8_t game_mode;
    uint8_t dps;
    uint8_t contextual;
    uint8_t reserved;
} FuxiClpcPidEntry;

typedef struct {
    uint8_t modes[FUXI_CLPC_MODE_MAX + 1u]; /* 1-indexed modes 1..11 (sel 4) */
    uint8_t contextual_global;              /* sel 9 mode 1 */
    uint32_t game_mode_count;
    uint32_t dps_count;
    FuxiClpcPidEntry pids[FUXI_CLPC_PID_SLOTS];
} FuxiClpcUserState;

static inline void fuxi_clpc_user_init(FuxiClpcUserState *st)
{
    if (!st) return;
    for (unsigned i = 0u; i <= FUXI_CLPC_MODE_MAX; ++i) st->modes[i] = 0u;
    st->contextual_global = 0u;
    st->game_mode_count = 0u;
    st->dps_count = 0u;
    for (unsigned i = 0u; i < FUXI_CLPC_PID_SLOTS; ++i) {
        st->pids[i].pid = 0;
        st->pids[i].game_mode = 0u;
        st->pids[i].dps = 0u;
        st->pids[i].contextual = 0u;
        st->pids[i].reserved = 0u;
    }
}

static inline void fuxi_clpc_user_recount(FuxiClpcUserState *st)
{
    uint32_t gm = 0u, dps = 0u;
    for (unsigned i = 0u; i < FUXI_CLPC_PID_SLOTS; ++i) {
        if (st->pids[i].pid == 0) continue;
        if (st->pids[i].game_mode) ++gm;
        if (st->pids[i].dps) ++dps;
    }
    st->game_mode_count = gm;
    st->dps_count = dps;
}

/* Handle sel 4 (system modes 1..11). Returns 0 on success, -1 invalid mode, -2 unsupported mode (5). */
static inline int fuxi_clpc_user_handle_mode(
    FuxiClpcUserState *st,
    uint64_t mode,
    uint64_t flags,
    uint64_t *out_val)
{
    if (!st || mode < FUXI_CLPC_MODE_MIN || mode > FUXI_CLPC_MODE_MAX) return -1;
    if (mode == FUXI_CLPC_MODE_UNSUPPORTED_5) return -2;
    const int is_get = (int)(flags & 1ull);
    const uint8_t val = (uint8_t)((flags >> 1) & 1ull);
    if (!is_get) {
        st->modes[mode] = val;
    }
    if (out_val) *out_val = (uint64_t)(st->modes[mode] & 1u);
    return 0;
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

/* Handle sel 2 (type 5 or 9) and sel 8 (type 4, 5, or 12) per-PID policy. Returns 0 on success, -1 bad arg. */
static inline int fuxi_clpc_user_handle_pid_policy(
    FuxiClpcUserState *st,
    int is_sel8,
    uint64_t pid_u64,
    uint64_t type,
    uint64_t val)
{
    if (!st || pid_u64 == 0ull || pid_u64 > 0x7fffffffull) return -1;
    if (!is_sel8) {
        if (type != FUXI_CLPC_PID_TYPE_GAME_MODE && type != FUXI_CLPC_PID_TYPE_DPS_SEL2) return -1;
    } else {
        if (type != FUXI_CLPC_PID_TYPE_CONTEXTUAL &&
            type != FUXI_CLPC_PID_TYPE_GAME_MODE &&
            type != FUXI_CLPC_PID_TYPE_DPS_SEL8) return -1;
    }
    const int32_t pid = (int32_t)pid_u64;
    const uint8_t en = (val != 0ull) ? 1u : 0u;
    int slot = -1, empty = -1;
    for (unsigned i = 0u; i < FUXI_CLPC_PID_SLOTS; ++i) {
        if (st->pids[i].pid == pid) { slot = (int)i; break; }
        if (empty < 0 && st->pids[i].pid == 0) empty = (int)i;
    }
    if (slot < 0) {
        if (!en) return 0; /* clearing an untracked PID is a clean no-op */
        slot = (empty >= 0) ? empty : 0; /* overwrite slot 0 if table full */
        st->pids[slot].pid = pid;
        st->pids[slot].game_mode = 0u;
        st->pids[slot].dps = 0u;
        st->pids[slot].contextual = 0u;
    }
    if (type == FUXI_CLPC_PID_TYPE_GAME_MODE) st->pids[slot].game_mode = en;
    else if (type == FUXI_CLPC_PID_TYPE_DPS_SEL2 || type == FUXI_CLPC_PID_TYPE_DPS_SEL8) st->pids[slot].dps = en;
    else if (type == FUXI_CLPC_PID_TYPE_CONTEXTUAL) st->pids[slot].contextual = en;

    if (!st->pids[slot].game_mode && !st->pids[slot].dps && !st->pids[slot].contextual) {
        st->pids[slot].pid = 0;
    }
    fuxi_clpc_user_recount(st);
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
    uint8_t game_mode;            /* gamepolicyd Game Mode active */
    uint8_t sustained_mode;       /* powerexperienced Sustained Execution Mode active */
    uint8_t contextual_lpm;       /* powerexperienced ContextualPowerMode active */
    uint8_t dps_active;           /* gamepolicyd Dynamic Performance Scaling active */
    uint8_t wi_deadline_pressure; /* native XNU render WorkInterval overrun or >= 85% budget within 120 ms */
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
