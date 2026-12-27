// SPDX-License-Identifier: BSD-2-Clause-Patent
// Native Apple CLPC / XNU perfcontrol bridge for Xiaomi 13 (fuxi, SM8550, iOS 27 V57AP).
//
// Bridges real Apple iOS 27 resource scheduling onto SM8550 hardware:
//   1. Registers XNU sched_perfcontrol_register_callbacks(VERSION_8) to receive real-time
//      per-CPU QoS class transitions (csw/state_update), CoreAnimation/UIKit/Audio WorkInterval
//      frame-deadline notifications (work_interval_notify), scheduler runnable latencies
//      (max_runnable_latency), and ThreadGroup lifecycle/flags events.
//   2. Drives XNU Selective Forced Idle (sched_perfcontrol_sfi_*) under thermal pressure,
//      Low Power Mode, and Game Mode.
//   3. Publishes AppleCLPC + AppleCLPCUserClient matching the V57AP AppleT8150CLPC 10-selector
//      ABI so powerexperienced (Low Power / HiP / Sustained / Contextual modes) and gamepolicyd
//      (Game Mode / DPS) drive SM8550 CPU/GPU/Backlight/SFI policies directly.
//
// Boot-arg kill switches (all default 1):
//   clpc=0         disable the entire CLPC kernel bridge and AppleCLPC service
//   clpc-sfi=0     disable XNU SFI background/utility duty-cycling
//   clpc-bg-cap=0  disable BG/Utility-only domain efficiency ceilings
//   clpc-wi=0      disable WorkInterval deadline-driven OPP lifts
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOPlatformExpert.h>
#include <libkern/c++/OSSymbol.h>
#include <kern/clock.h>
#include <mach/kmod.h>
#include <mach/mach_time.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>
#include "FuxiClpcCore.h"
#include "ShengPowerPolicy.h"

extern kmod_info_t g_kernel_kmod_info;

extern "C" {
void fuxi_clpc_static_init(void) __asm__("__GLOBAL__sub_I_FuxiClpc.cpp");
void fuxi_clpc_probe(void);
void fuxi_clpc_consume_window(FuxiClpcWindowHint *out);
void fuxi_clpc_apply_sfi(uint32_t thermal_level, int low_power_mode, int panel_off, int sched_ready);
void fuxi_clpc_reset_sfi(void);
uint32_t fuxi_clpc_game_mode_active(void);
void fuxi_clpc_gpu_hint(FuxiClpcGpuHint *out);
void fuxi_cpufreq_wake(void) __attribute__((weak_import));
void fuxi_gpu_dcvs_wake(void) __attribute__((weak_import));
void sheng_gpu_note_display_wait(void) __attribute__((weak_import));

// Diagnostic counters:
// [0] state (0 off, 1 perfcontrol registered, 2 perfcontrol + AppleCLPC published, negative error)
// [1] total work_interval_notify calls (render + audio)
// [2] render WorkInterval overruns (finish > deadline)
// [3] audio WorkInterval overruns
// [4] AppleCLPCUserClient opens
// [5] AppleCLPCUserClient mode/PID calls accepted
// [6] SFI policy updates applied
// [7] active game-mode PID count
volatile int32_t native_clpc_stats[8];
}

namespace {
// Cache-line isolated per-CPU state so csw/state_update never bounce cache lines across cores.
struct alignas(64) CpuClpcSlot {
    volatile uint32_t cur_tier;
    volatile uint32_t win_max_tier;
    volatile uint64_t win_max_lat_abs;
    volatile uint64_t csw_count;
};

CpuClpcSlot gCpu[FUXI_CLPC_CPUS];

// Lock-free WorkInterval & latency telemetry shared between XNU callouts and CpuFreqProbe.
volatile uint64_t gLastRenderWiAbs = 0;
volatile uint64_t gLastRenderWiPressureAbs = 0;
volatile uint64_t gLastAudioWiAbs = 0;
volatile uint32_t gWiWinUtilPm = 0;
volatile uint32_t gWiWinOverruns = 0;
volatile uint32_t gAudioWinOverruns = 0;
volatile uint64_t gMaxNormalLatAbs = 0;
volatile uint64_t gMaxRtLatAbs = 0;
volatile uint32_t gTgInits = 0;
volatile uint32_t gTgDeinit = 0;
volatile uint32_t gTgFlagsUpdates = 0;

uint64_t gWiActiveHorizonAbs = 0; // 120 ms in mach_absolute_time units
bool gPerfControlActive = false;
bool gSfiEnabled = true;
bool gBgCapEnabled = true;
bool gWiEnabled = true;

// SFI applied state (only written by CpuFreqProbe's governor thread).
FuxiClpcSfiPolicy gAppliedSfi = {0ull, 0ull, 0ull};

// AppleCLPCUserClient protected mode/PID state.
IOLock *gUserLock = nullptr;
FuxiClpcUserState gUserState;
volatile uint32_t gGameModeActive = 0;
volatile uint32_t gDpsActive = 0;
volatile uint32_t gSustainedActive = 0;
volatile uint32_t gContextualLpmActive = 0;

static inline void atomicMaxU32(volatile uint32_t *dst, uint32_t val) {
    uint32_t cur = __atomic_load_n(dst, __ATOMIC_RELAXED);
    while (val > cur && !__atomic_compare_exchange_n(dst, &cur, val, true, __ATOMIC_RELAXED, __ATOMIC_RELAXED)) {
    }
}

static inline void atomicMaxU64(volatile uint64_t *dst, uint64_t val) {
    uint64_t cur = __atomic_load_n(dst, __ATOMIC_RELAXED);
    while (val > cur && !__atomic_compare_exchange_n(dst, &cur, val, true, __ATOMIC_RELAXED, __ATOMIC_RELAXED)) {
    }
}

static inline uint32_t absToMicros(uint64_t absTicks) {
    if (!absTicks) return 0u;
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(absTicks, &ns);
    const uint64_t us = ns / 1000ull;
    return us > UINT32_MAX ? UINT32_MAX : static_cast<uint32_t>(us);
}

// ---- XNU sched_perfcontrol callbacks (interrupts disabled for csw/state_update/tg/latency!) ----
void clpcCsw(perfcontrol_event,
             uint32_t cpu_id,
             uint64_t,
             uint32_t,
             struct perfcontrol_thread_data *,
             struct perfcontrol_thread_data *oncore,
             struct perfcontrol_cpu_counters *,
             uint64_t *) {
    if (!oncore || cpu_id >= FUXI_CLPC_CPUS) return;
    CpuClpcSlot &slot = gCpu[cpu_id];
    const uint32_t tier = fuxi_clpc_class_to_tier(static_cast<uint32_t>(oncore->perfctl_class));
    __atomic_store_n(&slot.cur_tier, tier, __ATOMIC_RELAXED);
    if (tier > __atomic_load_n(&slot.win_max_tier, __ATOMIC_RELAXED)) {
        __atomic_store_n(&slot.win_max_tier, tier, __ATOMIC_RELAXED);
    }
    if (tier >= FUXI_CLPC_TIER_NORMAL && oncore->scheduling_latency_at_same_basepri > 0) {
        const uint64_t lat = oncore->scheduling_latency_at_same_basepri;
        if (lat > __atomic_load_n(&slot.win_max_lat_abs, __ATOMIC_RELAXED)) {
            __atomic_store_n(&slot.win_max_lat_abs, lat, __ATOMIC_RELAXED);
        }
    }
    slot.csw_count = slot.csw_count + 1ull;
}

void clpcStateUpdate(perfcontrol_event,
                     uint32_t cpu_id,
                     uint64_t,
                     uint32_t,
                     struct perfcontrol_thread_data *thr_data,
                     uint64_t *) {
    if (!thr_data || cpu_id >= FUXI_CLPC_CPUS) return;
    CpuClpcSlot &slot = gCpu[cpu_id];
    const uint32_t tier = fuxi_clpc_class_to_tier(static_cast<uint32_t>(thr_data->perfctl_class));
    __atomic_store_n(&slot.cur_tier, tier, __ATOMIC_RELAXED);
    if (tier > __atomic_load_n(&slot.win_max_tier, __ATOMIC_RELAXED)) {
        __atomic_store_n(&slot.win_max_tier, tier, __ATOMIC_RELAXED);
    }
}

void clpcMaxRunnableLatency(perfcontrol_max_runnable_latency_t latencies) {
    if (!latencies) return;
    // Indices follow XNU thread_urgency_t: 0 NONE, 1 BACKGROUND, 2 NORMAL, 3 REAL_TIME.
    atomicMaxU64(&gMaxNormalLatAbs, latencies->max_scheduling_latencies[2]);
    atomicMaxU64(&gMaxRtLatAbs, latencies->max_scheduling_latencies[3]);
}

void clpcWorkIntervalNotify(perfcontrol_state_t, perfcontrol_work_interval_t wi) {
    if (!wi) return;
    const uint64_t now = mach_absolute_time();
    int missed = 0;
    const uint32_t utilPm = fuxi_clpc_wi_budget_pm(wi->start, wi->finish, wi->deadline, &missed);

    if (fuxi_clpc_wi_is_render(wi->create_flags)) {
        __atomic_store_n(&gLastRenderWiAbs, now, __ATOMIC_RELEASE);
        __atomic_fetch_add(&native_clpc_stats[1], 1, __ATOMIC_RELAXED);
        atomicMaxU32(&gWiWinUtilPm, utilPm);
        if (missed) {
            __atomic_fetch_add(&gWiWinOverruns, 1u, __ATOMIC_RELAXED);
            __atomic_fetch_add(&native_clpc_stats[2], 1, __ATOMIC_RELAXED);
        }
        // Called with interrupts enabled and no scheduler locks held: wake governors on real frame pressure.
        if (gWiEnabled && (missed || utilPm >= 850u)) {
            __atomic_store_n(&gLastRenderWiPressureAbs, now, __ATOMIC_RELEASE);
            if (&fuxi_cpufreq_wake) fuxi_cpufreq_wake();
            if (&sheng_gpu_note_display_wait) sheng_gpu_note_display_wait();
        }
    } else if (fuxi_clpc_wi_is_audio(wi->create_flags)) {
        __atomic_store_n(&gLastAudioWiAbs, now, __ATOMIC_RELEASE);
        __atomic_fetch_add(&native_clpc_stats[1], 1, __ATOMIC_RELAXED);
        if (missed) {
            __atomic_fetch_add(&gAudioWinOverruns, 1u, __ATOMIC_RELAXED);
            __atomic_fetch_add(&native_clpc_stats[3], 1, __ATOMIC_RELAXED);
            if (gWiEnabled && &fuxi_cpufreq_wake) fuxi_cpufreq_wake();
        }
    }
}

void clpcThreadGroupInit(thread_group_data_t) {
    __atomic_fetch_add(&gTgInits, 1u, __ATOMIC_RELAXED);
}

void clpcThreadGroupDeinit(thread_group_data_t) {
    __atomic_fetch_add(&gTgDeinit, 1u, __ATOMIC_RELAXED);
}

void clpcThreadGroupFlagsUpdate(thread_group_data_t) {
    __atomic_fetch_add(&gTgFlagsUpdates, 1u, __ATOMIC_RELAXED);
}

void syncUserStateAtomicsLocked() {
    __atomic_store_n(&gGameModeActive, gUserState.game_mode_count > 0u ? 1u : 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gDpsActive, gUserState.dps_count > 0u ? 1u : 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gSustainedActive, gUserState.modes[FUXI_CLPC_MODE_SUSTAINED] ? 1u : 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gContextualLpmActive, gUserState.contextual_global ? 1u : 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&native_clpc_stats[7], static_cast<int32_t>(gUserState.game_mode_count), __ATOMIC_RELAXED);
}
}  // namespace

// ---- Native AppleCLPC + AppleCLPCUserClient (V57AP AppleT8150CLPC 10-selector ABI) ----
class AppleCLPC : public IOService {
    OSDeclareDefaultStructors(AppleCLPC)
public:
    bool publish() {
        setProperty("IOUserClientClass", "AppleCLPCUserClient");
        registerService();
        return true;
    }
};
OSDefineMetaClassAndStructors(AppleCLPC, IOService)

class AppleCLPCUserClient : public IOUserClient {
    OSDeclareDefaultStructors(AppleCLPCUserClient)
    bool hasAnalysis = false;
    bool hasPolicy = false;
    bool hasReporting = false;
    bool hasRoot = false;
    bool hasSeeding = false;

    static bool checkEntitlement(task_t task, const char *key) {
        OSObject *ent = copyClientEntitlement(task, key);
        const bool ok = (ent == kOSBooleanTrue);
        OSSafeReleaseNULL(ent);
        return ok;
    }

    static IOReturn sUnsupported(OSObject *, void *, IOExternalMethodArguments *) {
        return kIOReturnUnsupported;
    }

    static IOReturn sVersion(OSObject *, void *, IOExternalMethodArguments *args) {
        args->scalarOutput[0] = FUXI_CLPC_ABI_VERSION;
        return kIOReturnSuccess;
    }

    static IOReturn sNoopSuccess(OSObject *, void *, IOExternalMethodArguments *args) {
        args->scalarOutput[0] = 0;
        return kIOReturnSuccess;
    }

    static IOReturn sPidPolicy(OSObject *, void *ref, IOExternalMethodArguments *args) {
        const int isSel8 = static_cast<int>(reinterpret_cast<uintptr_t>(ref));
        if (!gUserLock) return kIOReturnNotReady;
        IOLockLock(gUserLock);
        const int rc = fuxi_clpc_user_handle_pid_policy(
            &gUserState, isSel8, args->scalarInput[0], args->scalarInput[1], args->scalarInput[2]);
        if (rc == 0) {
            syncUserStateAtomicsLocked();
            __atomic_fetch_add(&native_clpc_stats[5], 1, __ATOMIC_RELAXED);
        }
        IOLockUnlock(gUserLock);
        if (rc == 0) {
            if (&fuxi_cpufreq_wake) fuxi_cpufreq_wake();
            if (&fuxi_gpu_dcvs_wake) fuxi_gpu_dcvs_wake();
        }
        return rc == 0 ? kIOReturnSuccess : kIOReturnBadArgument;
    }

    static IOReturn sSystemMode(OSObject *, void *, IOExternalMethodArguments *args) {
        if (!gUserLock) return kIOReturnNotReady;
        uint64_t outVal = 0;
        uint32_t nextPowerMode = FUXI_CLPC_PM_AUTO;
        bool updatePowerPolicy = false;
        bool notifyGpu = false;
        IOLockLock(gUserLock);
        const int rc = fuxi_clpc_user_handle_mode(
            &gUserState, args->scalarInput[0], args->scalarInput[1], &outVal);
        if (rc == 0) {
            syncUserStateAtomicsLocked();
            __atomic_fetch_add(&native_clpc_stats[5], 1, __ATOMIC_RELAXED);
            if ((args->scalarInput[1] & 1ull) == 0ull) {
                if (args->scalarInput[0] == FUXI_CLPC_MODE_LOW_POWER ||
                    args->scalarInput[0] == FUXI_CLPC_MODE_HIGH_POWER) {
                    nextPowerMode = fuxi_clpc_effective_power_mode(&gUserState);
                    updatePowerPolicy = true;
                    notifyGpu = true;
                } else if (args->scalarInput[0] == FUXI_CLPC_MODE_SUSTAINED) {
                    notifyGpu = true;
                }
            }
        }
        IOLockUnlock(gUserLock);
        if (rc == -2) return kIOReturnUnsupported;
        if (rc != 0) return kIOReturnBadArgument;
        args->scalarOutput[0] = outVal;
        if (updatePowerPolicy) {
            if (&sheng_power_policy_set_mode) sheng_power_policy_set_mode(nextPowerMode, 0);
            if (&fuxi_cpufreq_wake) fuxi_cpufreq_wake();
        }
        if (notifyGpu && &fuxi_gpu_dcvs_wake) fuxi_gpu_dcvs_wake();
        return kIOReturnSuccess;
    }

    static IOReturn sContextualMode(OSObject *, void *, IOExternalMethodArguments *args) {
        if (!gUserLock) return kIOReturnNotReady;
        uint64_t outVal = 0;
        const bool isSet = ((args->scalarInput[1] & 1ull) == 0ull);
        IOLockLock(gUserLock);
        const int rc = fuxi_clpc_user_handle_contextual(
            &gUserState, args->scalarInput[0], args->scalarInput[1], &outVal);
        if (rc == 0) {
            syncUserStateAtomicsLocked();
            __atomic_fetch_add(&native_clpc_stats[5], 1, __ATOMIC_RELAXED);
        }
        IOLockUnlock(gUserLock);
        if (rc != 0) return kIOReturnUnsupported;
        args->scalarOutput[0] = outVal;
        if (isSet) {
            if (&fuxi_cpufreq_wake) fuxi_cpufreq_wake();
            if (&fuxi_gpu_dcvs_wake) fuxi_gpu_dcvs_wake();
        }
        return kIOReturnSuccess;
    }

public:
    bool initWithTask(task_t task, void *security, UInt32 type) override {
        if (!IOUserClient::initWithTask(task, security, type)) return false;
        hasAnalysis = checkEntitlement(task, "com.apple.private.clpc.analysis");
        hasPolicy = checkEntitlement(task, "com.apple.private.clpc.policy");
        hasReporting = checkEntitlement(task, "com.apple.private.clpc.reporting");
        hasSeeding = checkEntitlement(task, "com.apple.private.clpc.seeding");
        hasRoot = (clientHasPrivilege(security, kIOClientPrivilegeAdministrator) == kIOReturnSuccess);
        return true;
    }

    bool start(IOService *provider) override {
        if (!OSDynamicCast(AppleCLPC, provider) || !IOUserClient::start(provider)) return false;
        setProperty(kIOUserClientDefaultLockingKey, kOSBooleanTrue);
        __atomic_fetch_add(&native_clpc_stats[4], 1, __ATOMIC_RELAXED);
        return true;
    }

    IOReturn clientClose() override {
        terminate();
        return kIOReturnSuccess;
    }

    // Exact V57AP AppleT8150CLPC 10-selector dispatch table and privilege checks.
    IOReturn externalMethod(uint32_t selector,
                            IOExternalMethodArguments *args,
                            IOExternalMethodDispatch *,
                            OSObject *,
                            void *) override {
        static const IOExternalMethodDispatch kMethods[10] = {
            {&AppleCLPCUserClient::sUnsupported,    0, kIOUCVariableStructureSize, 0, kIOUCVariableStructureSize},
            {&AppleCLPCUserClient::sVersion,        0, 0, 1, 0},
            {&AppleCLPCUserClient::sPidPolicy,      3, 0, 0, 0},
            {&AppleCLPCUserClient::sNoopSuccess,    3, 0, 1, 0},
            {&AppleCLPCUserClient::sSystemMode,     6, 0, 1, 0},
            {&AppleCLPCUserClient::sUnsupported,    0, 0, 4, 0},
            {&AppleCLPCUserClient::sUnsupported,    0, 0, 0, kIOUCVariableStructureSize},
            {&AppleCLPCUserClient::sUnsupported,    0, 0, 0, kIOUCVariableStructureSize},
            {&AppleCLPCUserClient::sPidPolicy,      3, 0, 0, 0},
            {&AppleCLPCUserClient::sContextualMode, 6, 0, 1, 0},
        };
        if (selector >= 10u) return kIOReturnUnsupported;
        bool allowed = false;
        switch (selector) {
        case 0:
        case 6:
            allowed = hasReporting;
            break;
        case 1:
            allowed = hasAnalysis || hasPolicy || hasReporting;
            break;
        case 2:
        case 4:
        case 7:
        case 8:
            allowed = hasRoot && hasPolicy;
            break;
        case 3:
            allowed = true;
            break;
        case 5:
            allowed = hasRoot && hasSeeding;
            break;
        case 9:
            allowed = hasPolicy;
            break;
        default:
            break;
        }
        if (!allowed) return kIOReturnNotPrivileged;
        void *ref = (selector == 8u) ? reinterpret_cast<void *>(1) : nullptr;
        return IOUserClient::externalMethod(
            selector, args, const_cast<IOExternalMethodDispatch *>(&kMethods[selector]), this, ref);
    }
};
OSDefineMetaClassAndStructors(AppleCLPCUserClient, IOUserClient)

extern "C" void fuxi_clpc_consume_window(FuxiClpcWindowHint *out) {
    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (!gPerfControlActive) return;

    out->active = 1u;
    out->bg_cap_enabled = gBgCapEnabled ? 1u : 0u;
    out->wi_enabled = gWiEnabled ? 1u : 0u;
    out->game_mode = __atomic_load_n(&gGameModeActive, __ATOMIC_ACQUIRE) ? 1u : 0u;
    out->dps_active = __atomic_load_n(&gDpsActive, __ATOMIC_ACQUIRE) ? 1u : 0u;
    out->sustained_mode = __atomic_load_n(&gSustainedActive, __ATOMIC_ACQUIRE) ? 1u : 0u;
    out->contextual_lpm = __atomic_load_n(&gContextualLpmActive, __ATOMIC_ACQUIRE) ? 1u : 0u;

    uint64_t cswLatAbs = 0;
    for (unsigned c = 0; c < FUXI_CLPC_CPUS; ++c) {
        const uint32_t cur = __atomic_load_n(&gCpu[c].cur_tier, __ATOMIC_RELAXED);
        const uint32_t win = __atomic_exchange_n(&gCpu[c].win_max_tier, cur, __ATOMIC_ACQ_REL);
        const uint32_t eff = win > cur ? win : cur;
        const unsigned d = fuxi_clpc_cpu_to_domain(c);
        if (eff > out->dom_tier[d]) out->dom_tier[d] = static_cast<uint8_t>(eff);

        const uint64_t lat = __atomic_exchange_n(&gCpu[c].win_max_lat_abs, 0ull, __ATOMIC_RELAXED);
        if (lat > cswLatAbs) cswLatAbs = lat;
    }

    const uint64_t now = mach_absolute_time();
    const uint64_t lastRender = __atomic_load_n(&gLastRenderWiAbs, __ATOMIC_ACQUIRE);
    const uint64_t lastAudio = __atomic_load_n(&gLastAudioWiAbs, __ATOMIC_ACQUIRE);
    out->render_wi_active = (lastRender != 0 && now >= lastRender && (now - lastRender) <= gWiActiveHorizonAbs) ? 1u : 0u;
    out->audio_wi_active = (lastAudio != 0 && now >= lastAudio && (now - lastAudio) <= gWiActiveHorizonAbs) ? 1u : 0u;

    out->wi_util_pm = __atomic_exchange_n(&gWiWinUtilPm, 0u, __ATOMIC_ACQ_REL);
    out->wi_overruns = __atomic_exchange_n(&gWiWinOverruns, 0u, __ATOMIC_ACQ_REL);
    out->audio_overruns = __atomic_exchange_n(&gAudioWinOverruns, 0u, __ATOMIC_ACQ_REL);

    const uint64_t normLatAbs = __atomic_exchange_n(&gMaxNormalLatAbs, 0ull, __ATOMIC_ACQ_REL);
    const uint64_t rtLatAbs = __atomic_exchange_n(&gMaxRtLatAbs, 0ull, __ATOMIC_ACQ_REL);
    out->normal_lat_us = absToMicros(normLatAbs > cswLatAbs ? normLatAbs : cswLatAbs);
    out->rt_lat_us = absToMicros(rtLatAbs);
}

extern "C" void fuxi_clpc_apply_sfi(uint32_t thermal_level, int low_power_mode, int panel_off, int sched_ready) {
    if (!gPerfControlActive || !gSfiEnabled || !sched_ready) return;
    const int gameMode = __atomic_load_n(&gGameModeActive, __ATOMIC_ACQUIRE) ? 1 : 0;
    const FuxiClpcSfiPolicy want = fuxi_clpc_compute_sfi(thermal_level, low_power_mode, gameMode, panel_off);
    if (want.window_us == gAppliedSfi.window_us &&
        want.bg_offtime_us == gAppliedSfi.bg_offtime_us &&
        want.utility_offtime_us == gAppliedSfi.utility_offtime_us) {
        return;
    }
    if (want.window_us == 0ull) {
        (void)sched_perfcontrol_sfi_set_bg_offtime(0ull);
        (void)sched_perfcontrol_sfi_set_utility_offtime(0ull);
        (void)sched_perfcontrol_sfi_set_window(0ull);
    } else {
        (void)sched_perfcontrol_sfi_set_window(want.window_us);
        (void)sched_perfcontrol_sfi_set_bg_offtime(want.bg_offtime_us);
        (void)sched_perfcontrol_sfi_set_utility_offtime(want.utility_offtime_us);
    }
    gAppliedSfi = want;
    __atomic_fetch_add(&native_clpc_stats[6], 1, __ATOMIC_RELAXED);
}

extern "C" void fuxi_clpc_reset_sfi(void) {
    if (!gPerfControlActive || !gSfiEnabled) return;
    if (gAppliedSfi.window_us == 0ull && gAppliedSfi.bg_offtime_us == 0ull && gAppliedSfi.utility_offtime_us == 0ull) {
        return;
    }
    (void)sched_perfcontrol_sfi_set_bg_offtime(0ull);
    (void)sched_perfcontrol_sfi_set_utility_offtime(0ull);
    (void)sched_perfcontrol_sfi_set_window(0ull);
    gAppliedSfi = {0ull, 0ull, 0ull};
    __atomic_fetch_add(&native_clpc_stats[6], 1, __ATOMIC_RELAXED);
}

extern "C" uint32_t fuxi_clpc_game_mode_active(void) {
    return __atomic_load_n(&gGameModeActive, __ATOMIC_ACQUIRE);
}

extern "C" void fuxi_clpc_gpu_hint(FuxiClpcGpuHint *out) {
    if (!out) return;
    memset(out, 0, sizeof(*out));
    out->game_mode = __atomic_load_n(&gGameModeActive, __ATOMIC_ACQUIRE) ? 1u : 0u;
    out->sustained_mode = __atomic_load_n(&gSustainedActive, __ATOMIC_ACQUIRE) ? 1u : 0u;
    out->contextual_lpm = __atomic_load_n(&gContextualLpmActive, __ATOMIC_ACQUIRE) ? 1u : 0u;
    out->dps_active = __atomic_load_n(&gDpsActive, __ATOMIC_ACQUIRE) ? 1u : 0u;
    if (gPerfControlActive && gWiEnabled) {
        const uint64_t now = mach_absolute_time();
        const uint64_t lastPress = __atomic_load_n(&gLastRenderWiPressureAbs, __ATOMIC_ACQUIRE);
        if (lastPress != 0ull && now >= lastPress && (now - lastPress) <= gWiActiveHorizonAbs) {
            out->wi_deadline_pressure = 1u;
        }
    }
}

extern "C" void fuxi_clpc_probe(void) {
    if (native_clpc_stats[0] != 0) return;
    unsigned enabled = 1, sfiEn = 1, bgCapEn = 1, wiEn = 1;
    PE_parse_boot_argn("clpc", &enabled, sizeof(enabled));
    PE_parse_boot_argn("clpc-sfi", &sfiEn, sizeof(sfiEn));
    PE_parse_boot_argn("clpc-bg-cap", &bgCapEn, sizeof(bgCapEn));
    PE_parse_boot_argn("clpc-wi", &wiEn, sizeof(wiEn));
    if (!enabled) return;

    gSfiEnabled = (sfiEn != 0);
    gBgCapEnabled = (bgCapEn != 0);
    gWiEnabled = (wiEn != 0);
    nanoseconds_to_absolutetime(120000000ull, &gWiActiveHorizonAbs);
    fuxi_clpc_user_init(&gUserState);
    for (unsigned c = 0; c < FUXI_CLPC_CPUS; ++c) {
        gCpu[c].cur_tier = FUXI_CLPC_TIER_NORMAL;
        gCpu[c].win_max_tier = FUXI_CLPC_TIER_NORMAL;
        gCpu[c].win_max_lat_abs = 0;
        gCpu[c].csw_count = 0;
    }

    gUserLock = IOLockAlloc();
    if (!gUserLock) {
        native_clpc_stats[0] = -2;
        return;
    }

    // 1. Register native XNU sched_perfcontrol callbacks (VERSION_8, zero per-thread state).
    struct sched_perfcontrol_callbacks cbs = {};
    cbs.version = SCHED_PERFCONTROL_CALLBACKS_VERSION_8;
    cbs.max_runnable_latency = clpcMaxRunnableLatency;
    cbs.work_interval_notify = clpcWorkIntervalNotify;
    cbs.thread_group_init = clpcThreadGroupInit;
    cbs.thread_group_deinit = clpcThreadGroupDeinit;
    cbs.csw = clpcCsw;
    cbs.state_update = clpcStateUpdate;
    cbs.thread_group_flags_update = clpcThreadGroupFlagsUpdate;
    sched_perfcontrol_register_callbacks(&cbs, 0);
    gPerfControlActive = true;
    native_clpc_stats[0] = 1;

    // 2. Publish AppleCLPC + AppleCLPCUserClient only if no Apple CLPC kext claimed those class names.
    static const char *const kClassNames[2] = {"AppleCLPC", "AppleCLPCUserClient"};
    for (const char *name : kClassNames) {
        const OSSymbol *sym = OSSymbol::withCString(name);
        const bool taken = sym && OSMetaClass::getMetaClassWithName(sym);
        OSSafeReleaseNULL(sym);
        if (taken) {
            IOLog("[fuxi-clpc] sched_perfcontrol registered (existing %s kept)\n", name);
            return;
        }
    }
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        native_clpc_stats[0] = -10;
        return;
    }
    fuxi_clpc_static_init();
    if (OSMetaClass::postModLoad(handle)) {
        native_clpc_stats[0] = -11;
        return;
    }
    AppleCLPC *svc = OSTypeAlloc(AppleCLPC);
    if (!svc || !svc->init()) {
        OSSafeReleaseNULL(svc);
        native_clpc_stats[0] = -3;
        return;
    }
    if (!svc->attach(IOService::getPlatform())) {
        svc->release();
        native_clpc_stats[0] = -4;
        return;
    }
    if (!svc->start(IOService::getPlatform()) || !svc->publish()) {
        svc->detach(IOService::getPlatform());
        svc->release();
        native_clpc_stats[0] = -4;
        return;
    }
    svc->release();
    native_clpc_stats[0] = 2;
    IOLog("[fuxi-clpc] registered XNU perfcontrol v8 + AppleCLPCv3 (sfi=%u bg_cap=%u wi=%u)\n",
          gSfiEnabled ? 1u : 0u, gBgCapEnabled ? 1u : 0u, gWiEnabled ? 1u : 0u);
}
