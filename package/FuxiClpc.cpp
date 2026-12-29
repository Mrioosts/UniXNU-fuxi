// SPDX-License-Identifier: BSD-2-Clause-Patent
// Native Apple CLPC / XNU perfcontrol bridge for Xiaomi 13 (fuxi, SM8550, iOS 27 V57AP).
//
// Bridges real Apple iOS 27 resource scheduling onto SM8550 hardware:
//   1. Registers XNU sched_perfcontrol_register_callbacks(VERSION_8) to receive real-time
//      per-CPU QoS class transitions and per-domain scheduling latencies (csw/state_update),
//      CoreAnimation/UIKit/Audio WorkInterval frame-deadline notifications (work_interval_notify),
//      and ThreadGroup lifecycle/flags events. Matches stock V57AP AppleT8150CLPC by leaving
//      max_runnable_latency NULL (avoiding cross-cluster E->P latency pollution).
//   2. Drives XNU Selective Forced Idle (sched_perfcontrol_sfi_*) under thermal pressure,
//      Low Power Mode, and Game Mode.
//   3. Publishes AppleCLPC (#clpc-version=2, LowPowerMode, ContextualPowerMode, setProperties for
//      package_target_1s/package_target_100ms) + AppleCLPCUserClient matching the V57AP
//      AppleT8150CLPC 10-selector ABI and privilege table [2, 1, 3, 0, 3, 4, 6, 3, 3, 7]:
//      - sel 1: unrestricted ABI version (3)
//      - sel 2 & sel 8: power/thermal budgets in mW (capping CPU/GPU ceilings, released on close)
//      - sel 4: system modes 1..11 forwarding scalarInput[2..5] (Mode 2 = refcounted Game Mode,
//               Mode 3 = Sustained dev/auto, Mode 7 {1,2,4,8,16} DPS cap, Mode 10/11 direct scIn[2])
//      - sel 5: 32-byte config fingerprint
//      - sel 9: global ContextualPowerMode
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
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSCollectionIterator.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSSymbol.h>
#include <kern/clock.h>
#include <kern/task.h>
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
void fuxi_clpc_power_budget_limits(uint32_t *cpu_budget_mw_out,
                                   uint32_t *gpu_budget_mw_out,
                                   uint8_t *gpu_max_level_out);
void fuxi_cpufreq_wake(void) __attribute__((weak_import));
void fuxi_gpu_dcvs_wake(void) __attribute__((weak_import));
void sheng_gpu_note_display_wait(void) __attribute__((weak_import));

// Diagnostic counters:
// [0] state (0 off, 1 perfcontrol registered, 2 perfcontrol + AppleCLPC published, negative error)
// [1] total work_interval_notify calls (render + audio)
// [2] render WorkInterval overruns (finish > deadline)
// [3] audio WorkInterval overruns
// [4] AppleCLPCUserClient opens
// [5] AppleCLPCUserClient mode/budget/property calls accepted
// [6] SFI policy updates applied
// [7] active Mode 2 Game Mode claimant count
volatile int32_t native_clpc_stats[8];
}

namespace {
// Cache-line isolated per-CPU state so csw/state_update never bounce cache lines across cores.
struct alignas(64) CpuClpcSlot {
    volatile uint32_t cur_tier;
    volatile uint32_t win_max_tier;
    volatile uint64_t win_max_norm_lat_abs;
    volatile uint64_t win_max_rt_lat_abs;
    volatile uint64_t csw_count;
};

CpuClpcSlot gCpu[FUXI_CLPC_CPUS];

// Lock-free WorkInterval telemetry shared between XNU callouts and CpuFreqProbe.
volatile uint64_t gLastRenderWiAbs = 0;
volatile uint64_t gLastRenderWiPressureAbs = 0;
volatile uint64_t gLastAudioWiAbs = 0;
volatile uint32_t gWiWinUtilPm = 0;
volatile uint32_t gWiWinOverruns = 0;
volatile uint32_t gAudioWinOverruns = 0;

uint64_t gWiActiveHorizonAbs = 0; // 120 ms in mach_absolute_time units
bool gPerfControlActive = false;
bool gSfiEnabled = true;
bool gBgCapEnabled = true;
bool gWiEnabled = true;

// SFI applied state, serialized across governorThread (apply_sfi) and IOPM sleep thread (reset_sfi).
IOLock *gSfiLock = nullptr;
FuxiClpcSfiPolicy gAppliedSfi = {0ull, 0ull, 0ull};

// AppleCLPC service instance & UserClient protected mode/budget state.
// Lock order (if nested): gPowerApplyLock -> gUserLock.
IOService *gClpcService = nullptr;
IOLock *gUserLock = nullptr;
IOLock *gPowerApplyLock = nullptr;
FuxiClpcUserState gUserState;
volatile uint32_t gGameModeActive = 0;    // CPU game mode (cleared when scIn[2] & 1)
volatile uint32_t gGameModeRequested = 0; // AGXAccelerator / requested game mode (val & 1)
volatile uint32_t gDpsActive = 0;
volatile uint32_t gSustainedActive = 0;
volatile uint32_t gContextualLpmActive = 0;
volatile uint32_t gActiveCpuBudgetMw = 0;
volatile uint32_t gActiveGpuBudgetMw = 0;
volatile uint32_t gActivePkgBudgetMw = 0;

static inline void atomicMaxU32(volatile uint32_t *dst, uint32_t val) {
    uint32_t cur = __atomic_load_n(dst, __ATOMIC_RELAXED);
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

// ---- XNU sched_perfcontrol callbacks (interrupts disabled for csw/state_update/tg!) ----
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
    const uint32_t pclass = static_cast<uint32_t>(oncore->perfctl_class);
    const uint32_t tier = fuxi_clpc_class_to_tier(pclass);
    __atomic_store_n(&slot.cur_tier, tier, __ATOMIC_RELAXED);
    if (tier > __atomic_load_n(&slot.win_max_tier, __ATOMIC_RELAXED)) {
        __atomic_store_n(&slot.win_max_tier, tier, __ATOMIC_RELAXED);
    }
    if (tier >= FUXI_CLPC_TIER_NORMAL && oncore->scheduling_latency_at_same_basepri > 0) {
        const uint64_t lat = oncore->scheduling_latency_at_same_basepri;
        if (pclass == FUXI_PCL_REALTIME) {
            if (lat > __atomic_load_n(&slot.win_max_rt_lat_abs, __ATOMIC_RELAXED)) {
                __atomic_store_n(&slot.win_max_rt_lat_abs, lat, __ATOMIC_RELAXED);
            }
        } else {
            if (lat > __atomic_load_n(&slot.win_max_norm_lat_abs, __ATOMIC_RELAXED)) {
                __atomic_store_n(&slot.win_max_norm_lat_abs, lat, __ATOMIC_RELAXED);
            }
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

void syncUserStateAtomicsLocked() {
    __atomic_store_n(&gGameModeActive, gUserState.game_mode_count > 0u ? 1u : 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gGameModeRequested, gUserState.game_mode_requested ? 1u : 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gDpsActive, gUserState.modes[FUXI_CLPC_MODE_7] ? 1u : 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gSustainedActive, gUserState.modes[FUXI_CLPC_MODE_SUSTAINED] ? 1u : 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gContextualLpmActive, gUserState.contextual_global ? 1u : 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gActiveCpuBudgetMw, gUserState.active_cpu_budget_mw, __ATOMIC_RELEASE);
    __atomic_store_n(&gActiveGpuBudgetMw, gUserState.active_gpu_budget_mw, __ATOMIC_RELEASE);
    __atomic_store_n(&gActivePkgBudgetMw, gUserState.active_pkg_budget_mw, __ATOMIC_RELEASE);
    __atomic_store_n(&native_clpc_stats[7], static_cast<int32_t>(gUserState.game_mode_count), __ATOMIC_RELAXED);
}

// Serialize ShengPowerPolicy updates against concurrent sel 4 LPM/HiP transitions without calling
// backlight/power callbacks under gUserLock.
void applyPowerPolicyMode() {
    if (!gPowerApplyLock || !gUserLock || !&sheng_power_policy_set_mode) return;
    IOLockLock(gPowerApplyLock);
    IOLockLock(gUserLock);
    const uint32_t latestMode = fuxi_clpc_effective_power_mode(&gUserState);
    IOLockUnlock(gUserLock);
    sheng_power_policy_set_mode(latestMode, 0);
    IOLockUnlock(gPowerApplyLock);
}
}  // namespace

// ---- Native AppleCLPC + AppleCLPCUserClient (V57AP AppleT8150CLPC 10-selector ABI) ----
class AppleCLPC : public IOService {
    OSDeclareDefaultStructors(AppleCLPC)
public:
    bool publish() {
        setProperty("IOUserClientClass", "AppleCLPCUserClient");
        setProperty("#clpc-version", static_cast<unsigned long long>(FUXI_CLPC_PROP_VERSION), 32);
        setProperty("LowPowerMode", kOSBooleanFalse);
        setProperty("ContextualPowerMode", kOSBooleanFalse);
        registerService();
        return true;
    }

    // Stock V57AP AppleCLPC::setProperties (0xfffffe00097e1508 -> 0x097eafa8):
    // root-only dictionary supporting package_target_1s and package_target_100ms (mW).
    IOReturn setProperties(OSObject *properties) override {
        if (IOUserClient::clientHasPrivilege(current_task(), kIOClientPrivilegeAdministrator) != kIOReturnSuccess) {
            return kIOReturnNotPrivileged;
        }
        OSDictionary *dict = OSDynamicCast(OSDictionary, properties);
        if (!dict) return kIOReturnBadArgument;
        if (!gUserLock) return kIOReturnNotReady;

        bool has1s = false;
        bool has100ms = false;
        uint64_t val1s = 0;
        uint64_t val100ms = 0;
        OSNumber *num1s = nullptr;
        OSNumber *num100ms = nullptr;

        OSCollectionIterator *iter = OSCollectionIterator::withCollection(dict);
        if (!iter) return kIOReturnNoMemory;
        IOReturn rc = kIOReturnSuccess;
        while (OSObject *rawKey = iter->getNextObject()) {
            const OSSymbol *key = OSDynamicCast(OSSymbol, rawKey);
            if (!key) {
                rc = kIOReturnBadArgument;
                break;
            }
            const char *name = key->getCStringNoCopy();
            OSObject *obj = dict->getObject(key);
            if (!name || !obj) {
                rc = kIOReturnBadArgument;
                break;
            }
            if (strcmp(name, "package_target_1s") == 0) {
                OSNumber *num = OSDynamicCast(OSNumber, obj);
                if (!num || !fuxi_clpc_power_budget_mw_valid(num->unsigned64BitValue())) {
                    rc = kIOReturnBadArgument;
                    break;
                }
                has1s = true;
                val1s = num->unsigned64BitValue();
                num1s = num;
            } else if (strcmp(name, "package_target_100ms") == 0) {
                OSNumber *num = OSDynamicCast(OSNumber, obj);
                if (!num || !fuxi_clpc_power_budget_mw_valid(num->unsigned64BitValue())) {
                    rc = kIOReturnBadArgument;
                    break;
                }
                has100ms = true;
                val100ms = num->unsigned64BitValue();
                num100ms = num;
            } else {
                // Match V57AP AppleCLPC::setProperties (0x097e156c): skip unknown keys and return success.
                continue;
            }
        }
        iter->release();
        if (rc != kIOReturnSuccess) return rc;
        if (!has1s && !has100ms) return kIOReturnSuccess;

        IOLockLock(gUserLock);
        if (has1s) (void)fuxi_clpc_user_set_package_target(&gUserState, 0, val1s);
        if (has100ms) (void)fuxi_clpc_user_set_package_target(&gUserState, 1, val100ms);
        syncUserStateAtomicsLocked();
        __atomic_fetch_add(&native_clpc_stats[5], 1, __ATOMIC_RELAXED);
        IOLockUnlock(gUserLock);

        if (has1s && num1s) setProperty("package_target_1s", num1s);
        if (has100ms && num100ms) setProperty("package_target_100ms", num100ms);
        if (&fuxi_cpufreq_wake) fuxi_cpufreq_wake();
        if (&fuxi_gpu_dcvs_wake) fuxi_gpu_dcvs_wake();
        return kIOReturnSuccess;
    }
};
OSDefineMetaClassAndStructors(AppleCLPC, IOService)

class AppleCLPCUserClient : public IOUserClient {
    OSDeclareDefaultStructors(AppleCLPCUserClient)
    FuxiClpcClientPrivs privs = {};
    int clientSlot = -1;

    static bool checkEntitlement(task_t task, const char *key) {
        if (!task || !key) return false;
        OSObject *ent = copyClientEntitlement(task, key);
        OSBoolean *flag = OSDynamicCast(OSBoolean, ent);
        const bool ok = flag && flag->isTrue();
        OSSafeReleaseNULL(ent);
        return ok;
    }

    void releaseClientSlot() {
        if (!gUserLock) return;
        int changed = 0;
        IOLockLock(gUserLock);
        if (clientSlot >= 0) {
            changed = fuxi_clpc_user_client_release(&gUserState, clientSlot);
            clientSlot = -1;
            if (changed) syncUserStateAtomicsLocked();
        }
        IOLockUnlock(gUserLock);
        if (changed) {
            if (&fuxi_cpufreq_wake) fuxi_cpufreq_wake();
            if (&fuxi_gpu_dcvs_wake) fuxi_gpu_dcvs_wake();
        }
    }

    static IOReturn sUnsupported(OSObject *, void *, IOExternalMethodArguments *) {
        return kIOReturnUnsupported;
    }

    static IOReturn sVersion(OSObject *, void *, IOExternalMethodArguments *args) {
        if (!args || args->scalarOutputCount < 1u) return kIOReturnBadArgument;
        args->scalarOutput[0] = FUXI_CLPC_ABI_VERSION;
        return kIOReturnSuccess;
    }

    static IOReturn sConfigHash(OSObject *, void *, IOExternalMethodArguments *args) {
        if (!args || args->scalarOutputCount < 4u) return kIOReturnBadArgument;
        // Stock V57AP AppleT8150CLPC 32-byte config fingerprint (0xfffffe00077a7a92).
        args->scalarOutput[0] = 0xefed8b7f1de6f953ULL;
        args->scalarOutput[1] = 0x6c466f5efdcf6631ULL;
        args->scalarOutput[2] = 0x0e000ff83e94e41cULL;
        args->scalarOutput[3] = 0x49185a7b077aeb3aULL;
        return kIOReturnSuccess;
    }

    static IOReturn sPowerBudget(OSObject *target, void *ref, IOExternalMethodArguments *args) {
        AppleCLPCUserClient *client = static_cast<AppleCLPCUserClient *>(target);
        const int isSel8 = static_cast<int>(reinterpret_cast<uintptr_t>(ref));
        if (!gUserLock || !client || !args) return kIOReturnNotReady;
        const bool willApply = (isSel8 != 0) || (args->scalarInput[2] == FUXI_CLPC_BUDGET_SEL2_APPLY);
        IOLockLock(gUserLock);
        // Never fall back to global standalone_* slots for UserClient claims: allocate a tracked
        // per-client slot lazily only when a claim will actually be stored so clientClose()/stop()
        // always releases every budget claim with zero leaks and ignored sel 2 calls consume no slots.
        bool allocatedSlot = false;
        if (willApply && client->clientSlot < 0) {
            client->clientSlot = fuxi_clpc_user_client_alloc(&gUserState);
            if (client->clientSlot < 0) {
                IOLockUnlock(gUserLock);
                return kIOReturnNoResources;
            }
            allocatedSlot = true;
        }
        const int rc = fuxi_clpc_user_handle_power_budget(
            &gUserState, client->clientSlot, isSel8,
            args->scalarInput[0], args->scalarInput[1], args->scalarInput[2]);
        if (rc == 0) {
            if (willApply) {
                syncUserStateAtomicsLocked();
            }
            __atomic_fetch_add(&native_clpc_stats[5], 1, __ATOMIC_RELAXED);
        } else if (allocatedSlot) {
            (void)fuxi_clpc_user_client_release(&gUserState, client->clientSlot);
            client->clientSlot = -1;
        }
        IOLockUnlock(gUserLock);
        if (rc == -2) return kIOReturnUnsupported;
        if (rc != 0) return kIOReturnBadArgument;
        if (willApply) {
            if (&fuxi_cpufreq_wake) fuxi_cpufreq_wake();
            if (&fuxi_gpu_dcvs_wake) fuxi_gpu_dcvs_wake();
        }
        return kIOReturnSuccess;
    }

    static IOReturn sSystemMode(OSObject *target, void *, IOExternalMethodArguments *args) {
        AppleCLPCUserClient *client = static_cast<AppleCLPCUserClient *>(target);
        if (!gUserLock || !client || !args) return kIOReturnNotReady;
        const uint64_t aux[4] = {
            args->scalarInput[2],
            args->scalarInput[3],
            args->scalarInput[4],
            args->scalarInput[5],
        };
        uint64_t outVal = 0;
        bool updatePowerPolicy = false;
        bool updateLpmProp = false;
        bool lpmVal = false;
        bool notifyCpu = false;
        bool notifyGpu = false;
        IOLockLock(gUserLock);
        const uint64_t reqMode = args->scalarInput[0];
        const uint64_t reqFlags = args->scalarInput[1];
        const bool isGameModeSet = (reqMode == FUXI_CLPC_MODE_GAME_MODE && (reqFlags & 1ull) == 0ull);
        if (isGameModeSet && client->clientSlot < 0) {
            const uint8_t wantVal = static_cast<uint8_t>((reqFlags >> 1) & 1ull);
            if (!wantVal) {
                // Client has never claimed a slot; clearing Mode 2 is a no-op that returns live state.
                outVal = static_cast<uint64_t>(gUserState.game_mode_requested & 1u);
                __atomic_fetch_add(&native_clpc_stats[5], 1, __ATOMIC_RELAXED);
                IOLockUnlock(gUserLock);
                args->scalarOutput[0] = outVal & 1ull;
                return kIOReturnSuccess;
            }
            client->clientSlot = fuxi_clpc_user_client_alloc(&gUserState);
            if (client->clientSlot < 0) {
                IOLockUnlock(gUserLock);
                return kIOReturnNoResources;
            }
        }
        const int rc = fuxi_clpc_user_handle_mode_ex(
            &gUserState, client->clientSlot, reqMode, reqFlags, aux, &outVal);
        if (rc == 0) {
            syncUserStateAtomicsLocked();
            __atomic_fetch_add(&native_clpc_stats[5], 1, __ATOMIC_RELAXED);
            if ((args->scalarInput[1] & 1ull) == 0ull) {
                const uint64_t mode = args->scalarInput[0];
                if (mode == FUXI_CLPC_MODE_LOW_POWER || mode == FUXI_CLPC_MODE_HIGH_POWER) {
                    updatePowerPolicy = true;
                    notifyCpu = true;
                    notifyGpu = true;
                    if (mode == FUXI_CLPC_MODE_LOW_POWER) {
                        updateLpmProp = true;
                        lpmVal = (gUserState.modes[FUXI_CLPC_MODE_LOW_POWER] != 0u);
                    }
                } else if (mode == FUXI_CLPC_MODE_GAME_MODE || mode == FUXI_CLPC_MODE_SUSTAINED ||
                           mode == FUXI_CLPC_MODE_7) {
                    notifyCpu = true;
                    notifyGpu = true;
                } else if (mode == FUXI_CLPC_MODE_ASSISTANT ||
                           mode == FUXI_CLPC_MODE_LPM_SUBTIER) {
                    notifyCpu = true;
                }
            }
        }
        IOLockUnlock(gUserLock);
        if (rc == -2) return kIOReturnUnsupported;
        if (rc != 0) return kIOReturnBadArgument;
        args->scalarOutput[0] = outVal & 1ull;
        if (updateLpmProp) {
            if (IOService *svc = __atomic_load_n(&gClpcService, __ATOMIC_ACQUIRE)) {
                svc->setProperty("LowPowerMode", lpmVal ? kOSBooleanTrue : kOSBooleanFalse);
            }
        }
        if (updatePowerPolicy) applyPowerPolicyMode();
        if (notifyCpu && &fuxi_cpufreq_wake) fuxi_cpufreq_wake();
        if (notifyGpu && &fuxi_gpu_dcvs_wake) fuxi_gpu_dcvs_wake();
        return kIOReturnSuccess;
    }

    static IOReturn sContextualMode(OSObject *, void *, IOExternalMethodArguments *args) {
        if (!gUserLock || !args) return kIOReturnNotReady;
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
            if (IOService *svc = __atomic_load_n(&gClpcService, __ATOMIC_ACQUIRE)) {
                svc->setProperty("ContextualPowerMode", outVal ? kOSBooleanTrue : kOSBooleanFalse);
            }
            if (&fuxi_cpufreq_wake) fuxi_cpufreq_wake();
            if (&fuxi_gpu_dcvs_wake) fuxi_gpu_dcvs_wake();
        }
        return kIOReturnSuccess;
    }

public:
    bool initWithTask(task_t task, void *security, UInt32 type) override {
        if (!IOUserClient::initWithTask(task, security, type)) return false;
        privs.has_analysis = checkEntitlement(task, "com.apple.private.clpc.analysis") ? 1u : 0u;
        privs.has_policy = checkEntitlement(task, "com.apple.private.clpc.policy") ? 1u : 0u;
        privs.has_reporting = checkEntitlement(task, "com.apple.private.clpc.reporting") ? 1u : 0u;
        privs.has_seeding = checkEntitlement(task, "com.apple.private.clpc.seeding") ? 1u : 0u;
        privs.has_root = (clientHasPrivilege(security, kIOClientPrivilegeAdministrator) == kIOReturnSuccess) ? 1u : 0u;
        clientSlot = -1;
        return true;
    }

    bool start(IOService *provider) override {
        if (!OSDynamicCast(AppleCLPC, provider) || !IOUserClient::start(provider)) return false;
        setProperty(kIOUserClientDefaultLockingKey, kOSBooleanTrue);
        // Tracked clientSlot is allocated lazily on the first per-client claim (Mode 2 / power budget)
        // so read-only getVersion/configHash/ContextualPowerMode clients never starve claim slots.
        clientSlot = -1;
        __atomic_fetch_add(&native_clpc_stats[4], 1, __ATOMIC_RELAXED);
        return true;
    }

    void stop(IOService *provider) override {
        releaseClientSlot();
        IOUserClient::stop(provider);
    }

    IOReturn clientClose() override {
        releaseClientSlot();
        terminate();
        return kIOReturnSuccess;
    }

    // Exact V57AP AppleT8150CLPC 10-selector dispatch table and privilege checks
    // (0xfffffe00077a7a88 -> [2, 1, 3, 0, 3, 4, 6, 3, 3, 7]).
    IOReturn externalMethod(uint32_t selector,
                            IOExternalMethodArguments *args,
                            IOExternalMethodDispatch *,
                            OSObject *,
                            void *) override {
        static const IOExternalMethodDispatch kMethods[FUXI_CLPC_SELECTORS] = {
            {&AppleCLPCUserClient::sUnsupported,    0, kIOUCVariableStructureSize, 0, kIOUCVariableStructureSize},
            {&AppleCLPCUserClient::sVersion,        0, 0, 1, 0},
            {&AppleCLPCUserClient::sPowerBudget,    3, 0, 0, 0},
            {&AppleCLPCUserClient::sUnsupported,    3, 0, 1, 0},
            {&AppleCLPCUserClient::sSystemMode,     6, 0, 1, 0},
            {&AppleCLPCUserClient::sConfigHash,     0, 0, 4, 0},
            {&AppleCLPCUserClient::sUnsupported,    0, 0, 0, kIOUCVariableStructureSize},
            {&AppleCLPCUserClient::sUnsupported,    0, 0, 0, kIOUCVariableStructureSize},
            {&AppleCLPCUserClient::sPowerBudget,    3, 0, 0, 0},
            {&AppleCLPCUserClient::sContextualMode, 6, 0, 1, 0},
        };
        if (selector >= FUXI_CLPC_SELECTORS) return kIOReturnUnsupported;
        if (!fuxi_clpc_selector_allowed(selector, &privs)) return kIOReturnNotPrivileged;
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

    uint64_t domNormLatAbs[FUXI_CLPC_DOMAINS] = {0ull, 0ull, 0ull};
    uint64_t domRtLatAbs[FUXI_CLPC_DOMAINS] = {0ull, 0ull, 0ull};
    for (unsigned c = 0; c < FUXI_CLPC_CPUS; ++c) {
        const uint32_t cur = __atomic_load_n(&gCpu[c].cur_tier, __ATOMIC_RELAXED);
        const uint32_t win = __atomic_exchange_n(&gCpu[c].win_max_tier, cur, __ATOMIC_ACQ_REL);
        const uint32_t eff = win > cur ? win : cur;
        const unsigned d = fuxi_clpc_cpu_to_domain(c);
        if (eff > out->dom_tier[d]) out->dom_tier[d] = static_cast<uint8_t>(eff);

        const uint64_t nlat = __atomic_exchange_n(&gCpu[c].win_max_norm_lat_abs, 0ull, __ATOMIC_RELAXED);
        if (nlat > domNormLatAbs[d]) domNormLatAbs[d] = nlat;
        const uint64_t rlat = __atomic_exchange_n(&gCpu[c].win_max_rt_lat_abs, 0ull, __ATOMIC_RELAXED);
        if (rlat > domRtLatAbs[d]) domRtLatAbs[d] = rlat;
    }

    out->dom_lat_valid = 1u;
    uint32_t maxPnormUs = 0u;
    uint32_t maxPrtUs = 0u;
    for (unsigned d = 0; d < FUXI_CLPC_DOMAINS; ++d) {
        out->dom_normal_lat_us[d] = absToMicros(domNormLatAbs[d]);
        out->dom_rt_lat_us[d] = absToMicros(domRtLatAbs[d]);
        if (d > 0u) {
            if (out->dom_normal_lat_us[d] > maxPnormUs) maxPnormUs = out->dom_normal_lat_us[d];
            if (out->dom_rt_lat_us[d] > maxPrtUs) maxPrtUs = out->dom_rt_lat_us[d];
        }
    }
    out->normal_lat_us = maxPnormUs;
    out->rt_lat_us = maxPrtUs;

    out->cpu_budget_mw = __atomic_load_n(&gActiveCpuBudgetMw, __ATOMIC_ACQUIRE);
    out->gpu_budget_mw = __atomic_load_n(&gActiveGpuBudgetMw, __ATOMIC_ACQUIRE);
    out->pkg_budget_mw = __atomic_load_n(&gActivePkgBudgetMw, __ATOMIC_ACQUIRE);

    const uint64_t now = mach_absolute_time();
    const uint64_t lastRender = __atomic_load_n(&gLastRenderWiAbs, __ATOMIC_ACQUIRE);
    const uint64_t lastAudio = __atomic_load_n(&gLastAudioWiAbs, __ATOMIC_ACQUIRE);
    out->render_wi_active = (lastRender != 0 && now >= lastRender && (now - lastRender) <= gWiActiveHorizonAbs) ? 1u : 0u;
    out->audio_wi_active = (lastAudio != 0 && now >= lastAudio && (now - lastAudio) <= gWiActiveHorizonAbs) ? 1u : 0u;

    out->wi_util_pm = __atomic_exchange_n(&gWiWinUtilPm, 0u, __ATOMIC_ACQ_REL);
    out->wi_overruns = __atomic_exchange_n(&gWiWinOverruns, 0u, __ATOMIC_ACQ_REL);
    out->audio_overruns = __atomic_exchange_n(&gAudioWinOverruns, 0u, __ATOMIC_ACQ_REL);
}

extern "C" void fuxi_clpc_apply_sfi(uint32_t thermal_level, int low_power_mode, int panel_off, int sched_ready) {
    if (!gPerfControlActive || !gSfiEnabled || !sched_ready || !gSfiLock) return;
    const int gameMode = __atomic_load_n(&gGameModeActive, __ATOMIC_ACQUIRE) ? 1 : 0;
    const FuxiClpcSfiPolicy want = fuxi_clpc_compute_sfi(thermal_level, low_power_mode, gameMode, panel_off);
    IOLockLock(gSfiLock);
    if (want.window_us == gAppliedSfi.window_us &&
        want.bg_offtime_us == gAppliedSfi.bg_offtime_us &&
        want.utility_offtime_us == gAppliedSfi.utility_offtime_us) {
        IOLockUnlock(gSfiLock);
        return;
    }
    if (want.window_us == 0ull) {
        (void)sched_perfcontrol_sfi_set_bg_offtime(0ull);
        (void)sched_perfcontrol_sfi_set_utility_offtime(0ull);
        (void)sched_perfcontrol_sfi_set_window(0ull);
    } else {
        // Match V57AP 0x09801bd8: program class offtimes BEFORE enabling/updating the SFI window.
        (void)sched_perfcontrol_sfi_set_bg_offtime(want.bg_offtime_us);
        (void)sched_perfcontrol_sfi_set_utility_offtime(want.utility_offtime_us);
        (void)sched_perfcontrol_sfi_set_window(want.window_us);
    }
    gAppliedSfi = want;
    IOLockUnlock(gSfiLock);
    __atomic_fetch_add(&native_clpc_stats[6], 1, __ATOMIC_RELAXED);
}

extern "C" void fuxi_clpc_reset_sfi(void) {
    if (!gPerfControlActive || !gSfiEnabled || !gSfiLock) return;
    IOLockLock(gSfiLock);
    if (gAppliedSfi.window_us == 0ull && gAppliedSfi.bg_offtime_us == 0ull && gAppliedSfi.utility_offtime_us == 0ull) {
        IOLockUnlock(gSfiLock);
        return;
    }
    (void)sched_perfcontrol_sfi_set_bg_offtime(0ull);
    (void)sched_perfcontrol_sfi_set_utility_offtime(0ull);
    (void)sched_perfcontrol_sfi_set_window(0ull);
    gAppliedSfi = {0ull, 0ull, 0ull};
    IOLockUnlock(gSfiLock);
    __atomic_fetch_add(&native_clpc_stats[6], 1, __ATOMIC_RELAXED);
}

extern "C" uint32_t fuxi_clpc_game_mode_active(void) {
    return __atomic_load_n(&gGameModeActive, __ATOMIC_ACQUIRE);
}

extern "C" void fuxi_clpc_gpu_hint(FuxiClpcGpuHint *out) {
    if (!out) return;
    memset(out, 0, sizeof(*out));
    // Match V57AP 0x097f49a4: AGXAccelerator receives Mode 2 requested state (val & 1)
    // even when scIn[2] & 1 clears CPU game mode.
    out->game_mode = __atomic_load_n(&gGameModeRequested, __ATOMIC_ACQUIRE) ? 1u : 0u;
    out->sustained_mode = __atomic_load_n(&gSustainedActive, __ATOMIC_ACQUIRE) ? 1u : 0u;
    out->contextual_lpm = __atomic_load_n(&gContextualLpmActive, __ATOMIC_ACQUIRE) ? 1u : 0u;
    out->dps_active = __atomic_load_n(&gDpsActive, __ATOMIC_ACQUIRE) ? 1u : 0u;
    const uint32_t gpuMw = __atomic_load_n(&gActiveGpuBudgetMw, __ATOMIC_ACQUIRE);
    out->gpu_budget_mw = gpuMw;
    out->gpu_budget_max_level = fuxi_clpc_power_budget_gpu_max_level(gpuMw);
    if (gPerfControlActive && gWiEnabled) {
        const uint64_t now = mach_absolute_time();
        const uint64_t lastPress = __atomic_load_n(&gLastRenderWiPressureAbs, __ATOMIC_ACQUIRE);
        if (lastPress != 0ull && now >= lastPress && (now - lastPress) <= gWiActiveHorizonAbs) {
            out->wi_deadline_pressure = 1u;
        }
    }
}

extern "C" void fuxi_clpc_power_budget_limits(uint32_t *cpu_budget_mw_out,
                                              uint32_t *gpu_budget_mw_out,
                                              uint8_t *gpu_max_level_out) {
    const uint32_t cpuMw = __atomic_load_n(&gActiveCpuBudgetMw, __ATOMIC_ACQUIRE);
    const uint32_t gpuMw = __atomic_load_n(&gActiveGpuBudgetMw, __ATOMIC_ACQUIRE);
    if (cpu_budget_mw_out) *cpu_budget_mw_out = cpuMw;
    if (gpu_budget_mw_out) *gpu_budget_mw_out = gpuMw;
    if (gpu_max_level_out) *gpu_max_level_out = fuxi_clpc_power_budget_gpu_max_level(gpuMw);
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
        gCpu[c].cur_tier = FUXI_CLPC_INIT_TIER;
        gCpu[c].win_max_tier = FUXI_CLPC_INIT_TIER;
        gCpu[c].win_max_norm_lat_abs = 0;
        gCpu[c].win_max_rt_lat_abs = 0;
        gCpu[c].csw_count = 0;
    }

    gUserLock = IOLockAlloc();
    gPowerApplyLock = IOLockAlloc();
    gSfiLock = IOLockAlloc();
    if (!gUserLock || !gPowerApplyLock || !gSfiLock) {
        if (gUserLock) { IOLockFree(gUserLock); gUserLock = nullptr; }
        if (gPowerApplyLock) { IOLockFree(gPowerApplyLock); gPowerApplyLock = nullptr; }
        if (gSfiLock) { IOLockFree(gSfiLock); gSfiLock = nullptr; }
        native_clpc_stats[0] = -2;
        return;
    }

    // 1. Register native XNU sched_perfcontrol callbacks (VERSION_8, zero per-thread state).
    //    Matches V57AP AppleT8150CLPC (0xfffffe0008202598): max_runnable_latency and unused
    //    thread_group_* callbacks are left NULL.
    struct sched_perfcontrol_callbacks cbs = {};
    cbs.version = SCHED_PERFCONTROL_CALLBACKS_VERSION_8;
    cbs.work_interval_notify = clpcWorkIntervalNotify;
    cbs.csw = clpcCsw;
    cbs.state_update = clpcStateUpdate;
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
    __atomic_store_n(&gClpcService, svc, __ATOMIC_RELEASE);
    svc->release();
    native_clpc_stats[0] = 2;
    IOLog("[fuxi-clpc] registered XNU perfcontrol v8 + AppleCLPC (#clpc-version=%u, abi=%u, sfi=%u bg_cap=%u wi=%u)\n",
          FUXI_CLPC_PROP_VERSION, FUXI_CLPC_ABI_VERSION,
          gSfiEnabled ? 1u : 0u, gBgCapEnabled ? 1u : 0u, gWiEnabled ? 1u : 0u);
}
