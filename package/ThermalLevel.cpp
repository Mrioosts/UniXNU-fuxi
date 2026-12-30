// SPDX-License-Identifier: BSD-2-Clause-Patent
// The board's temperatures as macOS's thermal pressure level, off by default. `thermal-level=1` publishes the service
// thermalmonitord takes its level from, with the one key that carries it. It needs the temperature probe: `thermal=1`
// (ThermalProbe.cpp) must be set as well, otherwise nothing is published and the row says st=-1.
//
// macOS has no thermal input on this board without it: the level is never written and stays nominal while the firmware lowers the
// CPU clusters. thermalmonitord does not compute a level; it copies the value of the SMC key mTPL into the notification
// com.apple.system.thermalpressurelevel. It does not read that key from AppleSMC but from a second service of the same kext,
// AppleSMCSensorDispatcher, which it polls once a second (ThermalLevel.h has the protocol, the addresses it was read from, the
// mapping and why). This file is that service: an IOService and a user client with Apple's class names, because the daemon matches
// the service by class and its sandbox entitlement names the user client class. The original kext is not part of the image
// (the profile's roots leave com.apple.driver.AppleSMC out), and the classes here register only with the boot argument.
//
// Only thermalmonitord uses this service: the name is in no other binary of the system volume or the shared cache, and on a Mac the
// user client's only creator is thermalmonitord. AppleSMC itself, which powerd and many others open, is not published: thermalmonitord
// keeps logging "Couldn't connect to smc!" for its sensor exchange and goes on.
//
// What a client gets: selector 0 the number of keys (1), selector 1 their codes (mTPL), selector 2 their values (the level, computed
// at that moment, at most twice a second), selector 3 accepts a write request and does nothing with it, and selectors 4 to 6 return
// 0 for the V57AP scalar SMC keys ('MGNT', 'NFCP', 'NFCS'). Any other key is simply not in the list, which the daemon reads as "no
// such key" (-1). Selectors 7 and above are unsupported. A caller must hold the entitlement the original requires,
// com.apple.private.smcsensor.user-access.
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
#include <pexpert/pexpert.h>
#include <IOKit/pwr_mgt/IOPM.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include "ThermalLevel.h"
#include "ThermalPolicy.h"

extern kmod_info_t g_kernel_kmod_info;
extern "C" {
// ThermalProbe.cpp: [0] stage (2: sampled), [1] samples; the hottest sensor of each group at the last sample.
extern volatile uint32_t native_thermal_info[9];
extern volatile int32_t native_thermal_now[THERMAL_GROUPS];
extern volatile int32_t native_battery_stats[16];
// Weak default (0) so static kernel linking succeeds when no sleep-state publisher is linked;
// overridden automatically by a strong definition (e.g. ShengSleep.cpp) when present.
volatile uint32_t sheng_system_sleeping __attribute__((weak)) = 0;
// Weak defaults overridden by ThermalProbe.cpp's pmk8550_xo_therm reading and tier.
volatile int32_t native_fuxi_xo_mc __attribute__((weak)) = THERMAL_NONE;
volatile uint32_t native_fuxi_xo_tier __attribute__((weak)) = 0;
// Monotonic valid-sample sequence incremented by ShengBattery.cpp on every fresh ADC5 XO sample.
extern volatile uint32_t native_fuxi_xo_seq __attribute__((weak_import));
// Weighted 5-NTC chassis virtual skin telemetry exported by ShengBattery.cpp ([0]=flags, [1]=vskin mC).
extern volatile int32_t native_charge_thermal_stats[16] __attribute__((weak_import));
void sheng_thermal_sample(void);
int proc_selfpid(void);
// This file's classes: the build takes the initializer out of __mod_init_func, the probe runs it.
void sheng_thermal_level_static_init(void) __asm__("__GLOBAL__sub_I_ThermalLevel.cpp");
// 0 off, otherwise the row's st (ThermalLevel.h thermal_level_row).
volatile int32_t native_thermal_level_state;
// Live fused OSThermalPressureLevel (0..4) for thermal pressure consumers.
volatile uint32_t sheng_thermal_pressure_level;
// Live chassis skin/battery thermal level (0..4) for CPU/GPU dual-loop skin derating.
volatile uint32_t sheng_thermal_skin_level;
void sheng_thermal_level_probe(void);
void sheng_thermal_level_tick(void);
unsigned sheng_thermal_level_row(char *row, unsigned size);
}

namespace {
constexpr uint64_t kMinIntervalNs = 500 * 1000 * 1000ull;   // the daemon asks once a second; nobody makes the sensors be read faster
IOLock *gLock;
IOLock *gLockPub;
thermal_level_state gLevel;
thermal_level_ext_state gExt;
thermal_level_use gUse;
FuxiXoThermalState gXoState;
uint8_t gSkinCrossed = 0u;
uint64_t gLastAbs, gMinIntervalAbs;
constexpr uint64_t kIopmClearHoldNs = 10ull * NSEC_PER_SEC;
int32_t gIopmNotifiedVal = -1;
bool gIopmClearPending = false;
uint64_t gIopmClearSinceNs = 0;
uint32_t gOverTempStreak = 0;
volatile uint32_t gOverTempSent = 0;

void notifyThermalRootDomain(unsigned level, bool freshEval) {
    IOPMrootDomain *root = IOService::getPMRootDomain();
    if (!root || !gLock) return;
    const uint32_t rawIopm = thermal_level_iopm_warning(level);
    uint64_t nowNs = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &nowNs);

    bool shouldNotify = false;
    bool overTempDebounced = false;
    uint32_t notifyVal = 0;
    int32_t prevVal = -1;
    IOLockLock(gLock);
    prevVal = gIopmNotifiedVal;
    uint32_t effectiveVal = rawIopm;
    if (rawIopm > 0u) {
        gIopmClearPending = false;
        gIopmClearSinceNs = 0;
    } else if (prevVal > 0) {
        if (!gIopmClearPending) {
            gIopmClearPending = true;
            gIopmClearSinceNs = nowNs;
            effectiveVal = static_cast<uint32_t>(prevVal);
        } else if (nowNs >= gIopmClearSinceNs && (nowNs - gIopmClearSinceNs) >= kIopmClearHoldNs) {
            gIopmClearPending = false;
            gIopmClearSinceNs = 0;
            effectiveVal = 0u;
        } else {
            effectiveVal = static_cast<uint32_t>(prevVal);
        }
    } else {
        gIopmClearPending = false;
        gIopmClearSinceNs = 0;
    }
    if (static_cast<int32_t>(effectiveVal) != prevVal) {
        shouldNotify = true;
        notifyVal = effectiveVal;
        gIopmNotifiedVal = static_cast<int32_t>(effectiveVal);
    }
    // Only advance/reset gOverTempStreak on fresh evaluations (never on 500 ms cached returns).
    overTempDebounced = (fuxi_thermal_overtemp_debounce_gated(
        &gOverTempStreak, level, FUXI_THERM_XO_CRIT_DEBOUNCE, freshEval ? 1 : 0) != 0);
    IOLockUnlock(gLock);

    if (shouldNotify) {
        const OSSymbol *event = OSSymbol::withCString(kIOPMThermalLevelWarningKey);
        if (event) {
            root->systemPowerEventOccurred(event, notifyVal);
            event->release();
            IOLog("sheng thermal: pressure level %u (%s) -> iopm %u\n", level,
                  level < 5 ? thermal_level_name[level] : "?", notifyVal);
        } else {
            IOLockLock(gLock);
            if (gIopmNotifiedVal == static_cast<int32_t>(notifyVal)) gIopmNotifiedVal = prevVal;
            IOLockUnlock(gLock);
        }
    }
    if (overTempDebounced) {
        if (__atomic_exchange_n(&gOverTempSent, 1u, __ATOMIC_ACQ_REL) == 0u) {
            IOLog("sheng thermal: sustained critical overtemp (debounced %u samples), requesting kIOPMOverTemp\n",
                  static_cast<unsigned>(FUXI_THERM_XO_CRIT_DEBOUNCE));
            root->receivePowerNotification(kIOPMOverTemp);
        }
    } else if (freshEval && level < THERMAL_LEVEL_SLEEPING) {
        __atomic_store_n(&gOverTempSent, 0u, __ATOMIC_RELEASE);
    }
}

// The level now. Called with gLock held; never invokes sheng_thermal_sample() under gLock.
// Sets *freshOut = true iff a fresh evaluation ran (false on 500 ms cached return).
unsigned currentLevel(bool *freshOut = nullptr) {
    const uint64_t now = mach_absolute_time();
    if (gLevel.rounds && now - gLastAbs < gMinIntervalAbs) {
        if (freshOut) *freshOut = false;
        return gLevel.level;
    }
    gLastAbs = now;
    if (freshOut) *freshOut = true;
    uint64_t nowNs = 0;
    absolutetime_to_nanoseconds(now, &nowNs);
    int32_t groups[THERMAL_GROUPS];
    for (unsigned g = 0; g < THERMAL_GROUPS; ++g) groups[g] = THERMAL_NONE;
    const bool sampled = __atomic_load_n(&native_thermal_info[0], __ATOMIC_ACQUIRE) == 2u;
    const uint32_t samples = __atomic_load_n(&native_thermal_info[1], __ATOMIC_ACQUIRE);
    if (sampled) {
        for (unsigned g = 0; g < THERMAL_GROUPS; ++g)
            groups[g] = __atomic_load_n(&native_thermal_now[g], __ATOMIC_ACQUIRE);
    }
    thermal_level_ext_input extIn = {THERMAL_NONE, THERMAL_NONE, nowNs};
    const int32_t battStage = __atomic_load_n(&native_battery_stats[0], __ATOMIC_ACQUIRE);
    const int32_t battFlags = __atomic_load_n(&native_battery_stats[5], __ATOMIC_ACQUIRE);
    const int32_t battTemp = __atomic_load_n(&native_battery_stats[4], __ATOMIC_ACQUIRE);
    extIn.batt_mc = thermal_level_batt_mc_from_stats(battStage, battFlags, battTemp);
    // MiCode parity: BATT_CHG_CTRL_LIM (native_charger_stats[10]) throttles charging current only
    // via ShengChargeThermal.h; do not feed it into OSThermalPressureLevel.
    // Smooth pmk8550_xo_therm progressively (70 C -> 1, 74 C -> 2, 78 C -> 3, 3x >= 80 C -> 4)
    // gated by native_fuxi_xo_seq so 500 ms ticks never step against a stale 5-15 s ADC5 reading.
    const uint8_t prevLevel = gLevel.level;
    const uint32_t prevChanges = gLevel.changes;
    const unsigned base = thermal_level_step_multi(&gLevel, &gExt, groups, sampled, samples, &extIn);
    const int hasXoSeq = (&native_fuxi_xo_seq != nullptr) ? 1 : 0;
    const uint32_t xoSeq = hasXoSeq ? __atomic_load_n(&native_fuxi_xo_seq, __ATOMIC_ACQUIRE) : 0u;
    const int32_t xoMc = __atomic_load_n(&native_fuxi_xo_mc, __ATOMIC_ACQUIRE);
    unsigned xoLevel = fuxi_thermal_xo_level_step_seq(&gXoState, xoMc, hasXoSeq, xoSeq);
    if (xoMc == THERMAL_NONE) {
        const uint32_t xoTier = __atomic_load_n(&native_fuxi_xo_tier, __ATOMIC_ACQUIRE);
        const unsigned tierLevel = thermal_level_apply_xo_tier(0u, xoTier);
        if (tierLevel > xoLevel) xoLevel = tierLevel;
    }
    int32_t skinMc = THERMAL_NONE;
    if (&native_charge_thermal_stats != nullptr) {
        const int32_t ctFlags = __atomic_load_n(&native_charge_thermal_stats[0], __ATOMIC_ACQUIRE);
        const int32_t ctVskin = __atomic_load_n(&native_charge_thermal_stats[1], __ATOMIC_ACQUIRE);
        skinMc = thermal_level_skin_mc_from_stats(ctFlags, ctVskin);
    }
    const int battSleeping = (gExt.sleeping != 0u && extIn.batt_mc != THERMAL_NONE &&
                              extIn.batt_mc >= THERMAL_LEVEL_BATT_CRIT_RESUME_MC) ? 1 : 0;
    const unsigned skinLevel = thermal_level_skin_step(
        &gSkinCrossed, skinMc, gExt.crossed[THERMAL_LEVEL_EXT_BATT], battSleeping);
    __atomic_store_n(&sheng_thermal_skin_level, skinLevel, __ATOMIC_RELEASE);
    unsigned level = xoLevel > base ? xoLevel : base;
    if (skinLevel > level) level = skinLevel;
    gLevel.level = static_cast<uint8_t>(level);
    if (level > gLevel.highest) gLevel.highest = static_cast<uint8_t>(level);
    gLevel.changes = prevChanges + (level != prevLevel ? 1u : 0u);
    __atomic_store_n(&sheng_thermal_pressure_level, level, __ATOMIC_RELEASE);
    return level;
}
}  // namespace

class AppleSMCSensorDispatcher : public IOService {
    OSDeclareDefaultStructors(AppleSMCSensorDispatcher)
public:
    bool publish() {
        setProperty("IOUserClientClass", "AppleSMCSensorDispatcherUserClient");
        registerService();
        return true;
    }
};
OSDefineMetaClassAndStructors(AppleSMCSensorDispatcher, IOService)

class AppleSMCSensorDispatcherUserClient : public IOUserClient {
    OSDeclareDefaultStructors(AppleSMCSensorDispatcherUserClient)
    int32_t pid = 0;

    static IOReturn sCount(OSObject *, void *, IOExternalMethodArguments *args) {
        if (!args || args->scalarOutputCount < 1u) return kIOReturnBadArgument;
        args->scalarOutput[0] = THERMAL_LEVEL_KEYS;
        IOLockLock(gLock);
        gUse.counts++;
        IOLockUnlock(gLock);
        return kIOReturnSuccess;
    }
    static IOReturn sKeys(OSObject *, void *, IOExternalMethodArguments *args) {
        if (!args->structureOutput) return kIOReturnBadArgument;
        uint32_t keys[THERMAL_LEVEL_SLOTS];
        thermal_level_fill_keys(keys);
        memcpy(args->structureOutput, keys, sizeof keys);
        IOLockLock(gLock);
        gUse.lists++;
        IOLockUnlock(gLock);
        return kIOReturnSuccess;
    }
    static IOReturn sValues(OSObject *target, void *, IOExternalMethodArguments *args) {
        if (!args->structureOutput) return kIOReturnBadArgument;
        uint32_t values[THERMAL_LEVEL_SLOTS];
        const uint64_t now = mach_absolute_time();
        IOLockLock(gLock);
        const bool needSample = (!gLevel.rounds || (now - gLastAbs) >= gMinIntervalAbs);
        IOLockUnlock(gLock);
        if (needSample) sheng_thermal_sample();
        bool freshEval = false;
        IOLockLock(gLock);
        const unsigned level = currentLevel(&freshEval);
        thermal_level_fill_values(values, level);
        thermal_level_use_read(&gUse, static_cast<AppleSMCSensorDispatcherUserClient *>(target)->pid);
        IOLockUnlock(gLock);
        notifyThermalRootDomain(level, freshEval);
        memcpy(args->structureOutput, values, sizeof values);
        return kIOReturnSuccess;
    }
    // The original writes the request's keys to the SMC. There is none: the request is checked, counted and dropped.
    static IOReturn sWrite(OSObject *, void *, IOExternalMethodArguments *args) {
        if (!args->structureInput) return kIOReturnBadArgument;
        IOLockLock(gLock);
        const int good = thermal_level_use_write(&gUse, static_cast<const uint8_t *>(args->structureInput));
        IOLockUnlock(gLock);
        return good ? kIOReturnSuccess : kIOReturnBadArgument;
    }
    static IOReturn sGetMagnetKey(OSObject *, void *, IOExternalMethodArguments *args) {
        if (!args || args->scalarOutputCount < 1u) return kIOReturnBadArgument;
        uint64_t val = 0;
        (void)thermal_level_scalar_key(THERMAL_LEVEL_SEL_MAGNET, nullptr, &val);
        args->scalarOutput[0] = val;
        return kIOReturnSuccess;
    }
    static IOReturn sGetPowerPauseKey(OSObject *, void *, IOExternalMethodArguments *args) {
        if (!args || args->scalarOutputCount < 1u) return kIOReturnBadArgument;
        uint64_t val = 0;
        (void)thermal_level_scalar_key(THERMAL_LEVEL_SEL_POWER_PAUSE, nullptr, &val);
        args->scalarOutput[0] = val;
        return kIOReturnSuccess;
    }
    static IOReturn sGetNfcStateKey(OSObject *, void *, IOExternalMethodArguments *args) {
        if (!args || args->scalarOutputCount < 1u) return kIOReturnBadArgument;
        uint64_t val = 0;
        (void)thermal_level_scalar_key(THERMAL_LEVEL_SEL_NFC_STATE, nullptr, &val);
        args->scalarOutput[0] = val;
        return kIOReturnSuccess;
    }

public:
    // The original's check (AppleSMCSensorDispatcherUserClient::initWithTask): the entitlement must be the boolean true.
    bool initWithTask(task_t task, void *security, UInt32 type) override {
        OSObject *entitlement = copyClientEntitlement(task, THERMAL_LEVEL_ENTITLEMENT);
        const bool entitled = entitlement == kOSBooleanTrue;
        OSSafeReleaseNULL(entitlement);
        if (!entitled) {
            IOLockLock(gLock);
            gUse.refused++;
            IOLockUnlock(gLock);
            return false;
        }
        if (!IOUserClient::initWithTask(task, security, type)) return false;
        pid = proc_selfpid();
        return true;
    }
    bool start(IOService *provider) override {
        if (!OSDynamicCast(AppleSMCSensorDispatcher, provider) || !IOUserClient::start(provider)) return false;
        setProperty(kIOUserClientDefaultLockingKey, kOSBooleanTrue);   // as the original: one external method at a time
        IOLockLock(gLock);
        gUse.opens++;
        IOLockUnlock(gLock);
        return true;
    }
    IOReturn clientClose() override {
        IOLockLock(gLock);
        gUse.closes++;
        IOLockUnlock(gLock);
        terminate();
        return kIOReturnSuccess;
    }
    // The original V57AP table for selectors 0 to 6: exact scalar counts and structure sizes, checked by IOUserClient::externalMethod.
    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args, IOExternalMethodDispatch *, OSObject *, void *) override {
        static const IOExternalMethodDispatch methods[THERMAL_LEVEL_SELECTORS] = {
            {&AppleSMCSensorDispatcherUserClient::sCount,            0, 0, 1, 0},
            {&AppleSMCSensorDispatcherUserClient::sKeys,             0, 0, 0, THERMAL_LEVEL_ARRAY_BYTES},
            {&AppleSMCSensorDispatcherUserClient::sValues,           0, 0, 0, THERMAL_LEVEL_ARRAY_BYTES},
            {&AppleSMCSensorDispatcherUserClient::sWrite,            0, THERMAL_LEVEL_WRITE_BYTES, 0, 0},
            {&AppleSMCSensorDispatcherUserClient::sGetMagnetKey,     0, 0, 1, 0},
            {&AppleSMCSensorDispatcherUserClient::sGetPowerPauseKey, 0, 0, 1, 0},
            {&AppleSMCSensorDispatcherUserClient::sGetNfcStateKey,   0, 0, 1, 0},
        };
        if (selector >= THERMAL_LEVEL_SELECTORS) {
            IOLockLock(gLock);
            gUse.unsupported++;
            gUse.last_unsupported = selector;
            IOLockUnlock(gLock);
            return kIOReturnUnsupported;
        }
        return IOUserClient::externalMethod(selector, args, const_cast<IOExternalMethodDispatch *>(&methods[selector]), this, nullptr);
    }
};
OSDefineMetaClassAndStructors(AppleSMCSensorDispatcherUserClient, IOUserClient)

extern "C" void sheng_thermal_level_probe(void) {
    unsigned mode = 0;
    PE_parse_boot_argn("thermal-level", &mode, sizeof mode);
    if (__atomic_load_n(&native_thermal_level_state, __ATOMIC_ACQUIRE)) return;
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    if (mode != 1) return;
#else
    // On iOS (fuxi), enable in-kernel multi-source pressure fusion (state=2) automatically whenever ThermalProbe
    // is running, and publish AppleSMCSensorDispatcher (state=1) when thermal-level=1 is set.
    if (mode > 1) return;
#endif
    thermal_level_init(&gLevel);
    thermal_level_ext_init(&gExt);
    fuxi_thermal_xo_init(&gXoState);
    gSkinCrossed = 0u;
    gIopmNotifiedVal = -1;
    gIopmClearPending = false;
    gIopmClearSinceNs = 0;
    gOverTempStreak = 0u;
    __atomic_store_n(&gOverTempSent, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&sheng_thermal_pressure_level, THERMAL_LEVEL_NOMINAL, __ATOMIC_RELEASE);
    __atomic_store_n(&sheng_thermal_skin_level, THERMAL_LEVEL_NOMINAL, __ATOMIC_RELEASE);
    // Without readings there is nothing to say: the level stays unwritten, as without this file.
    const uint32_t probeStage = __atomic_load_n(&native_thermal_info[0], __ATOMIC_ACQUIRE);
    if (probeStage != 1u && probeStage != 2u) {
        __atomic_store_n(&native_thermal_level_state, -1, __ATOMIC_RELEASE);
        return;
    }
    nanoseconds_to_absolutetime(kMinIntervalNs, &gMinIntervalAbs);
    gLock = IOLockAlloc();
    if (!gLock) {
        __atomic_store_n(&native_thermal_level_state, -2, __ATOMIC_RELEASE);
        return;
    }
    __atomic_store_n(&gLockPub, gLock, __ATOMIC_RELEASE);
    if (mode == 0) {
        bool freshEval = false;
        IOLockLock(gLock);
        const unsigned initialLevel = currentLevel(&freshEval);
        IOLockUnlock(gLock);
        notifyThermalRootDomain(initialLevel, freshEval);
        __atomic_store_n(&native_thermal_level_state, 2, __ATOMIC_RELEASE);
        return;
    }
    // The class names are Apple's. If another kext already registered them on a profile, keep in-kernel fusion (state=2).
    static const char *const kClassNames[2] = {"AppleSMCSensorDispatcher", "AppleSMCSensorDispatcherUserClient"};
    for (const char *name : kClassNames) {
        const OSSymbol *symbol = OSSymbol::withCString(name);
        const bool taken = symbol && OSMetaClass::getMetaClassWithName(symbol);
        OSSafeReleaseNULL(symbol);
        if (taken) {
            IOLog("[fuxi-thermal] %s already registered, keeping in-kernel pressure fusion (state=2)\n", name);
            bool freshEval = false;
            IOLockLock(gLock);
            const unsigned initialLevel = currentLevel(&freshEval);
            IOLockUnlock(gLock);
            notifyThermalRootDomain(initialLevel, freshEval);
            __atomic_store_n(&native_thermal_level_state, 2, __ATOMIC_RELEASE);
            return;
        }
    }
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {__atomic_store_n(&native_thermal_level_state, -10, __ATOMIC_RELEASE); return;}
    sheng_thermal_level_static_init();
    if (OSMetaClass::postModLoad(handle)) {__atomic_store_n(&native_thermal_level_state, -11, __ATOMIC_RELEASE); return;}
    sheng_thermal_sample();
    bool freshEval = false;
    IOLockLock(gLock);
    const unsigned initialLevel = currentLevel(&freshEval);
    IOLockUnlock(gLock);
    notifyThermalRootDomain(initialLevel, freshEval);
    AppleSMCSensorDispatcher *service = OSTypeAlloc(AppleSMCSensorDispatcher);
    if (!service || !service->init()) {
        OSSafeReleaseNULL(service);
        __atomic_store_n(&native_thermal_level_state, -2, __ATOMIC_RELEASE);
        return;
    }
    if (!service->attach(IOService::getPlatform())) {
        service->release();
        __atomic_store_n(&native_thermal_level_state, -3, __ATOMIC_RELEASE);
        return;
    }
    if (!service->start(IOService::getPlatform()) || !service->publish()) {
        service->detach(IOService::getPlatform());
        service->release();
        __atomic_store_n(&native_thermal_level_state, -3, __ATOMIC_RELEASE);
        return;
    }
    __atomic_store_n(&native_thermal_level_state, 1, __ATOMIC_RELEASE);
    service->release();   // the platform's attachment keeps it
}

extern "C" void sheng_thermal_level_tick(void) {
    const int32_t state = __atomic_load_n(&native_thermal_level_state, __ATOMIC_ACQUIRE);
    if ((state != 1 && state != 2) || !gLock) return;
    if (__atomic_load_n(&sheng_system_sleeping, __ATOMIC_ACQUIRE)) return;
    bool freshEval = false;
    IOLockLock(gLock);
    const unsigned level = currentLevel(&freshEval);
    IOLockUnlock(gLock);
    notifyThermalRootDomain(level, freshEval);
}

// The boot log's row (ThermalLevel.h thermal_level_row). Returns its length, 0 while the feature is off.
extern "C" unsigned sheng_thermal_level_row(char *row, unsigned size) {
    const int32_t state = __atomic_load_n(&native_thermal_level_state, __ATOMIC_ACQUIRE);
    if (!state || !row || size < 2) return 0;
    thermal_level_state levelCopy = {};
    thermal_level_use useCopy = {};
    if (IOLock *lock = __atomic_load_n(&gLockPub, __ATOMIC_ACQUIRE)) {
        IOLockLock(lock);
        levelCopy = gLevel;
        useCopy = gUse;
        IOLockUnlock(lock);
    } else {
        thermal_level_init(&levelCopy);
    }
    return thermal_level_row(row, size, state, &levelCopy, &useCopy);
}
