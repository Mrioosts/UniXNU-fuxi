// SPDX-License-Identifier: BSD-2-Clause-Patent
// Xiaomi 13 (fuxi) battery & charging service (boot argument battery=1 or adsp=2, started by BatteryProbe.cpp):
// IOPMPowerSource (AppleSmartBattery) fed by the SM8550 ADSP PMIC GLINK battery manager (ShengBattmgr.c),
// integrated with Xiaomi 13's 10 ADC5 Gen3 board thermistors (FuxiAdc5Therm.h), 67W wired / 50W Qi wireless
// charge thermal controller (ShengChargeThermal.h), AC debounce, MiPPS charge auth (ShengChargeAuth.c),
// and ShengPowerPolicy thermal bypass / charge limit control.
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOMessage.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOInterruptEventSource.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/pwr_mgt/IOPM.h>
#include <IOKit/pwr_mgt/IOPMPowerSource.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <libkern/c++/OSSymbol.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include <libkern/crypto/sha2.h>
#include <sys/random.h>
extern "C" {
#include "FuxiAdc5Therm.h"
#include "ShengAdsp.h"
#include "ShengBattmgr.h"
#include "ShengChargeAuth.h"
#include "ShengChargeThermal.h"
#include "ShengPowerPolicy.h"
#include "ThermalProbe.h"
#include "ThermalPolicy.h"
}

extern "C" bool sheng_thermal_boost_snapshot(ShengThermalBoostSnapshot *out) __attribute__((weak_import));
extern "C" volatile uint32_t native_legacy_panel_off __attribute__((weak_import));
extern "C" volatile uint32_t sheng_gpu_busy_pm __attribute__((weak_import));
extern "C" volatile int32_t native_fuxi_xo_mc __attribute__((weak_import));
extern "C" {
volatile int32_t sheng_battery_ac_connected = -1;
volatile uint32_t native_fuxi_xo_seq = 0u;
}

extern "C" void sheng_touch_charger_changed(int) __attribute__((weak_import));
extern "C" void qcom_dwc3_vbus(int) __attribute__((weak_import));
extern "C" bool qcom_dwc3_usb_host_attached(void) __attribute__((weak_import));
// The USB-C owner (32779) shares PMIC_RTR_ADSP_APPS: QcomDwc3 queries cable state over UCSI.
extern "C" uint32_t qcom_ucsi_start(uint8_t *) __attribute__((weak_import));
extern "C" uint32_t qcom_ucsi_receive(const uint8_t *, uint32_t, uint8_t *) __attribute__((weak_import));
extern "C" uint32_t qcom_ucsi_tick(uint8_t *) __attribute__((weak_import));
extern "C" bool qcom_ucsi_polling(void) __attribute__((weak_import));
extern "C" uint32_t qcom_ucsi_request_data_host(uint8_t *) __attribute__((weak_import));
extern "C" int qcom_ucsi_data_host(void) __attribute__((weak_import));
extern "C" bool qcom_ucsi_connection(uint32_t *, uint32_t *) __attribute__((weak_import));
extern "C" ShengAdspChannel *sheng_adsp_channel(const char *, uint32_t, uint32_t, int, const ShengAdspClient *, void *) __attribute__((weak_import));
extern "C" int sheng_adsp_send(ShengAdspChannel *, const void *, uint32_t) __attribute__((weak_import));

extern "C" {
extern volatile int32_t native_battery_stats[16];
volatile int32_t native_battery_raw[10];
volatile int32_t native_charger_stats[16];
volatile int32_t native_charger_auth_stats[32];
volatile int32_t native_charge_thermal_stats[16];
}

#define SHENG_BAT_DC __attribute__((section("__DATA_CONST,__const")))

namespace {
IOInterruptEventSource *volatile gBatteryInbox;
volatile uint32_t gChargeAuthDfpActive = 0u;
volatile uint32_t gDedicatedWallCharger = 0u;
constexpr uint32_t kRequestMs = 2000, kRefreshMs = 60000, kRefreshChgMs = 10000, kRefreshChgLowSocMs = 8000,
                   kRefreshChgOffMs = 20000, kXoBattPollMs = 15000, kXoBattWarmPollMs = 5000,
                   kCtPanelOffCoolPollMs = 4000, kSlowEvery = 10, kRing = 16, kMessage = 560,
                   kDefaultUcsiDelayMs = 100, kXoFailClearThreshold = 5u;
constexpr uint64_t kStatusHeartbeatChgMs = 180000u, kStatusHeartbeatBattMs = 300000u;
constexpr uint64_t kSpmiCore = 0xc400000, kSpmiObs = 0xc440000, kSpmiChn = 0xc500000, kSpmiCnfg = 0xc42d000;
struct Adc5DelayCtx { uint32_t waitedUs, sleepAccumUs; };
void adc5DelayUs(void *ctx, uint32_t us) {
    Adc5DelayCtx *d = static_cast<Adc5DelayCtx *>(ctx);
    if (!d || d->waitedUs < 150u) {
        IODelay(us);
        if (d) d->waitedUs += us;
        return;
    }
    d->waitedUs += us;
    d->sleepAccumUs += us;
    if (d->sleepAccumUs >= 200u) {
        d->sleepAccumUs = 0u;
        IOSleep(1);
    } else {
        IODelay(us);
    }
}
int statusQuantizeAdapterMa(int ma) {
    if (ma <= 0) return 0;
    const int q = ((ma + 50) / 100) * 100;
    return q > 0 ? q : 100;
}
int statusQuantizeAdapterWatts(int watts) {
    if (watts <= 0) return 0;
    if (watts <= 10) return watts;
    return ((watts + 1) / 2) * 2;
}
uint64_t chargeNowMs() { uint64_t ns; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns / 1000000; }
void chargeRandom(void *bytes, uint32_t count) { read_random(bytes, count); }
void chargeHmac(const uint8_t *key, uint32_t keyBytes, const uint8_t *message, uint32_t bytes, uint8_t digest[32]) {
    uint8_t pad[64], inner[32];
    SHA256_CTX sha;
    for (unsigned i = 0; i < sizeof pad; ++i) pad[i] = (i < keyBytes ? key[i] : 0) ^ 0x36;
    SHA256_Init(&sha); SHA256_Update(&sha, pad, sizeof pad); SHA256_Update(&sha, message, bytes); SHA256_Final(inner, &sha);
    for (unsigned i = 0; i < sizeof pad; ++i) pad[i] ^= 0x36 ^ 0x5c;
    SHA256_Init(&sha); SHA256_Update(&sha, pad, sizeof pad); SHA256_Update(&sha, inner, sizeof inner); SHA256_Final(digest, &sha);
    bzero(pad, sizeof pad); bzero(inner, sizeof inner); bzero(&sha, sizeof sha);
}
const ShengChargeCrypto kChargeCrypto = {chargeRandom, chargeHmac};
}  // namespace

class AppleSmartBattery : public IOPMPowerSource {
    OSDeclareDefaultStructors(AppleSmartBattery)
    IOWorkLoop *loop = nullptr;
    IOTimerEventSource *request = nullptr, *refresh = nullptr;
    IOInterruptEventSource *inbox = nullptr;
    IOSimpleLock *ringLock = nullptr;
    struct { uint32_t length; uint8_t data[kMessage]; } ring[kRing];
    uint32_t ringHead = 0, ringCount = 0;
    volatile uint32_t channelUp = 0, channelChanged = 0, channelLost = 0;
    bool wasUp = false, published = false;
    int lastExternal = -1, rootAcSent = -1;
    uint32_t refreshes = 0;
    ShengBattmgr bm;
    ShengAcDebounce acDebounce;
    IOTimerEventSource *acDebounceTimer = nullptr;
    bool acDebounceArmed = false;
    bool lastChargeFaulted = false, thermalBypassEnabled = true;
    uint8_t lastSmartChgMode = 0, lastSmartChgPct = 0;
    ShengBatteryThermalBypass thermalBypassState = {};
    bool chargeThermalEnabled = true, adc5Probed = false, chargeThermalArmed = false, systemSleeping = false;
    uint8_t adc5ProbeCode = 0;
    IOMemoryMap *adc5ObsMap = nullptr, *adc5WrMap = nullptr;
    struct sheng_adc5_dev adc5Dev = {};
    struct sheng_adc5_board_therms lastBoardTherms = {};
    ShengChargeThermal chargeThermal = {};
    int32_t idleSkinMc = -999999;
    IOTimerEventSource *chargeThermalTimer = nullptr;
    uint64_t lastCtMs = 0;
    uint32_t adc5FaultTotal = 0, ctTicks = 0, chargeThermalPeriodMs = 0, xoFailStreak = 0;
    uint8_t lastCtProfile = 0xffu, lastCtLevel = 0xffu;
    uint32_t lastCtFccMa = 0xffffffffu;
    ShengBatteryStatusKey lastStatusKey = {};
    bool hasLastStatusKey = false;
    uint64_t lastNotifyMs = 0;
    ShengChargeAuth auth;
    bool chargeAuthEnabled = true;
    bool cableKnown = false, usbDisconnected = false, sawUsbOffline = false;
    bool reauthTriedThisAttach = false;
    ShengHardResetGuard hrGuard = {};
    uint32_t cableGeneration = 0, lastLoggedAuthGen = 0, lastLoggedAuthState = ChargeIdle;
    uint64_t lastReauthMs = 0;
    int bootVoltageMv = 0;
    char serialBuf[24] = {};
    IOTimerEventSource *authTimer = nullptr;
    uint32_t sdpLimit = 0;
    ShengAdspChannel *channel = nullptr;
    IOTimerEventSource *ucsiTimer = nullptr;
    uint8_t ucsiOut[kMessage];
    uint32_t ucsiDelayMs = kDefaultUcsiDelayMs;
    bool ucsiPending = false;
    IONotifier *sleepNotifier = nullptr;
    volatile uint32_t wakePending = 0, sleepPending = 0;

    static IOReturn sleepWake(void *target, void *, natural_t message, IOService *, void *, vm_size_t) {
        AppleSmartBattery *self = static_cast<AppleSmartBattery *>(target);
        if (!self || !self->inbox) return kIOReturnSuccess;
        if (message == kIOMessageSystemWillSleep) {
            __atomic_store_n(&self->wakePending, 0u, __ATOMIC_RELEASE);
            __atomic_store_n(&self->sleepPending, 1u, __ATOMIC_RELEASE);
            self->inbox->interruptOccurred(nullptr, nullptr, 0);
        } else if (message == kIOMessageSystemHasPoweredOn || message == kIOMessageSystemWillNotSleep) {
            __atomic_store_n(&self->sleepPending, 0u, __ATOMIC_RELEASE);
            __atomic_store_n(&self->wakePending, 1u, __ATOMIC_RELEASE);
            self->inbox->interruptOccurred(nullptr, nullptr, 0);
        }
        return kIOReturnSuccess;
    }
    void ensureSleepInterest() {
        if (!sleepNotifier && IOService::getPMRootDomain())
            sleepNotifier = registerSleepWakeInterest(&AppleSmartBattery::sleepWake, this, nullptr);
    }

    void cancelAllTimers() {
        if (refresh) refresh->cancelTimeout();
        if (request) request->cancelTimeout();
        if (authTimer) authTimer->cancelTimeout();
        if (ucsiTimer) ucsiTimer->cancelTimeout();
        if (chargeThermalTimer) chargeThermalTimer->cancelTimeout();
        chargeThermalArmed = false;
        chargeThermalPeriodMs = 0;
        if (acDebounceTimer) acDebounceTimer->cancelTimeout();
        acDebounceArmed = false;
    }

    void syncChargeAuthDfp() const {
        const uint32_t active = sheng_charge_auth_holding_dfp(&auth) ? 1u : 0u;
        __atomic_store_n(&gChargeAuthDfpActive, active, __ATOMIC_RELEASE);
    }

    void resetHardResetGuard() {
        sheng_battmgr_hr_guard_init(&hrGuard);
    }

    void noteUsbDrop(bool ucsiGone, bool vbusCollapsed, uint64_t now) {
        if (sheng_battmgr_hr_guard_usb_drop(&hrGuard, ucsiGone ? 0 : 1, vbusCollapsed ? 1 : 0,
                                            cableKnown ? 1 : 0, usbDisconnected ? 1 : 0,
                                            sheng_charge_auth_in_mipps_exchange(auth.state),
                                            (uint8_t)auth.state, now)) {
            printf("[fuxi-charge] hard-reset loop breaker tripped (resets=%u st=%u adp=%u ucsi=%u); holding standard PD\n",
                   (unsigned)hrGuard.resets, (unsigned)hrGuard.last_state,
                   (unsigned)auth.adapter_verified, cableGeneration);
        }
        usbDisconnected = true;
        reauthTriedThisAttach = false;
        sheng_charge_auth_observe(&auth, 0, 0, now);
        syncChargeAuthDfp();
        authTimer->cancelTimeout();
    }

    void observeChargeAuth(int connected, int authType, uint64_t now) {
        const bool pd = (authType == 6 || authType == 7 || authType == 8);
        const bool settled = auth.online && connected && pd &&
                             (auth.state == ChargeDone || auth.state == ChargeFailed);
        const bool needLateFg1 = auth.fg1_failed && !(auth.gauge_verified & 1u) &&
                                 !auth.fg1_late_done && auth.fg1_late_due_ms > now;
        if (settled && !needLateFg1) {
            syncChargeAuthDfp();
            return;
        }
        sheng_charge_auth_observe(&auth, connected, authType, now);
        syncChargeAuthDfp();
    }

    bool observeCable() {
        uint32_t generation = 0, status = 0;
        if (!qcom_ucsi_connection || !qcom_ucsi_connection(&generation, &status)) return false;
        const uint64_t now = chargeNowMs();
        const int ucsiConnected = (status >> 19) & 1;
        const bool wasKnown = cableKnown;
        const uint32_t prevGeneration = cableGeneration;
        if (sheng_battmgr_hr_guard_ucsi(&hrGuard, ucsiConnected, generation,
                                        wasKnown ? 1 : 0, prevGeneration,
                                        sheng_charge_auth_in_mipps_exchange(auth.state),
                                        (uint8_t)auth.state, now)) {
            printf("[fuxi-charge] hard-reset loop breaker tripped (resets=%u st=%u adp=%u ucsi=%u); holding standard PD\n",
                   (unsigned)hrGuard.resets, (unsigned)hrGuard.last_state,
                   (unsigned)auth.adapter_verified, generation);
        }
        if (!cableKnown || generation != cableGeneration) {
            cableKnown = true; cableGeneration = generation; usbDisconnected = false;
            reauthTriedThisAttach = false;
            sheng_charge_auth_reconnect(&auth, now);
            syncChargeAuthDfp();
            authTimer->cancelTimeout();
            sheng_battmgr_refresh(&bm, 1);
        }
        const int connected = ucsiConnected && !usbDisconnected;
        const int pd_sink = ((status >> 16) & 7) == 3 && !((status >> 20) & 1);
        const int real_type = ((bm.valid >> BmRealType) & 1u) ? bm.value[BmRealType] : 0;
        const int adap_type = ((bm.valid >> BmUsbAdapter) & 1u) ? bm.value[BmUsbAdapter] : 0;
        const int xm_pd = ((bm.valid >> BmUsbOnline) & 1u) && bm.value[BmUsbOnline] != 0 &&
                          ((real_type >= 6 && real_type <= 8) || (adap_type >= 6 && adap_type <= 8));
        const int auth_type = (!hrGuard.blocked && (pd_sink || xm_pd)) ? 6 : 5;
        observeChargeAuth(connected, auth_type, now);
        return true;
    }

    bool ucsiExplicitlyDisconnected() {
        uint32_t generation = 0, status = 0;
        if (!qcom_ucsi_connection || !qcom_ucsi_connection(&generation, &status)) return false;
        return ((status >> 19) & 1u) == 0;
    }

    void ucsiSend(uint32_t n) {
        if (systemSleeping) return;
        if (n) sheng_adsp_send(channel, ucsiOut, n);
        if (qcom_ucsi_polling && qcom_ucsi_polling()) ucsiTimer->setTimeoutMS(20);
    }
    static void ucsiTick(OSObject *owner, IOTimerEventSource *) {
        AppleSmartBattery *self = OSDynamicCast(AppleSmartBattery, owner);
        if (!self || !self->wasUp || self->systemSleeping) return;
        if (self->ucsiPending) {
            self->ucsiPending = false;
            if (qcom_ucsi_start) self->ucsiSend(qcom_ucsi_start(self->ucsiOut));
            return;
        }
        if (qcom_ucsi_tick) self->ucsiSend(qcom_ucsi_tick(self->ucsiOut));
    }

    static void dspState(void *context, int up) {
        AppleSmartBattery *self = static_cast<AppleSmartBattery *>(context);
        if (!up) __atomic_store_n(&self->channelLost, 1u, __ATOMIC_RELEASE);
        __atomic_store_n(&self->channelUp, up ? 1u : 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&self->channelChanged, 1u, __ATOMIC_RELEASE);
        self->inbox->interruptOccurred(nullptr, nullptr, 0);
    }
    static void dspReceive(void *context, const uint8_t *data, uint32_t length) {
        AppleSmartBattery *self = static_cast<AppleSmartBattery *>(context);
        IOSimpleLockLock(self->ringLock);
        if (self->ringCount < kRing && length <= kMessage) {
            auto &slot = self->ring[(self->ringHead + self->ringCount) % kRing];
            memcpy(slot.data, data, length);
            slot.length = length;
            self->ringCount++;
        } else {
            native_battery_stats[14] = native_battery_stats[14] + 1;
        }
        IOSimpleLockUnlock(self->ringLock);
        self->inbox->interruptOccurred(nullptr, nullptr, 0);
    }

    static void acDebounceAction(OSObject *owner, IOTimerEventSource *) {
        AppleSmartBattery *self = OSDynamicCast(AppleSmartBattery, owner);
        if (!self) return;
        self->acDebounceArmed = false;
        if (self->wasUp && !self->systemSleeping && self->acDebounce.drop_pending) {
            sheng_battmgr_refresh(&self->bm, 0);
            self->pump();
        }
    }

    static bool mapSpmiWindow(IOMemoryMap **mapOut, volatile uint32_t **vaOut, uint64_t base, uint64_t size) {
        IODeviceMemory *mem = IODeviceMemory::withRange(base, size);
        IOMemoryMap *m = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
        if (mem) mem->release();
        if (!m) return false;
        *mapOut = m;
        *vaOut = reinterpret_cast<volatile uint32_t *>(m->getVirtualAddress());
        return *vaOut != nullptr;
    }

    void ensureAdc5() {
        if (adc5Probed || !chargeThermalEnabled) return;
        adc5Probed = true;
        IOMemoryMap *coreMap = nullptr, *cnfgMap = nullptr;
        volatile uint32_t *coreVa = nullptr, *cnfgVa = nullptr;
        if (!mapSpmiWindow(&coreMap, &coreVa, kSpmiCore, 0x3000) ||
            !mapSpmiWindow(&cnfgMap, &cnfgVa, kSpmiCnfg, 0x4000)) {
            adc5ProbeCode = 6u;
            if (coreMap) coreMap->release();
            if (cnfgMap) cnfgMap->release();
            IOLog("fuxi battery: adc5 spmi map failed, using battery temp fallback\n");
            return;
        }
        struct br_arbiter arb = { coreVa, cnfgVa, 0u };
        struct sheng_adc5_found found = {};
        const int findRc = sheng_adc5_find(&arb, &found);
        coreMap->release();
        cnfgMap->release();
        if (findRc != 0) {
            adc5ProbeCode = (uint8_t)findRc;
            IOLog("fuxi battery: adc5 find rc=%d apid=%d owner=%d, using battery temp fallback\n",
                  findRc, found.apid, found.owner);
            return;
        }
        const uint64_t obsBytes = ((uint64_t)BR_OBS_APID_STRIDE * found.apids + 0xfffu) & ~0xfffu;
        volatile uint32_t *obsBase = nullptr, *wrBase = nullptr;
        if (!mapSpmiWindow(&adc5ObsMap, &obsBase, kSpmiObs, obsBytes) ||
            !mapSpmiWindow(&adc5WrMap, &wrBase, kSpmiChn + (uint64_t)BR_CHNL_APID_STRIDE * (uint32_t)found.apid,
                           BR_CHNL_APID_STRIDE)) {
            adc5ProbeCode = 6u;
            OSSafeReleaseNULL(adc5ObsMap);
            OSSafeReleaseNULL(adc5WrMap);
            IOLog("fuxi battery: adc5 channel map failed, using battery temp fallback\n");
            return;
        }
        adc5Dev.obs_ch = obsBase + (BR_OBS_APID_STRIDE * (uint32_t)found.apid) / 4u;
        adc5Dev.wr_ch = wrBase;
        adc5Dev.apid = found.apid;
        adc5Dev.owner = found.owner;
        adc5Dev.ready = 0u;
        const int probeRc = sheng_adc5_probe(&adc5Dev);
        if (probeRc != 0) {
            adc5ProbeCode = 5u;
            adc5Dev.obs_ch = nullptr;
            adc5Dev.wr_ch = nullptr;
            OSSafeReleaseNULL(adc5ObsMap);
            OSSafeReleaseNULL(adc5WrMap);
            IOLog("fuxi battery: adc5 probe rc=%d type=0x%x, using battery temp fallback\n",
                  probeRc, (unsigned)adc5Dev.perph_type);
            return;
        }
        adc5ProbeCode = 0u;
        IOLog("fuxi battery: adc5 ready apid=%d owner=%d type=0x%x\n",
              adc5Dev.apid, adc5Dev.owner, (unsigned)adc5Dev.perph_type);
    }

    uint32_t refreshIntervalMs() const {
        if (lastExternal != 1) return kRefreshMs;
        const bool panelOff = (&native_legacy_panel_off &&
                               __atomic_load_n(&native_legacy_panel_off, __ATOMIC_ACQUIRE) != 0);
        if (panelOff) return kRefreshChgOffMs;
        ShengBatterySnapshot s;
        sheng_battmgr_snapshot(&bm, &s);
        if (s.charge_known && s.percent < 15) return kRefreshChgLowSocMs;
        return kRefreshChgMs;
    }

    void recordChargeThermalStats() {
        uint32_t flags = 0u;
        if (chargeThermalEnabled) flags |= 1u << 0;
        if (adc5Dev.ready) flags |= 1u << 1;
        if (chargeThermal.active) flags |= 1u << 2;
        if (chargeThermal.sensor_fallback) flags |= 1u << 3;
        if (chargeThermal.usb_hot) flags |= 1u << 4;
        if (chargeThermal.wls_hot) flags |= 1u << 5;
        flags |= ((uint32_t)chargeThermal.profile & 0x3u) << 8;
        flags |= ((uint32_t)chargeThermal.jeita_tier & 0x3u) << 10;
        flags |= ((uint32_t)chargeThermal.applied_level & 0xfu) << 12;
        flags |= ((uint32_t)adc5ProbeCode & 0xfu) << 16;
        flags |= (lastBoardTherms.valid_mask & 0x3ffu) << 20;
        const int32_t vskinOut = chargeThermal.has_virtual ? chargeThermal.virtual_mc : idleSkinMc;
        __atomic_store_n(&native_charge_thermal_stats[1], vskinOut, __ATOMIC_RELEASE);
        __atomic_store_n(&native_charge_thermal_stats[0], (int32_t)flags, __ATOMIC_RELEASE);
        native_charge_thermal_stats[2] = (lastBoardTherms.valid_mask & SHENG_ADC5_BIT_QUIET) ? lastBoardTherms.quiet_mc : -999999;
        native_charge_thermal_stats[3] = (lastBoardTherms.valid_mask & FUXI_ADC5_BIT_XO) ? lastBoardTherms.xo_mc : -999999;
        native_charge_thermal_stats[4] = (lastBoardTherms.valid_mask & SHENG_ADC5_BIT_WIFI) ? lastBoardTherms.wifi_mc : -999999;
        native_charge_thermal_stats[5] = (lastBoardTherms.valid_mask & SHENG_ADC5_BIT_CHG0) ? lastBoardTherms.charger0_mc : -999999;
        native_charge_thermal_stats[6] = (lastBoardTherms.valid_mask & SHENG_ADC5_BIT_USB) ? lastBoardTherms.usb_mc : -999999;
        const uint32_t ackLvl = bm.thermal_acked >= 0 ? (uint32_t)bm.thermal_acked : 0xffu;
        const uint32_t maxLvl = sheng_battmgr_thermal_level_max(&bm);
        native_charge_thermal_stats[7] = (int32_t)((uint32_t)chargeThermal.applied_level |
                                                   ((ackLvl & 0xffu) << 8) | ((maxLvl & 0xffu) << 16));
        native_charge_thermal_stats[8] = (int32_t)(chargeThermal.applied_fcc_ua / 1000u);
        native_charge_thermal_stats[9] = (int32_t)(bm.fcc_acked / 1000u);
        native_charge_thermal_stats[10] = (int32_t)bm.thermal_sets;
        native_charge_thermal_stats[11] = (int32_t)bm.fcc_sets;
        native_charge_thermal_stats[12] = bm.thermal_result;
        native_charge_thermal_stats[13] = bm.fcc_result;
        native_charge_thermal_stats[14] = (int32_t)adc5FaultTotal;
        native_charge_thermal_stats[15] = (int32_t)ctTicks;
    }

    void clearXoTherm() {
        xoFailStreak = 0u;
        idleSkinMc = -999999;
        if (&native_fuxi_xo_mc)
            __atomic_store_n(&native_fuxi_xo_mc, THERMAL_NONE, __ATOMIC_RELEASE);
    }

    void recordXoThermReading(int32_t xoMc) {
        xoFailStreak = 0u;
        lastBoardTherms.xo_mc = xoMc;
        lastBoardTherms.valid_mask |= FUXI_ADC5_BIT_XO;
        if (&native_fuxi_xo_mc)
            __atomic_store_n(&native_fuxi_xo_mc, xoMc, __ATOMIC_RELEASE);
        __atomic_fetch_add(&native_fuxi_xo_seq, 1u, __ATOMIC_RELEASE);
    }

    void recordXoThermFailure() {
        if (xoFailStreak < kXoFailClearThreshold) xoFailStreak++;
        if (xoFailStreak >= kXoFailClearThreshold) {
            lastBoardTherms.valid_mask &= ~FUXI_ADC5_BIT_XO;
            if (&native_fuxi_xo_mc)
                __atomic_store_n(&native_fuxi_xo_mc, THERMAL_NONE, __ATOMIC_RELEASE);
        }
    }

    int readOneAdc5(uint8_t sid, uint8_t ch, int32_t *mcOut, Adc5DelayCtx *sharedCtx = nullptr) {
        Adc5DelayCtx localCtx = {0u, 0u};
        return sheng_adc5_read_therm_mc(&adc5Dev, sid, ch, &adc5DelayUs, sharedCtx ? sharedCtx : &localCtx, mcOut);
    }

    void sampleActiveChargeTherms(bool wireless) {
        /* Poll only active charging channels (XO + 4 skin NTCs + USB or WLS; never unused cam_flash/pa1/rear_tof
         * or the inactive USB/WLS rail). Share one Adc5DelayCtx across the batch so total IODelay spin stays <=150us.
         * Once the 4 skin NTCs are primed, stagger them 2-per-tick while keeping XO and active USB/WLS every tick. */
        const bool needFullSkin = (lastBoardTherms.valid_mask & SHENG_ADC5_MASK_VIRTUAL) != SHENG_ADC5_MASK_VIRTUAL;
        const bool evenTick = (ctTicks & 1u) == 0u;
        Adc5DelayCtx batchDelay = {0u, 0u};
        int32_t mc = 0;

        int rc = readOneAdc5(FUXI_ADC5_XO_SID, FUXI_ADC5_XO_CH, &mc, &batchDelay);
        if (rc == 0) {
            recordXoThermReading(mc);
        } else {
            adc5FaultTotal++;
            recordXoThermFailure();
            if (rc == -60) return;
        }

        struct ActiveChan { uint8_t sid, ch; uint32_t bit; int32_t *dst; bool enabled; };
        ActiveChan chans[5] = {
            { FUXI_ADC5_MSM_SID,  FUXI_ADC5_MSM_CH,  SHENG_ADC5_BIT_QUIET, &lastBoardTherms.quiet_mc,    needFullSkin || evenTick },
            { FUXI_ADC5_WLAN_SID, FUXI_ADC5_WLAN_CH, SHENG_ADC5_BIT_CPU,   &lastBoardTherms.cpu_mc,      needFullSkin || evenTick },
            { FUXI_ADC5_WIFI_SID, FUXI_ADC5_WIFI_CH, SHENG_ADC5_BIT_WIFI,  &lastBoardTherms.wifi_mc,     needFullSkin || !evenTick },
            { FUXI_ADC5_CHG0_SID, FUXI_ADC5_CHG0_CH, SHENG_ADC5_BIT_CHG0,  &lastBoardTherms.charger0_mc, needFullSkin || !evenTick },
            { wireless ? (uint8_t)FUXI_ADC5_WLS_SID : (uint8_t)FUXI_ADC5_USB_SID,
              wireless ? (uint8_t)FUXI_ADC5_WLS_CH  : (uint8_t)FUXI_ADC5_USB_CH,
              wireless ? (uint32_t)FUXI_ADC5_BIT_WLS : (uint32_t)SHENG_ADC5_BIT_USB,
              wireless ? &lastBoardTherms.wls_mc : &lastBoardTherms.usb_mc,
              true },
        };
        lastBoardTherms.valid_mask &= ~(wireless ? (uint32_t)SHENG_ADC5_BIT_USB : (uint32_t)FUXI_ADC5_BIT_WLS);
        for (unsigned i = 0; i < 5u; ++i) {
            if (!chans[i].enabled) continue;
            rc = readOneAdc5(chans[i].sid, chans[i].ch, &mc, &batchDelay);
            if (rc == 0) {
                *chans[i].dst = mc;
                lastBoardTherms.valid_mask |= chans[i].bit;
            } else {
                adc5FaultTotal++;
                lastBoardTherms.valid_mask &= ~chans[i].bit;
                if (rc == -60) return;
            }
        }
    }

    uint32_t chargeThermalNextPeriodMs(bool fastPoll) const {
        if (fastPoll) {
            const bool panelOff = (&native_legacy_panel_off &&
                                   __atomic_load_n(&native_legacy_panel_off, __ATOMIC_ACQUIRE) != 0);
            const bool cool = chargeThermal.has_virtual && chargeThermal.virtual_mc < 37000 &&
                              !chargeThermal.usb_hot && !chargeThermal.wls_hot;
            return (panelOff && cool) ? kCtPanelOffCoolPollMs : SHENG_CT_POLL_MS;
        }
        const bool xoWarm = (lastBoardTherms.valid_mask & FUXI_ADC5_BIT_XO) != 0u &&
                            lastBoardTherms.xo_mc >= 60000;
        const bool skinWarm = (idleSkinMc != -999999 && idleSkinMc >= 40000);
        return (xoWarm || skinWarm) ? kXoBattWarmPollMs : kXoBattPollMs;
    }

    void pollBatteryXoTherm() {
        ensureAdc5();
        if (!adc5Dev.ready) {
            clearXoTherm();
            return;
        }
        Adc5DelayCtx batchDelay = {0u, 0u};
        int32_t xoMc = 0;
        int rc = readOneAdc5(FUXI_ADC5_XO_SID, FUXI_ADC5_XO_CH, &xoMc, &batchDelay);
        if (rc == 0) {
            recordXoThermReading(xoMc);
        } else {
            adc5FaultTotal++;
            recordXoThermFailure();
            if (rc == -60) return;
        }
        const bool panelOff = (&native_legacy_panel_off &&
                               __atomic_load_n(&native_legacy_panel_off, __ATOMIC_ACQUIRE) != 0);
        if (panelOff) {
            idleSkinMc = -999999;
            return;
        }
        struct SkinChan { uint8_t sid, ch; uint32_t bit; int32_t *dst; };
        SkinChan skinChans[4] = {
            { FUXI_ADC5_MSM_SID,  FUXI_ADC5_MSM_CH,  SHENG_ADC5_BIT_QUIET, &lastBoardTherms.quiet_mc },
            { FUXI_ADC5_WLAN_SID, FUXI_ADC5_WLAN_CH, SHENG_ADC5_BIT_CPU,   &lastBoardTherms.cpu_mc },
            { FUXI_ADC5_WIFI_SID, FUXI_ADC5_WIFI_CH, SHENG_ADC5_BIT_WIFI,  &lastBoardTherms.wifi_mc },
            { FUXI_ADC5_CHG0_SID, FUXI_ADC5_CHG0_CH, SHENG_ADC5_BIT_CHG0,  &lastBoardTherms.charger0_mc },
        };
        for (unsigned i = 0; i < 4u; ++i) {
            int32_t mc = 0;
            rc = readOneAdc5(skinChans[i].sid, skinChans[i].ch, &mc, &batchDelay);
            if (rc == 0) {
                *skinChans[i].dst = mc;
                lastBoardTherms.valid_mask |= skinChans[i].bit;
            } else {
                adc5FaultTotal++;
                lastBoardTherms.valid_mask &= ~skinChans[i].bit;
                if (rc == -60) break;
            }
        }
        ShengBatterySnapshot snap = {};
        sheng_battmgr_snapshot(&bm, &snap);
        ShengCtInput skinIn = {};
        skinIn.battery_mc = snap.temperature_valid ? (int32_t)snap.temperature * 10 : SHENG_CT_TEMP_NONE;
        if ((lastBoardTherms.valid_mask & SHENG_ADC5_MASK_VIRTUAL) == SHENG_ADC5_MASK_VIRTUAL) {
            skinIn.quiet_mc = lastBoardTherms.quiet_mc;
            skinIn.cpu_mc = lastBoardTherms.cpu_mc;
            skinIn.wifi_mc = lastBoardTherms.wifi_mc;
            skinIn.charger0_mc = lastBoardTherms.charger0_mc;
            skinIn.board_valid = 1u;
        }
        uint8_t fb = 0u;
        const int32_t rawSkin = sheng_ct_virtual_raw_mc(&skinIn, &fb);
        idleSkinMc = (rawSkin != SHENG_CT_TEMP_NONE) ? rawSkin : -999999;
    }

    bool chargeThermalShouldRunPid(bool externalConnected) const {
        if (!externalConnected) return false;
        ShengBatterySnapshot snap = {};
        sheng_battmgr_snapshot(&bm, &snap);
        return !(snap.status_known && snap.fully_charged && !snap.charging);
    }

    void updateChargeThermalTimer(bool fastPoll) {
        if (!chargeThermalTimer) return;
        /* Keep ADC5 polling alive whenever awake so MiCode pmk8550_xo_therm (78/80 C)
         * stays fresh on battery / 100%-idle (5 s) as well as under active charging load (2 s). */
        const bool shouldRun = wasUp && chargeThermalEnabled && !systemSleeping;
        if (shouldRun) {
            const uint32_t period = chargeThermalNextPeriodMs(fastPoll);
            if (!chargeThermalArmed || chargeThermalPeriodMs != period) {
                chargeThermalArmed = true;
                chargeThermalPeriodMs = period;
                chargeThermalTimer->setTimeoutMS(period);
            }
        } else if (chargeThermalArmed) {
            chargeThermalArmed = false;
            chargeThermalPeriodMs = 0;
            chargeThermalTimer->cancelTimeout();
        }
    }

    void stepChargeThermal(bool externalConnected) {
        if (!chargeThermalEnabled || !wasUp || systemSleeping) return;
        const uint64_t now = chargeNowMs();
        const uint32_t dtMs = (lastCtMs != 0u && now >= lastCtMs)
                              ? (uint32_t)((now - lastCtMs) > 60000u ? 60000u : (now - lastCtMs))
                              : SHENG_CT_POLL_MS;
        lastCtMs = externalConnected ? now : 0u;

        ShengBatterySnapshot snap = {};
        sheng_battmgr_snapshot(&bm, &snap);

        ShengCtInput in = {};
        in.battery_mc = SHENG_CT_TEMP_NONE;
        in.usb_mc = SHENG_CT_TEMP_NONE;
        in.wls_mc = SHENG_CT_TEMP_NONE;
        in.external = externalConnected ? 1u : 0u;
        in.dt_ms = dtMs;
        in.max_level = sheng_battmgr_thermal_level_max(&bm);

        if (externalConnected) {
            ensureAdc5();
            if (snap.temperature_valid) in.battery_mc = (int32_t)snap.temperature * 10;
            if (adc5Dev.ready) {
                sampleActiveChargeTherms(snap.wireless != 0);
                if ((lastBoardTherms.valid_mask & SHENG_ADC5_MASK_VIRTUAL) == SHENG_ADC5_MASK_VIRTUAL) {
                    in.quiet_mc = lastBoardTherms.quiet_mc;
                    in.cpu_mc = lastBoardTherms.cpu_mc;
                    in.wifi_mc = lastBoardTherms.wifi_mc;
                    in.charger0_mc = lastBoardTherms.charger0_mc;
                    in.board_valid = 1u;
                }
                if (lastBoardTherms.valid_mask & SHENG_ADC5_BIT_USB) {
                    in.usb_mc = lastBoardTherms.usb_mc;
                    in.usb_valid = 1u;
                }
                if (lastBoardTherms.valid_mask & FUXI_ADC5_BIT_WLS) {
                    in.wls_mc = lastBoardTherms.wls_mc;
                    in.wls_valid = 1u;
                }
            } else {
                clearXoTherm();
            }
            const bool panelOff = (&native_legacy_panel_off &&
                                   __atomic_load_n(&native_legacy_panel_off, __ATOMIC_ACQUIRE) != 0);
            in.panel_off = panelOff ? 1u : 0u;
            in.gpu_busy_pm = (&sheng_gpu_busy_pm != nullptr)
                             ? __atomic_load_n(&sheng_gpu_busy_pm, __ATOMIC_RELAXED) : 0u;
            ctTicks++;
        } else {
            const int32_t prevXo = lastBoardTherms.xo_mc;
            const uint32_t prevXoBit = lastBoardTherms.valid_mask & FUXI_ADC5_BIT_XO;
            lastBoardTherms = {};
            lastBoardTherms.xo_mc = prevXo;
            lastBoardTherms.valid_mask = prevXoBit;
            pollBatteryXoTherm();
        }

        ShengCtOutput out = {};
        sheng_ct_step(&chargeThermal, &in, &out);
        if (out.write_due) {
            sheng_battmgr_set_thermal_level(&bm, (int)out.thermal_level);
            sheng_battmgr_set_wls_thermal_level(&bm, snap.wireless ? (int)out.thermal_level : 0);
            sheng_battmgr_set_fcc_ua(&bm, out.fcc_ua);
            const uint32_t fccMa = out.fcc_ua / 1000u;
            if (out.profile != lastCtProfile || out.thermal_level != lastCtLevel || fccMa != lastCtFccMa) {
                lastCtProfile = out.profile;
                lastCtLevel = out.thermal_level;
                lastCtFccMa = fccMa;
                IOLog("fuxi battery: charge-thermal prof=%u v=%d lvl=%u fcc=%umA jeita=%u fb=%u wls=%u\n",
                      (unsigned)out.profile, (int)out.virtual_mc, (unsigned)out.thermal_level,
                      (unsigned)fccMa, (unsigned)out.jeita_tier, (unsigned)out.sensor_fallback,
                      (unsigned)(snap.wireless ? 1u : 0u));
            }
        }
        recordChargeThermalStats();
    }

    static void chargeThermalAction(OSObject *owner, IOTimerEventSource *sender) {
        AppleSmartBattery *self = OSDynamicCast(AppleSmartBattery, owner);
        if (!self) return;
        self->chargeThermalArmed = false;
        self->chargeThermalPeriodMs = 0;
        if (!self->wasUp || !self->chargeThermalEnabled || self->systemSleeping)
            return;
        const bool ext = self->lastExternal == 1;
        bool runPid = false;
        if (ext) {
            runPid = self->chargeThermalShouldRunPid(true);
            if (runPid) {
                const uint8_t prevLvl = self->chargeThermal.applied_level;
                const uint8_t prevJeita = self->chargeThermal.jeita_tier;
                const uint8_t prevUsbHot = self->chargeThermal.usb_hot;
                const uint8_t prevWlsHot = self->chargeThermal.wls_hot;
                self->stepChargeThermal(true);
                self->syncChargeLimit();
                if (self->published &&
                    ((prevLvl > 0u) != (self->chargeThermal.applied_level > 0u) ||
                     (prevJeita > 0u) != (self->chargeThermal.jeita_tier > 0u) ||
                     prevUsbHot != self->chargeThermal.usb_hot ||
                     prevWlsHot != self->chargeThermal.wls_hot)) {
                    self->publish();
                }
                self->pump();
            } else {
                self->lastCtMs = 0;
                self->pollBatteryXoTherm();
                self->syncChargeLimit();
                self->pump();
                self->recordChargeThermalStats();
            }
        } else {
            self->pollBatteryXoTherm();
            self->recordChargeThermalStats();
        }
        if (self->wasUp && !self->systemSleeping) {
            const uint32_t period = self->chargeThermalNextPeriodMs(runPid);
            self->chargeThermalArmed = true;
            self->chargeThermalPeriodMs = period;
            sender->setTimeoutMS(period);
        }
    }

    void syncChargeLimit() {
        static const char kModeOff[] SHENG_BAT_DC = "off";
        static const char kModeNav[] SHENG_BAT_DC = "nav";
        static const char kModeGlobal[] SHENG_BAT_DC = "global";
        const uint32_t userLimit = sheng_power_read_charge_limit();
        uint32_t limit = userLimit;
        if (userLimit == 0u) {
            ShengBatterySnapshot s;
            sheng_battmgr_snapshot(&bm, &s);
            int32_t maxSocMc = THERMAL_NONE;
            ShengThermalBoostSnapshot tsnap;
            if (&sheng_thermal_boost_snapshot && sheng_thermal_boost_snapshot(&tsnap)) {
                for (unsigned d = 0; d < 3; ++d) {
                    if (tsnap.cpu_mc[d] != THERMAL_NONE && (maxSocMc == THERMAL_NONE || tsnap.cpu_mc[d] > maxSocMc))
                        maxSocMc = tsnap.cpu_mc[d];
                }
                if (tsnap.gpu_mc != THERMAL_NONE && (maxSocMc == THERMAL_NONE || tsnap.gpu_mc > maxSocMc))
                    maxSocMc = tsnap.gpu_mc;
            }
            const int32_t battTempMc = s.temperature_valid ? (int32_t)s.temperature * 10 : THERMAL_NONE;
            const bool ctFresh = chargeThermalEnabled && chargeThermal.has_virtual &&
                                 !(s.status_known && s.fully_charged && !s.charging);
            const int32_t virtSkinMc = ctFresh ? chargeThermal.virtual_mc : THERMAL_NONE;
            limit = sheng_battery_thermal_bypass_step_v2(
                &thermalBypassState, thermalBypassEnabled ? 1 : 0, userLimit,
                (s.external_known && s.external) ? 1 : 0, s.present ? s.percent : -1,
                maxSocMc, battTempMc, virtSkinMc, chargeNowMs());
        } else {
            thermalBypassState = {};
        }
        sheng_battmgr_set_charge_limit(&bm, limit);
        const uint8_t activeMode = bm.charge_suspended_by_us ? (bm.smart_chg_mode ? bm.smart_chg_mode : 1u) : 0u;
        const uint8_t activePct = bm.charge_suspended_by_us ? bm.smart_chg_applied_pct : 0u;
        const uint32_t rb = ((bm.valid >> BmSmartChg) & 1u) ? (uint32_t)bm.value[BmSmartChg] : 0xffffffffu;
        if (activeMode != lastSmartChgMode || activePct != lastSmartChgPct) {
            lastSmartChgMode = activeMode;
            lastSmartChgPct = activePct;
            const char *mode = activeMode == 2 ? kModeGlobal : activeMode == 1 ? kModeNav : kModeOff;
            IOLog("fuxi battery: smart_chg %s %u%% rb=0x%x\n", mode, (unsigned)activePct, rb);
        }
        const bool faulted = bm.charge_limit_faulted != 0;
        if (faulted && !lastChargeFaulted) {
            IOLog("fuxi battery: smart_chg %u%% fault res=%d rb=0x%x\n",
                  (unsigned)bm.charge_limit_pct, (int)bm.suspend_result, rb);
        }
        lastChargeFaulted = faulted;
    }

    void pump() {
        if (!wasUp || systemSleeping) return;
        if (auth.pending || sheng_battmgr_busy(&bm)) return;
        uint8_t out[SHENG_CHARGE_REQUEST_BYTES];
        uint32_t n = sheng_battmgr_next(&bm, out);
        if (!n) {
            if (auth.state == ChargeHostRole) {
                if (&qcom_dwc3_usb_host_attached && qcom_dwc3_usb_host_attached()) {
                    auth.host_ready = -16; /* -EBUSY: never swap data role when attached to Mac/PC USB host */
                } else {
                    syncChargeAuthDfp();
                    auth.host_ready = qcom_ucsi_data_host ? qcom_ucsi_data_host() : -95;
                    if (!auth.host_ready && qcom_ucsi_request_data_host) ucsiSend(qcom_ucsi_request_data_host(ucsiOut));
                }
            }
            n = sheng_charge_auth_next(&auth, chargeNowMs(), out);
            syncChargeAuthDfp();
            if (sheng_charge_auth_in_mipps_exchange(auth.state))
                sheng_battmgr_hr_guard_note_mipps(&hrGuard, chargeNowMs());
        }
        if (!n) {
            const uint32_t delay = sheng_charge_auth_wait_ms(&auth, chargeNowMs());
            if (delay) authTimer->setTimeoutMS(delay);
            return;
        }
        if (sheng_adsp_send(channel, out, n)) native_battery_stats[15] = native_battery_stats[15] + 1;
        request->setTimeoutMS(kRequestMs);
    }

    void number(const char *key, int64_t value, unsigned bits = 32) {
        const OSSymbol *symbol = OSSymbol::withCString(key);
        OSNumber *n = OSNumber::withNumber((unsigned long long)value, bits);
        if (symbol && n) setPSProperty(symbol, n);
        OSSafeReleaseNULL(n); OSSafeReleaseNULL(symbol);
    }
    void text(const char *key, const char *value) {
        const OSSymbol *symbol = OSSymbol::withCString(key);
        OSString *str = OSString::withCString(value);
        if (symbol && str) setPSProperty(symbol, str);
        OSSafeReleaseNULL(str); OSSafeReleaseNULL(symbol);
    }
    void flag(const char *key, bool value) {
        const OSSymbol *symbol = OSSymbol::withCString(key);
        if (symbol) setPSProperty(symbol, value ? kOSBooleanTrue : kOSBooleanFalse);
        OSSafeReleaseNULL(symbol);
    }
    static void dictNumber(OSDictionary *dict, const char *key, int64_t value, unsigned bits = 32) {
        OSNumber *n = OSNumber::withNumber((unsigned long long)value, bits);
        if (n) { dict->setObject(key, n); n->release(); }
    }
    void initSerial() {
        uint64_t h = 14695981039346656037ULL;
        IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
        OSData *id = chosen ? OSDynamicCast(OSData, chosen->getProperty("unique-chip-id")) : nullptr;
        if (id && id->getLength() > 0 && id->getBytesNoCopy()) {
            const uint8_t *p = static_cast<const uint8_t *>(id->getBytesNoCopy());
            const unsigned len = id->getLength();
            for (unsigned i = 0; i < len; ++i) { h ^= p[i]; h *= 1099511628211ULL; }
            snprintf(serialBuf, sizeof(serialBuf), "FUXI%012llX", (unsigned long long)(h & 0xffffffffffffULL));
        } else {
            snprintf(serialBuf, sizeof(serialBuf), "FUXIBP4G4500");
        }
        if (chosen) chosen->release();
    }

    void recordRaw() {
        static const int fields[7] = {BmCapacity, BmGauge1Remaining, BmGauge1Full, BmWlsOnline, BmWlsVoltage, BmTemperature, BmCurrent};
        for (unsigned i = 0; i < 7; ++i) native_battery_raw[i] = (bm.valid >> fields[i]) & 1u ? bm.value[fields[i]] : -999999;
        native_battery_raw[7] = (int32_t)(bm.valid & 0xffffffffu);
        native_battery_raw[8] = bm.last_timeout;
        native_battery_raw[9] = (int32_t)(bm.valid >> 32);
        static const int charger[13] = {BmUsbOnline, BmUsbType, BmUsbAdapter, BmRealType, BmUsbLimit, BmUsbMax, BmUsbVoltage, BmUsbCurrent,
                                        BmStatus, BmChargeType, BmThermalLevel, BmChargeCurrent, BmPowerMax};
        static const int milli[13] = {0, 0, 0, 0, 1, 1, 1, 1, 0, 0, 0, 1, 0};
        const int usbOn = ((bm.valid >> BmUsbOnline) & 1u) ? (bm.value[BmUsbOnline] != 0) : -1;
        const int wlsOn = ((bm.valid >> BmWlsOnline) & 1u) ? (bm.value[BmWlsOnline] != 0) : -1;
        const int adapType = ((bm.valid >> BmUsbAdapter) & 1u) ? bm.value[BmUsbAdapter] : 0;
        const int realType = ((bm.valid >> BmRealType) & 1u) ? bm.value[BmRealType] : 0;
        const bool usbHost = (&qcom_dwc3_usb_host_attached && qcom_dwc3_usb_host_attached());
        // Native iPhone 17 TriStar/brick-ID keeps AppleUSBXDCI off for dedicated wall bricks
        // (BC1.2 DCP=2 / HVDCP=5) so they never hold kPowerStateOn / kIOPMPreventIdleSleep.
        // Never classify SDP(1), CDP(3), PD(6..8, including USB-C laptops), or enumerated hosts as brick-only.
        const bool isDedicatedBrick = (usbOn == 1) && !usbHost &&
            ((realType == 2 || realType == 5) ||
             ((adapType == 2 || adapType == 5) && realType != 1 && realType != 3 && !(realType >= 6 && realType <= 8)));
        __atomic_store_n(&gDedicatedWallCharger, isDedicatedBrick ? 1u : 0u, __ATOMIC_RELEASE);
        if (usbOn >= 0 && qcom_dwc3_vbus) qcom_dwc3_vbus(usbOn);
        if ((usbOn >= 0 || wlsOn >= 0) && sheng_touch_charger_changed)
            sheng_touch_charger_changed((usbOn == 1 || wlsOn == 1) ? 1 : 0);
        for (unsigned i = 0; i < 13; ++i)
            native_charger_stats[i] = (bm.valid >> charger[i]) & 1u ? (milli[i] ? bm.value[charger[i]] / 1000 : bm.value[charger[i]]) : -1;
        static const int bits[4] = {BmAuthentic, BmPdVerified, BmInputSuspend, BmSmartChg};
        uint32_t flags = 0;
        for (unsigned i = 0; i < 4; ++i)
            if ((bm.valid >> bits[i]) & 1u)
                flags |= ((bm.value[bits[i]] != 0) ? (1u << i) : 0u) | (1u << (i + 8));
        flags |= ((uint32_t)bm.charge_limit_pct & 0xffu) << 16;
        if (bm.charge_suspended_by_us) flags |= 1u << 24;
        if (bm.charge_limit_faulted) flags |= 1u << 25;
        flags |= ((uint32_t)bm.smart_chg_mode & 0x3u) << 26;
        if ((bm.valid >> BmSmartChg) & 1u) flags |= ((uint32_t)bm.value[BmSmartChg] & 0xfu) << 28;
        native_charger_stats[13] = (int32_t)flags;
        native_charger_stats[14] = (int32_t)(bm.limit_sets | bm.limit_tries << 8 | (uint32_t)(bm.limit_port & 0xff) << 16);
        native_charger_stats[15] = bm.limit_result;
    }

    void publish() {
        if (systemSleeping) return;
        syncChargeLimit();
        ShengBatterySnapshot s;
        sheng_battmgr_snapshot(&bm, &s);
        int debouncedExternal = s.external;
        const int debounceState = sheng_battmgr_ac_debounce(
            &acDebounce, s.external_known, s.external,
            (!s.wireless && ucsiExplicitlyDisconnected()) ? 1 : 0, chargeNowMs(), &debouncedExternal);
        const bool acPendingDrop = debounceState == BmAcDebouncePending;
        if (acPendingDrop) {
            if (!acDebounceArmed && acDebounceTimer && !systemSleeping) {
                acDebounceArmed = true;
                acDebounceTimer->setTimeoutMS(SHENG_AC_DEBOUNCE_STEP_MS);
            }
            s.external = debouncedExternal;
            if (s.external) { s.warn = 0; s.critical = 0; }
        } else if (acDebounceArmed && acDebounceTimer) {
            acDebounceArmed = false;
            acDebounceTimer->cancelTimeout();
        }
        if (s.voltage_mv > 0 && bootVoltageMv <= 0) bootVoltageMv = s.voltage_mv;
        if (s.external_known) {
            __atomic_store_n(&sheng_battery_ac_connected, s.external ? 1 : 0, __ATOMIC_RELEASE);
            if (sheng_power_policy_set_ac) {
                sheng_power_policy_set_ac(s.external ? 1 : 0);
            } else if (&sheng_pm_settings_mask) {
                if (s.external)
                    __atomic_fetch_or(&sheng_pm_settings_mask, (uint32_t)SHENG_PM_BIT_AC_CONNECTED, __ATOMIC_RELEASE);
                else
                    __atomic_fetch_and(&sheng_pm_settings_mask, ~(uint32_t)SHENG_PM_BIT_AC_CONNECTED, __ATOMIC_RELEASE);
            }
        }
        native_battery_stats[1] = s.percent; native_battery_stats[2] = s.voltage_mv; native_battery_stats[3] = s.current_ma;
        native_battery_stats[4] = s.temperature;
        native_battery_stats[5] = s.present | s.external << 1 | s.charging << 2 | s.fully_charged << 3 |
                                  bm.enabled << 4 | s.wireless << 5;
        native_battery_stats[10] = (bm.valid >> BmUsbType) & 1u ? bm.value[BmUsbType] : -1;
        native_battery_stats[11] = s.full_mah; native_battery_stats[12] = s.design_mah; native_battery_stats[13] = s.cycles;
        recordRaw();
        const int change = sheng_battmgr_power_change(&lastExternal, s.external_known, s.external);
        if (s.external_known) {
            const bool ext = s.external != 0;
            IOPMrootDomain *root = IOService::getPMRootDomain();
            if (sheng_battmgr_root_ac_sync(&rootAcSent, s.external_known, s.external, root != nullptr)) {
                root->receivePowerNotification(
                    ext ? (kIOPMSetACAdaptorConnected | kIOPMSetValue) : kIOPMSetACAdaptorConnected);
            }
            if ((change == BmPowerConnected || change == BmPowerDisconnected) && !systemSleeping && root) {
                const bool panelOff = (&native_legacy_panel_off &&
                                       __atomic_load_n(&native_legacy_panel_off, __ATOMIC_ACQUIRE) != 0);
                const bool wakeOnAc = sheng_power_bit_enabled(SHENG_PM_BIT_WAKE_ON_AC);
                if (sheng_battmgr_should_request_user_active(change, wakeOnAc ? 1 : 0, panelOff ? 1 : 0)) {
                    root->requestUserActive(this, ext ? "fuxi ac connected" : "fuxi ac disconnected");
                }
            }
        }
        if (chargeThermalEnabled && s.external_known) {
            const bool ext = s.external != 0;
            const bool runPid = ext && !(s.status_known && s.fully_charged && !s.charging);
            if (change == BmPowerDisconnected ||
                (runPid && (change == BmPowerConnected || !chargeThermal.active))) {
                stepChargeThermal(ext);
                syncChargeLimit();
            } else if (ext && !runPid) {
                lastCtMs = 0;
            }
            updateChargeThermalTimer(runPid);
            if (change != BmPowerSame && refresh && !systemSleeping) refresh->setTimeoutMS(refreshIntervalMs());
        }
        if (!published && !s.charge_known) return;
        const int adapterNomMv = sheng_battmgr_adapter_nominal_mv(s.adapter_mv);
        const bool isCharging = s.status_known ? s.charging : (s.external && s.percent < 100);
        const uint32_t slowChargingReason = sheng_battmgr_slow_charging_reason(
            s.external, s.charging, s.wireless, s.adapter_family, s.adapter_watts, s.adapter_ma,
            (chargeThermalEnabled && chargeThermal.active) ? (uint32_t)chargeThermal.applied_level : 0u,
            (chargeThermalEnabled && chargeThermal.active) ? (uint32_t)chargeThermal.jeita_tier : 0u,
            (chargeThermalEnabled && chargeThermal.active) ? (int)chargeThermal.usb_hot : 0,
            (chargeThermalEnabled && chargeThermal.active) ? (int)chargeThermal.wls_hot : 0);
        const int tempC = sheng_battmgr_quantize_temp_c(s.temperature_valid, s.temperature);
        const ShengBatteryStatusKey statusKey = {
            s.percent,
            s.external,
            isCharging ? 1 : 0,
            s.status_known ? s.fully_charged : 0,
            s.charge_inhibited,
            s.warn,
            s.critical,
            s.health_good,
            s.adapter_family,
            statusQuantizeAdapterWatts(s.adapter_watts),
            adapterNomMv,
            statusQuantizeAdapterMa(s.adapter_ma),
            acPendingDrop ? 1 : 0,
            slowChargingReason,
            tempC,
        };
        const uint64_t nowMs = chargeNowMs();
        const uint64_t heartbeatMs = s.external ? kStatusHeartbeatChgMs : kStatusHeartbeatBattMs;
        const bool firstPublish = !published;
        if (!firstPublish && !sheng_battmgr_should_notify_status(&lastStatusKey, &statusKey,
                                                                 hasLastStatusKey ? 1 : 0,
                                                                 nowMs, lastNotifyMs, heartbeatMs)) {
            return;
        }
        setBatteryInstalled(s.present);
        if (s.external_known) {
            setExternalConnected(s.external);
            if (!acPendingDrop) setExternalChargeCapable(s.external && !s.charge_inhibited);
            flag("AppleRawExternalConnected", s.external);
        }
        if (s.external_known && !acPendingDrop) {
            setIsCharging(isCharging);
            if (s.status_known) flag("FullyCharged", s.fully_charged);
        }
        setAtWarnLevel(s.warn);
        setAtCriticalLevel(s.critical);
        setCurrentCapacity((unsigned)s.percent);
        setMaxCapacity(100);
        setVoltage((unsigned)(s.voltage_mv > 0 ? s.voltage_mv : 0));
        setAmperage(s.current_ma);
        if (s.cycles > 0 || (s.cycles == 0 && ((bm.valid >> BmCycles) & 1u))) setCycleCount((unsigned)s.cycles);
        const int tte = s.time_to_empty_min >= 0 ? s.time_to_empty_min : 0xffff;
        const int ttf = s.time_to_full_min >= 0 ? s.time_to_full_min : 0xffff;
        if (!acPendingDrop) {
            setTimeRemaining(s.current_ma == 0 ? 0 : (s.charging ? ttf : tte));
            setAdapterInfo(s.external ? (s.adapter_watts > 0 ? s.adapter_watts : 1) : 0);
        }
        text(kIOPMPSBatteryHealthKey, s.health_good ? "Good" : "Check Battery");
        number("PermanentFailureStatus", 0);
        number("InstantAmperage", s.current_ma);
        if (s.voltage_mv > 0) {
            number("AppleRawBatteryVoltage", s.voltage_mv);
            number("BootVoltage", bootVoltageMv);
        }
        number("AvgTimeToEmpty", tte, 16);
        number("AvgTimeToFull", ttf, 16);
        number("BestAdapterIndex", 0);
        clock_sec_t wallSecs = 0;
        clock_nsec_t wallNsecs = 0;
        clock_get_calendar_nanotime(&wallSecs, &wallNsecs);
        if (wallSecs > 0) number("UpdateTime", (int64_t)(uint32_t)wallSecs, 32);
        if (s.temperature_valid) {
            number("Temperature", s.temperature);
            number("VirtualTemperature", s.temperature);
        }
        if (s.raw_mah > 0) number("AppleRawCurrentCapacity", s.raw_mah);
        if (s.full_mah > 0) { number("AppleRawMaxCapacity", s.full_mah); number("NominalChargeCapacity", s.full_mah); }
        if (s.design_mah > 0) number("DesignCapacity", s.design_mah);
        const int maxCapPct = s.max_capacity_percent > 0
                              ? s.max_capacity_percent
                              : sheng_battmgr_max_capacity_percent(s.full_mah, s.design_mah);
        if (maxCapPct > 0) number("MaximumCapacityPercent", maxCapPct);
        if (serialBuf[0]) text("Serial", serialBuf);
        if (OSDictionary *batteryData = OSDictionary::withCapacity(14)) {
            if (s.cycles > 0 || (s.cycles == 0 && ((bm.valid >> BmCycles) & 1u))) dictNumber(batteryData, "CycleCount", s.cycles);
            if (s.design_mah > 0) dictNumber(batteryData, "DesignCapacity", s.design_mah);
            if (s.full_mah > 0) {
                dictNumber(batteryData, "FullChargeCapacity", s.full_mah);
                dictNumber(batteryData, "MaxCapacity", s.full_mah);
                dictNumber(batteryData, "NominalChargeCapacity", s.full_mah);
            }
            if (maxCapPct > 0) dictNumber(batteryData, "MaximumCapacityPercent", maxCapPct);
            dictNumber(batteryData, "PermanentFailureStatus", 0);
            dictNumber(batteryData, "StateOfCharge", s.percent);
            if (s.voltage_mv > 0) dictNumber(batteryData, "Voltage", s.voltage_mv);
            if (s.temperature_valid) {
                dictNumber(batteryData, "Temperature", s.temperature);
                dictNumber(batteryData, "VirtualTemperature", s.temperature);
            }
            dictNumber(batteryData, "Flags", s.charging ? 0 : 0x0080);
            if (serialBuf[0]) {
                OSString *ser = OSString::withCString(serialBuf);
                if (ser) { batteryData->setObject("Serial", ser); ser->release(); }
            }
            const OSSymbol *bdKey = OSSymbol::withCString("BatteryData");
            if (bdKey) setPSProperty(bdKey, batteryData);
            OSSafeReleaseNULL(bdKey);
            batteryData->release();
        }
        if (!acPendingDrop) {
            static const char kChargerData[] SHENG_BAT_DC = "ChargerData";
            static const char kIsCharging[] SHENG_BAT_DC = "IsCharging";
            static const char kNotChargingReason[] SHENG_BAT_DC = "NotChargingReason";
            static const char kSlowChargingReason[] SHENG_BAT_DC = "SlowChargingReason";
            static const char kChargingCurrent[] SHENG_BAT_DC = "ChargingCurrent";
            static const char kChargingVoltage[] SHENG_BAT_DC = "ChargingVoltage";
            static const char kChargerVBUS[] SHENG_BAT_DC = "ChargerVBUS";
            static const char kChargerIBUS[] SHENG_BAT_DC = "ChargerIBUS";
            if (OSDictionary *cdata = OSDictionary::withCapacity(8)) {
                const uint32_t notChargingReason = (!s.external || s.charging) ? 0u : (s.charge_inhibited ? 0x400000u : 0x1u);
                const int chargingCurrentMa = s.charging
                    ? (s.current_ma > 0 ? s.current_ma
                       : (((bm.valid >> BmChargeCurrent) & 1u) && bm.value[BmChargeCurrent] > 0
                          ? bm.value[BmChargeCurrent] / 1000
                          : s.charger_ibus_ma))
                    : 0;
                dictNumber(cdata, kIsCharging, s.charging ? 1u : 0u);
                dictNumber(cdata, kNotChargingReason, notChargingReason);
                dictNumber(cdata, kSlowChargingReason, slowChargingReason);
                dictNumber(cdata, kChargingCurrent, chargingCurrentMa);
                dictNumber(cdata, kChargingVoltage, (s.charging && s.voltage_mv > 0) ? s.voltage_mv : 0);
                dictNumber(cdata, kChargerVBUS, s.charger_vbus_mv);
                dictNumber(cdata, kChargerIBUS, s.charger_ibus_ma);
                const OSSymbol *key = OSSymbol::withCString(kChargerData);
                if (key) setPSProperty(key, cdata);
                OSSafeReleaseNULL(key);
                cdata->release();
            }
            if (OSDictionary *adapter = OSDictionary::withCapacity(8)) {
                const uint64_t family64 = (uint64_t)(int64_t)(int32_t)s.adapter_family;
                const bool isWireless = s.external && (s.wireless || sheng_battmgr_family_is_wireless(s.adapter_family));
                dictNumber(adapter, kIOPMPSAdapterDetailsFamilyKey, (int64_t)family64, 64);
                adapter->setObject("IsWireless", isWireless ? kOSBooleanTrue : kOSBooleanFalse);
                if (s.external) {
                    dictNumber(adapter, kIOPMPSAdapterDetailsWattsKey, s.adapter_watts);
                    dictNumber(adapter, kIOPMPSAdapterDetailsVoltage, adapterNomMv);
                    dictNumber(adapter, kIOPMPSAdapterDetailsAmperageKey, s.adapter_ma);
                    dictNumber(adapter, "AdapterPowerTier", sheng_battmgr_adapter_power_tier(s.adapter_watts));
                    OSString *desc = OSString::withCString(sheng_battmgr_adapter_description(s.adapter_family));
                    if (desc) { adapter->setObject("Description", desc); desc->release(); }
                }
                const OSSymbol *key = OSSymbol::withCString(kIOPMPSAdapterDetailsKey);
                if (key) setPSProperty(key, adapter);
                OSSafeReleaseNULL(key);
                if (OSArray *rawAdapters = OSArray::withCapacity(1)) {
                    if (s.external) rawAdapters->setObject(adapter);
                    const OSSymbol *rawKey = OSSymbol::withCString("AppleRawAdapterDetails");
                    if (rawKey) setPSProperty(rawKey, rawAdapters);
                    OSSafeReleaseNULL(rawKey);
                    rawAdapters->release();
                }
                adapter->release();
            }
        }
        if (firstPublish) {
            published = true;
            registerService();
            native_battery_stats[0] = 4;
            printf("[fuxi-battery] published AppleSmartBattery: pct=%d%% mv=%d ma=%d ext=%d(usb=%d wls=%d) chg=%d full=%d cap=%d/%d(%d%%) cyc=%d temp=%d(%d)\n",
                   s.percent, s.voltage_mv, s.current_ma, s.external, s.usb_online, s.wireless, s.charging, s.fully_charged,
                   s.full_mah, s.design_mah, maxCapPct, s.cycles, s.temperature, s.temperature_valid);
        }
        lastStatusKey = statusKey;
        hasLastStatusKey = true;
        lastNotifyMs = nowMs;
        updateStatus();
    }

    void counters() {
        native_battery_stats[6] = (int32_t)bm.cycles_done;
        native_battery_stats[7] = (int32_t)bm.responses;
        native_battery_stats[8] = (int32_t)(bm.timeouts | bm.errors << 16);
        native_battery_stats[9] = (int32_t)bm.notifications;
        native_battery_stats[14] = (native_battery_stats[14] & 0xffff) | (int32_t)(bm.ignored << 16);
        native_charger_auth_stats[0] = (int32_t)auth.state;
        native_charger_auth_stats[1] = (int32_t)auth.generation;
        native_charger_auth_stats[2] = auth.result; native_charger_auth_stats[3] = auth.last_result;
        native_charger_auth_stats[4] = (int32_t)auth.gauge_verified; native_charger_auth_stats[5] = (int32_t)auth.adapter_verified;
        native_charger_auth_stats[6] = auth.pending ? (int32_t)(auth.opcode | auth.property << 8) : 0;
        native_charger_auth_stats[7] = (int32_t)auth.reads; native_charger_auth_stats[8] = (int32_t)auth.writes;
        native_charger_auth_stats[9] = (int32_t)auth.errors; native_charger_auth_stats[10] = (int32_t)auth.timeouts;
        native_charger_auth_stats[11] = (int32_t)auth.retries; native_charger_auth_stats[12] = auth.host_ready;
        native_charger_auth_stats[13] = (int32_t)auth.diagnostic_valid;
        for (unsigned i = 0; i < ChargeDiagnosticCount; ++i)
            native_charger_auth_stats[14 + i] = (auth.diagnostic_valid >> i) & 1 ? auth.diagnostic[i] : -1;
        native_charger_auth_stats[29] = (int32_t)((uint32_t)hrGuard.resets |
                                                  (hrGuard.blocked ? 0x100u : 0u) |
                                                  ((uint32_t)hrGuard.last_state << 16));
        recordChargeThermalStats();
        if ((auth.state == ChargeDone || auth.state == ChargeFailed) &&
            (auth.generation != lastLoggedAuthGen || auth.state != lastLoggedAuthState)) {
            lastLoggedAuthGen = auth.generation;
            lastLoggedAuthState = auth.state;
            uint32_t ucsiGen = 0, ucsiSt = 0;
            if (qcom_ucsi_connection) (void)qcom_ucsi_connection(&ucsiGen, &ucsiSt);
            const bool usbHost = (&qcom_dwc3_usb_host_attached && qcom_dwc3_usb_host_attached());
            printf("[fuxi-charge] %s gen=%u fg=%#x adp=%u svid=%#x pdo2=%#x pwr=%dW mode=%d pdver=%d icl=%dmA ucsi=%u/%#x host=%d/%u res=%d err=%u\n",
                   auth.state == ChargeDone ? "OK" : "FAIL",
                   auth.generation, auth.gauge_verified, auth.adapter_verified,
                   (unsigned)((auth.diagnostic_valid >> ChargeAdapterSvid) & 1u ? auth.diagnostic[ChargeAdapterSvid] : 0),
                   (unsigned)((auth.diagnostic_valid >> ChargePdo2) & 1u ? auth.diagnostic[ChargePdo2] : 0),
                   (int)((auth.diagnostic_valid >> ChargePowerMax) & 1u ? auth.diagnostic[ChargePowerMax] : -1),
                   (int)((auth.diagnostic_valid >> ChargeFastMode) & 1u ? auth.diagnostic[ChargeFastMode] : -1),
                   (int)(((bm.valid >> BmPdVerified) & 1u) ? bm.value[BmPdVerified] : -1),
                   (int)(((bm.valid >> BmUsbLimit) & 1u) ? bm.value[BmUsbLimit] / 1000 : -1),
                   ucsiGen, ucsiSt, auth.host_ready, usbHost ? 1u : 0u, auth.result, auth.errors);
        }
    }

    void handle(int result) {
        if (systemSleeping) {
            counters();
            return;
        }
        if (result == BmCycleDone) {
            publish();
            const uint64_t now = chargeNowMs();
            const int usbOn = ((bm.valid >> BmUsbOnline) & 1u) ? bm.value[BmUsbOnline] : -1;
            const int pdVer = ((bm.valid >> BmPdVerified) & 1u) ? bm.value[BmPdVerified] : -1;
            const int realType = ((bm.valid >> BmRealType) & 1u) ? bm.value[BmRealType] : 0;
            const int adapType = ((bm.valid >> BmUsbAdapter) & 1u) ? bm.value[BmUsbAdapter] : 0;
            const int capCenti = ((bm.valid >> BmCapacity) & 1u) ? bm.value[BmCapacity] : -1;
            const int batStatus = ((bm.valid >> BmStatus) & 1u) ? bm.value[BmStatus] : 0;
            const bool isPd = (realType >= 6 && realType <= 8) || (adapType >= 6 && adapType <= 8);
            const bool highSoc = (capCenti >= 9000) || (batStatus == 4);
            const bool vbusCollapsed = ((bm.valid >> BmUsbVoltage) & 1u) && bm.value[BmUsbVoltage] < 500000;
            const bool usbHostBusy = (&qcom_dwc3_usb_host_attached && qcom_dwc3_usb_host_attached());
            const bool canRecoverAuth =
                (auth.state == ChargeDone && auth.adapter_verified) ||
                (auth.state == ChargeFailed && auth.result == -16 && !usbHostBusy) ||
                (auth.state == ChargeFailed && auth.result == -60);
            if (usbOn == 0 && !usbDisconnected && vbusCollapsed) {
                noteUsbDrop(ucsiExplicitlyDisconnected(), true, now);
            } else if (usbOn > 0 && isPd && pdVer == 0 && canRecoverAuth &&
                       !reauthTriedThisAttach && !hrGuard.blocked && !highSoc &&
                       (lastReauthMs == 0 || now - lastReauthMs >= 15000)) {
                reauthTriedThisAttach = true;
                lastReauthMs = now;
                sheng_charge_auth_reconnect(&auth, now);
                authTimer->cancelTimeout();
                sheng_charge_auth_observe(&auth, 1, 6, now);
                syncChargeAuthDfp();
            } else if (!observeCable() && usbOn >= 0) {
                int type = adapType;
                if (!type && ((bm.valid >> BmUsbType) & 1u)) type = bm.value[BmUsbType];
                if (type < 6 && realType >= 6 && realType <= 8) type = realType;
                if (hrGuard.blocked && type >= 6 && type <= 8) type = 5;
                observeChargeAuth(usbOn, type, now);
            }
        }
        pump();
        counters();
    }

    static void inboxAction(OSObject *owner, IOInterruptEventSource *, int) {
        AppleSmartBattery *self = OSDynamicCast(AppleSmartBattery, owner);
        if (!self || !self->channel) return;
        if (__atomic_exchange_n(&self->channelChanged, 0u, __ATOMIC_ACQ_REL)) {
            const bool up = __atomic_load_n(&self->channelUp, __ATOMIC_ACQUIRE) != 0;
            if (__atomic_exchange_n(&self->channelLost, 0u, __ATOMIC_ACQ_REL) || (!up && self->wasUp)) {
                self->request->cancelTimeout();
                self->authTimer->cancelTimeout();
                if (self->ucsiTimer) self->ucsiTimer->cancelTimeout();
                self->ucsiPending = false;
                if (self->acDebounceTimer) self->acDebounceTimer->cancelTimeout();
                self->acDebounceArmed = false;
                if (self->chargeThermalTimer) self->chargeThermalTimer->cancelTimeout();
                self->chargeThermalArmed = false;
                self->chargeThermalPeriodMs = 0;
                self->lastCtMs = 0;
                self->hasLastStatusKey = false;
                self->clearXoTherm();
                sheng_ct_init(&self->chargeThermal);
                self->acDebounce.drop_pending = 0; self->acDebounce.confirms = 0;
                self->lastSmartChgMode = self->lastSmartChgPct = 0;
                self->lastChargeFaulted = false;
                sheng_battmgr_init(&self->bm);
                sheng_charge_auth_init(&self->auth, self->chargeAuthEnabled ? &kChargeCrypto : nullptr);
                self->syncChargeAuthDfp();
                __atomic_store_n(&gDedicatedWallCharger, 0u, __ATOMIC_RELEASE);
                self->cableKnown = self->usbDisconnected = self->reauthTriedThisAttach = false;
                self->resetHardResetGuard();
                self->lastLoggedAuthGen = 0; self->lastLoggedAuthState = ChargeIdle;
                self->bm.sdp_limit_ua = self->sdpLimit;
                self->wasUp = false;
            }
            const bool before = self->wasUp;
            self->wasUp = up;
            if (up && !before) {
                self->ensureSleepInterest();
                self->syncChargeLimit();
                native_battery_stats[0] = self->published ? 4 : 3;
                uint8_t enable[SHENG_BATTMGR_ENABLE_BYTES];
                sheng_adsp_send(self->channel, enable, sheng_battmgr_enable_request(enable));
                if (qcom_ucsi_start && self->ucsiDelayMs) {
                    self->ucsiPending = true;
                    if (!self->systemSleeping) self->ucsiTimer->setTimeoutMS(self->ucsiDelayMs);
                } else if (qcom_ucsi_start) {
                    self->ucsiSend(qcom_ucsi_start(self->ucsiOut));
                }
                sheng_battmgr_refresh(&self->bm, 1);
                self->updateChargeThermalTimer(self->chargeThermalShouldRunPid(self->lastExternal == 1));
                self->pump();
                if (!self->systemSleeping) self->refresh->setTimeoutMS(kRefreshMs);
            }
        }
        if (__atomic_exchange_n(&self->sleepPending, 0u, __ATOMIC_ACQ_REL)) {
            self->systemSleeping = true;
            self->clearXoTherm();
            self->cancelAllTimers();
        }
        if (__atomic_exchange_n(&self->wakePending, 0u, __ATOMIC_ACQ_REL)) {
            self->systemSleeping = false;
            self->lastCtMs = 0;
            self->hasLastStatusKey = false;
            self->reauthTriedThisAttach = false;
            // Do NOT call resetHardResetGuard() here: wakePending fires on both HasPoweredOn
            // and vetoed WillNotSleep; hrGuard resets only on real physical USB unplug or channel loss.
            if (self->wasUp) {
                if (self->auth.state == ChargeDone || self->auth.state == ChargeFailed)
                    self->auth.due_ms = chargeNowMs();
                self->syncChargeLimit();
                sheng_battmgr_refresh(&self->bm, 1);
                if (self->ucsiPending && self->ucsiTimer) {
                    self->ucsiTimer->setTimeoutMS(self->ucsiDelayMs ? self->ucsiDelayMs : 20u);
                } else if (qcom_ucsi_polling && qcom_ucsi_polling() && self->ucsiTimer) {
                    self->ucsiTimer->setTimeoutMS(20u);
                }
                if (self->acDebounce.drop_pending && self->acDebounceTimer) {
                    self->acDebounceArmed = true;
                    self->acDebounceTimer->setTimeoutMS(SHENG_AC_DEBOUNCE_STEP_MS);
                }
                if ((self->auth.pending || sheng_battmgr_busy(&self->bm)) && self->request) {
                    self->request->setTimeoutMS(kRequestMs);
                }
                self->observeCable();
                self->updateChargeThermalTimer(self->chargeThermalShouldRunPid(self->lastExternal == 1));
                self->pump();
                if (self->refresh) self->refresh->setTimeoutMS(self->refreshIntervalMs());
            }
        }
        if (self->systemSleeping) return;
        if (self->wasUp) {
            self->syncChargeLimit();
            self->pump();
        }
        for (;;) {
            uint8_t data[kMessage];
            uint32_t length = 0;
            IOSimpleLockLock(self->ringLock);
            if (self->ringCount) {
                auto &slot = self->ring[self->ringHead];
                length = slot.length;
                memcpy(data, slot.data, length);
                self->ringHead = (self->ringHead + 1) % kRing;
                self->ringCount--;
            }
            IOSimpleLockUnlock(self->ringLock);
            if (!length) break;
            if (qcom_ucsi_receive && length >= 4 &&
                (data[0] | data[1] << 8 | data[2] << 16 | (uint32_t)data[3] << 24) == 32779u) {
                self->ucsiSend(qcom_ucsi_receive(data, length, self->ucsiOut));
                self->observeCable();
                self->pump();
                continue;
            }
            if (sheng_charge_auth_receive(&self->auth, data, length, chargeNowMs())) {
                self->request->cancelTimeout();
                self->syncChargeAuthDfp();
                if (sheng_charge_auth_in_mipps_exchange(self->auth.state))
                    sheng_battmgr_hr_guard_note_mipps(&self->hrGuard, chargeNowMs());
                if (self->auth.state == ChargeDiagnostics && !self->auth.diagnostic_cursor) {
                    if (self->auth.adapter_verified) sheng_battmgr_hr_guard_note_mipps(&self->hrGuard, chargeNowMs());
                    sheng_battmgr_refresh(&self->bm, 1);
                }
                self->handle(BmAnswer);
                continue;
            }
            const bool onlineReply = self->bm.in_flight && self->bm.cursor == BmUsbOnline;
            const int result = sheng_battmgr_receive(&self->bm, data, length);
            if (onlineReply && (result == BmAnswer || result == BmCycleDone) && ((self->bm.valid >> BmUsbOnline) & 1u)) {
                if (self->bm.value[BmUsbOnline] != 0) {
                    const bool wasOff = self->usbDisconnected;
                    self->usbDisconnected = false;
                    self->sawUsbOffline = false;
                    sheng_battmgr_hr_guard_usb_online(&self->hrGuard);
                    if (wasOff) self->observeCable();
                } else {
                    const bool vbusValid = ((self->bm.valid >> BmUsbVoltage) & 1u) != 0;
                    const int32_t vbusUv = vbusValid ? self->bm.value[BmUsbVoltage] : 0;
                    const bool vbusCollapsed = vbusValid && vbusUv < 500000;
                    const bool vbusHigh = vbusValid && vbusUv >= 3500000;
                    const bool ucsiGone = self->ucsiExplicitlyDisconnected();
                    if (ucsiGone || vbusCollapsed || (self->sawUsbOffline && !vbusHigh)) {
                        self->noteUsbDrop(ucsiGone, vbusCollapsed, chargeNowMs());
                    }
                    self->sawUsbOffline = true;
                }
            }
            if (result == BmAnswer || result == BmCycleDone) self->request->cancelTimeout();
            self->handle(result);
        }
    }
    static void requestAction(OSObject *owner, IOTimerEventSource *) {
        AppleSmartBattery *self = OSDynamicCast(AppleSmartBattery, owner);
        if (!self || !self->wasUp || self->systemSleeping) return;
        if (self->auth.pending) {
            sheng_charge_auth_timeout(&self->auth, chargeNowMs());
            self->syncChargeAuthDfp();
            self->handle(BmAnswer);
            return;
        }
        const uint32_t before = self->bm.cycles_done;
        sheng_battmgr_timeout(&self->bm);
        self->handle(self->bm.cycles_done != before ? BmCycleDone : BmAnswer);
    }
    static void refreshAction(OSObject *owner, IOTimerEventSource *sender) {
        AppleSmartBattery *self = OSDynamicCast(AppleSmartBattery, owner);
        if (!self || !self->wasUp || self->systemSleeping) return;
        self->syncChargeLimit();
        sheng_battmgr_refresh(&self->bm, ++self->refreshes % kSlowEvery == 0);
        self->handle(BmAnswer);
        sender->setTimeoutMS(self->refreshIntervalMs());
    }
    static void authAction(OSObject *owner, IOTimerEventSource *) {
        AppleSmartBattery *self = OSDynamicCast(AppleSmartBattery, owner);
        if (self && self->wasUp && !self->systemSleeping) self->handle(BmAnswer);
    }

public:
    bool startBattery() {
        initSerial();
        /* Stock V57AP AppleSmartBattery static baseline properties. */
        setProperty("built-in", kOSBooleanTrue);
        setProperty("PostChargeWaitSeconds", 120ULL, 32);
        setProperty("PostDischargeWaitSeconds", 120ULL, 32);
        setProperty("BatteryInvalidWakeSeconds", 30ULL, 32);
        sheng_battmgr_init(&bm);
        sheng_battmgr_ac_debounce_init(&acDebounce);
        sheng_battmgr_hr_guard_init(&hrGuard);
        sheng_ct_init(&chargeThermal);
        uint32_t authentication = 1;
        PE_parse_boot_argn("charge-auth", &authentication, sizeof authentication);
        chargeAuthEnabled = authentication != 0;
        static const char kArgThermalBypass[] SHENG_BAT_DC = "battery-thermal-bypass";
        uint32_t thermalBypass = 1;
        PE_parse_boot_argn(kArgThermalBypass, &thermalBypass, sizeof thermalBypass);
        thermalBypassEnabled = thermalBypass != 0;
        static const char kArgChargeThermal[] SHENG_BAT_DC = "charge-thermal";
        uint32_t chargeThermalArg = 1;
        PE_parse_boot_argn(kArgChargeThermal, &chargeThermalArg, sizeof chargeThermalArg);
        chargeThermalEnabled = chargeThermalArg != 0;
        sheng_charge_auth_init(&auth, chargeAuthEnabled ? &kChargeCrypto : nullptr);
        uint32_t ma = 0;
        if (PE_parse_boot_argn("usb-sdp-ma", &ma, sizeof ma)) bm.sdp_limit_ua = ma > 3000 ? 3000000u : ma * 1000u;
        sdpLimit = bm.sdp_limit_ua;
        uint32_t delay = 0;
        if (PE_parse_boot_argn("ucsi-delay", &delay, sizeof delay)) ucsiDelayMs = delay > 600 ? 600000u : delay * 1000u;
        loop = IOWorkLoop::workLoop();
        ringLock = IOSimpleLockAlloc();
        inbox = IOInterruptEventSource::interruptEventSource(this, &AppleSmartBattery::inboxAction);
        request = IOTimerEventSource::timerEventSource(this, &AppleSmartBattery::requestAction);
        refresh = IOTimerEventSource::timerEventSource(this, &AppleSmartBattery::refreshAction);
        ucsiTimer = IOTimerEventSource::timerEventSource(this, &AppleSmartBattery::ucsiTick);
        authTimer = IOTimerEventSource::timerEventSource(this, &AppleSmartBattery::authAction);
        acDebounceTimer = IOTimerEventSource::timerEventSource(this, &AppleSmartBattery::acDebounceAction);
        chargeThermalTimer = IOTimerEventSource::timerEventSource(this, &AppleSmartBattery::chargeThermalAction);
        if (!loop || !ringLock || !inbox || !request || !refresh || !ucsiTimer || !authTimer ||
            !acDebounceTimer || !chargeThermalTimer ||
            loop->addEventSource(inbox) != kIOReturnSuccess ||
            loop->addEventSource(request) != kIOReturnSuccess || loop->addEventSource(refresh) != kIOReturnSuccess ||
            loop->addEventSource(ucsiTimer) != kIOReturnSuccess || loop->addEventSource(authTimer) != kIOReturnSuccess ||
            loop->addEventSource(acDebounceTimer) != kIOReturnSuccess ||
            loop->addEventSource(chargeThermalTimer) != kIOReturnSuccess)
            return false;
        native_battery_stats[0] = 1;
        const ShengAdspClient client = {&AppleSmartBattery::dspState, &AppleSmartBattery::dspReceive};
        channel = sheng_adsp_channel ? sheng_adsp_channel("PMIC_RTR_ADSP_APPS", 1024, 4, 0, &client, this) : nullptr;
        if (!channel) return false;
        native_battery_stats[0] = 2;
        ensureSleepInterest();
        __atomic_store_n(&gBatteryInbox, inbox, __ATOMIC_RELEASE);
        inbox->interruptOccurred(nullptr, nullptr, 0);
        return true;
    }
};
OSDefineMetaClassAndStructors(AppleSmartBattery, IOPMPowerSource)

extern "C" void sheng_battery_start(void) {
    AppleSmartBattery *battery = OSTypeAlloc(AppleSmartBattery);
    if (!battery || !battery->init() || !battery->attach(IOService::getPlatform())) {
        if (battery) battery->release();
        native_battery_stats[0] = -1;
        return;
    }
    if (!battery->startBattery()) {
        native_battery_stats[0] = native_battery_stats[0] > 0 ? -native_battery_stats[0] - 1 : -1;
        battery->detach(IOService::getPlatform());
        battery->release();
        return;
    }
    battery->release();
}

extern "C" void sheng_battery_charge_limit_refresh(void) {
    IOInterruptEventSource *event = __atomic_load_n(&gBatteryInbox, __ATOMIC_ACQUIRE);
    if (event) event->interruptOccurred(nullptr, nullptr, 0);
}

extern "C" bool fuxi_charge_auth_dfp_active(void) {
    return __atomic_load_n(&gChargeAuthDfpActive, __ATOMIC_ACQUIRE) != 0u;
}

extern "C" bool fuxi_usb_wall_charger_only(void) {
    return __atomic_load_n(&gDedicatedWallCharger, __ATOMIC_ACQUIRE) != 0u;
}

extern "C" int fuxi_charger_diag(char *out, size_t cap) {
    if (!out || cap < 2) return -1;
    uint32_t ucsiGen = 0, ucsiSt = 0;
    const bool ucsiOk = (&qcom_ucsi_connection && qcom_ucsi_connection(&ucsiGen, &ucsiSt));
    const bool usbHost = (&qcom_dwc3_usb_host_attached && qcom_dwc3_usb_host_attached());
    const uint32_t lvlPack = (uint32_t)native_charge_thermal_stats[7];
    const uint32_t limPack = (uint32_t)native_charger_stats[14];
    const uint32_t hrPack = (uint32_t)native_charger_auth_stats[29];
    snprintf(out, cap,
             "usb: on=%d type=%d adap=%d real=%d icl=%dmA max=%dmA v=%dmV i=%dmA pwr=%dW st=%d ct=%d tl=%d fcc=%dmA flg=%#x lim=%u/%u/%d/%d\n"
             "auth: st=%d gen=%d res=%d/%d fg=%#x adp=%d host=%d/%u pend=%#x rw=%d/%d hr=%u/%u/%u ucsi=%d/%u/%#x svid=%#x pdo2=%#x id=%#x apdo=%d fm=%d ptf=%d cp1=%d/%dmA/%dmV/%dmV\n"
             "therm: flg=%#x vskin=%d q=%d xo=%d w=%d c=%d u=%d lvl=%u/%u/%u fcc=%d/%dmA",
             (int)native_charger_stats[0], (int)native_charger_stats[1],
             (int)native_charger_stats[2], (int)native_charger_stats[3],
             (int)native_charger_stats[4], (int)native_charger_stats[5],
             (int)native_charger_stats[6], (int)native_charger_stats[7],
             (int)native_charger_stats[12], (int)native_charger_stats[8],
             (int)native_charger_stats[9], (int)native_charger_stats[10],
             (int)native_charger_stats[11], (unsigned)native_charger_stats[13],
             limPack & 0xffu, (limPack >> 8) & 0xffu, (int)(int8_t)((limPack >> 16) & 0xffu),
             (int)native_charger_stats[15],
             (int)native_charger_auth_stats[0], (int)native_charger_auth_stats[1],
             (int)native_charger_auth_stats[2], (int)native_charger_auth_stats[3],
             (unsigned)native_charger_auth_stats[4], (int)native_charger_auth_stats[5],
             (int)native_charger_auth_stats[12], usbHost ? 1u : 0u,
             (unsigned)native_charger_auth_stats[6],
             (int)native_charger_auth_stats[7], (int)native_charger_auth_stats[8],
             hrPack & 0xffu, (hrPack >> 8) & 1u, (hrPack >> 16) & 0xffu,
             ucsiOk ? 1 : 0, ucsiGen, ucsiSt,
             (unsigned)native_charger_auth_stats[14 + ChargeAdapterSvid],
             (unsigned)native_charger_auth_stats[14 + ChargePdo2],
             (unsigned)native_charger_auth_stats[14 + ChargeAdapterIdValue],
             (int)native_charger_auth_stats[14 + ChargeApdoMax],
             (int)native_charger_auth_stats[14 + ChargeFastMode],
             (int)native_charger_auth_stats[14 + ChargePpsPtf],
             (int)native_charger_auth_stats[14 + ChargePump1Ok],
             (int)native_charger_auth_stats[14 + ChargePump1Current],
             (int)native_charger_auth_stats[14 + ChargePumpVoltage],
             (int)native_charger_auth_stats[14 + ChargePumpBatteryVoltage],
             (unsigned)native_charge_thermal_stats[0],
             (int)native_charge_thermal_stats[1], (int)native_charge_thermal_stats[2],
             (int)native_charge_thermal_stats[3], (int)native_charge_thermal_stats[4],
             (int)native_charge_thermal_stats[5], (int)native_charge_thermal_stats[6],
             lvlPack & 0xffu, (lvlPack >> 8) & 0xffu, (lvlPack >> 16) & 0xffu,
             (int)native_charge_thermal_stats[8], (int)native_charge_thermal_stats[9]);
    return 0;
}
