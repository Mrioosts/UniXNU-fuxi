/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Shared refcounted SM8550 MMCX/MXC/MM1 RPMh rail controller for VideoProbe (QcomIris) and FuxiCamera.
 * Raises mxc.lvl=NOM, mmcx.lvl=NOM, MM1=1 on 0 -> 1 client transition. On 1 -> 0 client transition,
 * ONLY gates off MM1=0 and NEVER lowers mmcx.lvl or mxc.lvl because on SM8550
 * disp_cc_mdss_core_gdsc (DPU9 + DSI0) is supplied by pm_v6e_s1_level (mmcx.lvl / mxc.lvl).
 * Matches UniXNU-sheng/package/VideoProbe.cpp ("the votes are never lowered").
 * Refcount state is protected by a local IOLock; 128 KiB cmd-db lookup runs completely unlocked;
 * APPS_RSC TCS 2/3/5 MMIO writes are serialized under dedicated fuxi_rpmh_tcs_lock. */
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IODeviceMemory.h>
#include <sys/errno.h>
#include <string.h>
#include "FuxiMmRails.h"
extern "C" {
#include "QcomRpmh.h"
}

namespace {
constexpr uint64_t kRscBase = 0x17a20000ull;
constexpr uint64_t kRscSize = 0x10000ull;
constexpr uint64_t kCmdDbBase = 0x81c60000ull;
constexpr uint64_t kCmdDbSize = 0x20000ull;
constexpr uint32_t kRscTcsOffset = 0xd00u;
constexpr unsigned kOwnedTcs = 2u;       // Active TCS 2 shared under fuxi_rpmh_tcs_lock with CpuFreq mem_bcm
constexpr unsigned kSleepTcs = 3u;       // SM8550 APPS RSC DRV 2 SLEEP_TCS (TCS 3..4)
constexpr unsigned kWakeTcs  = 5u;       // SM8550 APPS RSC DRV 2 WAKE_TCS (TCS 5..6)
constexpr uint32_t kLevelNominal = 256u; // RPMH_REGULATOR_LEVEL_NOM

struct MmWindow {
    IOMemoryMap *map;
    volatile uint8_t *va;
};

struct MmRailsCtx {
    MmWindow rsc;
    QcomRscLayout layout;
    uint32_t mmcxAddr;
    uint32_t mmcxNom;
    uint32_t mxcAddr;
    uint32_t mxcNom;
    uint32_t mm1Addr;
    volatile uint32_t initialized;
    FuxiMmRailState state;
} gMm;

IOLock *gMmStateLock = nullptr;

// Lock ordering: MmStateLock (outer, protects gMm.state / init publish) -> FuxiRpmhTcsLock (inner leaf lock).
class MmStateLock {
    IOLock *lock;
public:
    MmStateLock() : lock(__atomic_load_n(&gMmStateLock, __ATOMIC_ACQUIRE)) {
        if (!lock) {
            IOLock *cand = IOLockAlloc();
            if (cand) {
                if (__atomic_compare_exchange_n(&gMmStateLock, &lock, cand, false,
                                                __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
                    lock = cand;
                } else {
                    IOLockFree(cand);
                }
            }
        }
        if (lock) IOLockLock(lock);
    }
    ~MmStateLock() { if (lock) IOLockUnlock(lock); }
    bool ready() const { return lock != nullptr; }
    MmStateLock(const MmStateLock &) = delete;
    MmStateLock &operator=(const MmStateLock &) = delete;
};

void barrier() { __asm__ volatile("dsb sy" ::: "memory"); }
uint32_t rd32(const MmWindow &w, uint32_t off) { return *reinterpret_cast<volatile uint32_t *>(w.va + off); }
void wr32(const MmWindow &w, uint32_t off, uint32_t val) {
    *reinterpret_cast<volatile uint32_t *>(w.va + off) = val;
    barrier();
}

bool mapWindow(MmWindow &w, uint64_t base, uint64_t size) {
    IODeviceMemory *mem = IODeviceMemory::withRange(base, size);
    w.map = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (mem) mem->release();
    w.va = w.map ? reinterpret_cast<volatile uint8_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}

void unmapWindow(MmWindow &w) {
    if (w.map) w.map->release();
    w = {};
}

// Perform the 128 KiB cmd-db copy, resource lookup, and RSC MMIO mapping completely OUTSIDE
// fuxi_rpmh_tcs_lock and MmStateLock so no lock is ever held across bulk uncached MMIO reads.
bool ensureResources() {
    if (__atomic_load_n(&gMm.initialized, __ATOMIC_ACQUIRE) != 0u) return true;
    uint8_t *db = static_cast<uint8_t *>(IOMallocData(kCmdDbSize));
    MmWindow dbw = {};
    MmWindow rscTmp = {};
    QcomRscLayout layout = {};
    QcomRpmhResource mmcx = {}, mxc = {}, mm1 = {};
    uint32_t mmcxLvl = 0u, mxcLvl = 0u;
    bool ok = db && mapWindow(dbw, kCmdDbBase, kCmdDbSize) && mapWindow(rscTmp, kRscBase, kRscSize);
    if (ok) {
        for (uint32_t i = 0; i < kCmdDbSize; i += 4u) {
            const uint32_t word = rd32(dbw, i);
            memcpy(db + i, &word, sizeof(word));
        }
        layout = qcom_rsc_layout(rd32(rscTmp, 0u));
        const bool haveMmcx = !qcom_cmd_db_find(db, kCmdDbSize, "mmcx.lvl", &mmcx) &&
                              !qcom_rpmh_level_index(&mmcx, kLevelNominal, &mmcxLvl);
        const bool haveMxc = !qcom_cmd_db_find(db, kCmdDbSize, "mxc.lvl", &mxc) &&
                             !qcom_rpmh_level_index(&mxc, kLevelNominal, &mxcLvl);
        const bool haveMm1 = !qcom_cmd_db_find(db, kCmdDbSize, "MM1", &mm1);
        ok = haveMmcx && haveMxc && haveMm1;
    }
    unmapWindow(dbw);
    if (db) IOFreeData(db, kCmdDbSize);
    if (!ok) {
        unmapWindow(rscTmp);
        return false;
    }
    {
        MmStateLock guard;
        if (!guard.ready()) {
            unmapWindow(rscTmp);
            return false;
        }
        if (__atomic_load_n(&gMm.initialized, __ATOMIC_ACQUIRE) == 0u) {
            gMm.rsc = rscTmp;
            rscTmp = {};
            gMm.layout = layout;
            gMm.mmcxAddr = mmcx.address;
            gMm.mmcxNom = mmcxLvl;
            gMm.mxcAddr = mxc.address;
            gMm.mxcNom = mxcLvl;
            gMm.mm1Addr = mm1.address;
            __atomic_store_n(&gMm.initialized, 1u, __ATOMIC_RELEASE);
        }
    }
    unmapWindow(rscTmp);
    return true;
}

bool waitTcsIdleLocked(unsigned tcs, unsigned maxUs) {
    const uint32_t statusOff = kRscTcsOffset + qcom_rpmh_tcs_status_offset(&gMm.layout, tcs);
    for (unsigned elapsed = 0; elapsed < maxUs; elapsed += 10u) {
        if (qcom_rpmh_tcs_idle(rd32(gMm.rsc, statusOff))) return true;
        IODelay(10);
    }
    return qcom_rpmh_tcs_idle(rd32(gMm.rsc, statusOff));
}

bool tcsActiveCompleteLocked(unsigned count, uint32_t tcsBit, uint32_t statusOff) {
    if ((rd32(gMm.rsc, kRscTcsOffset + gMm.layout.irq_status) & tcsBit) != 0u) return true;
    if (!qcom_rpmh_tcs_idle(rd32(gMm.rsc, statusOff))) return false;
    for (unsigned c = 0; c < count; ++c) {
        const uint32_t cmdStatOff = kRscTcsOffset + qcom_rpmh_cmd_status_offset(&gMm.layout, kOwnedTcs, c);
        if ((rd32(gMm.rsc, cmdStatOff) & QCOM_RPMH_CMD_STATUS_COMPL) == 0u) return false;
    }
    return true;
}

bool sendActiveBatchLocked(const uint32_t *addresses, const uint32_t *values, unsigned count) {
    if (!gMm.rsc.va || !addresses || !values || !count || count > QCOM_RPMH_ACTIVE_MAX_CMDS) return false;
    // Keep TCS 2 IRQ enable masked (consistent with CpuFreqProbe/QcomSdx70Mpss/FuxiTouchProbe)
    // and confirm CONTROLLER_IDLE BEFORE programming TCS 2 so an in-flight transaction is never clobbered.
    const uint32_t tcsBit = 1u << kOwnedTcs;
    const uint32_t irqEn = rd32(gMm.rsc, kRscTcsOffset);
    if (irqEn & tcsBit) wr32(gMm.rsc, kRscTcsOffset, irqEn & ~tcsBit);
    if (!waitTcsIdleLocked(kOwnedTcs, 10000u)) return false;

    QcomRpmhWrite writes[24];
    const unsigned n = qcom_rpmh_active_request(&gMm.layout, kOwnedTcs, addresses, values, count, writes, 24u);
    if (!n) return false;
    for (unsigned i = 0; i < n; ++i) wr32(gMm.rsc, kRscTcsOffset + writes[i].offset, writes[i].value);
    // Allow the RSC trigger write to drop CONTROLLER_IDLE before polling status/CMD_STATUS_COMPL.
    IODelay(10);

    const uint32_t statusOff = kRscTcsOffset + qcom_rpmh_tcs_status_offset(&gMm.layout, kOwnedTcs);
    bool done = false;
    // Fast spin (500 us) avoids a 1 ms sleep while holding fuxi_rpmh_tcs_lock for normal ~100 us RPMh acks.
    for (unsigned spins = 0; spins < 50u; ++spins) {
        if (tcsActiveCompleteLocked(count, tcsBit, statusOff)) {
            done = true;
            break;
        }
        IODelay(10);
    }
    for (unsigned ms = 0; !done && ms < 50u; ++ms) {
        IOSleep(1);
        if (tcsActiveCompleteLocked(count, tcsBit, statusOff)) {
            done = true;
            break;
        }
    }
    const unsigned m = qcom_rpmh_finish(&gMm.layout, kOwnedTcs, writes, 24u);
    for (unsigned i = 0; i < m; ++i) wr32(gMm.rsc, kRscTcsOffset + writes[i].offset, writes[i].value);
    return done;
}

bool programSleepWakeTcsLocked(unsigned tcs, const uint32_t *addresses, const uint32_t *values, unsigned count) {
    if (!gMm.rsc.va) return false;
    const uint32_t tcsBit = 1u << tcs;
    const uint32_t irqEn = rd32(gMm.rsc, kRscTcsOffset);
    if (irqEn & tcsBit) wr32(gMm.rsc, kRscTcsOffset, irqEn & ~tcsBit);
    if (!waitTcsIdleLocked(tcs, 10000u)) return false;
    QcomRpmhWrite writes[24];
    const unsigned n = qcom_rpmh_sleep_wake_request(&gMm.layout, tcs, addresses, values, count, writes, 24u);
    if (!n) return false;
    for (unsigned i = 0; i < n; ++i) wr32(gMm.rsc, kRscTcsOffset + writes[i].offset, writes[i].value);
    return true;
}
} // namespace

extern "C" int fuxi_mm_rail_get(uint32_t client_bit) {
    if (!fuxi_mm_client_bit_valid(client_bit)) return -EINVAL;
    const bool resOk = ensureResources();
    MmStateLock stateGuard;
    if (!stateGuard.ready()) return -EBUSY;
    const int plan = fuxi_mm_rail_plan_get(&gMm.state, client_bit);
    if (plan < 0) return -EINVAL;
    if (plan == 0) return 0;
    bool ok = resOk && (__atomic_load_n(&gMm.initialized, __ATOMIC_ACQUIRE) != 0u);
    if (ok) {
        // Batch mxc.lvl + mmcx.lvl + MM1 into a single atomic 3-command active RPMh transaction.
        const uint32_t addrs[3] = {gMm.mxcAddr, gMm.mmcxAddr, gMm.mm1Addr};
        const uint32_t vals[3]  = {gMm.mxcNom,  gMm.mmcxNom,  fuxi_mm_rail_bcm_cmd(1u)};
        FuxiRpmhTcsLock tcsGuard;
        ok = tcsGuard.ready() && sendActiveBatchLocked(addrs, vals, 3u);
    }
    fuxi_mm_rail_commit_get(&gMm.state, client_bit, ok ? 1 : 0);
    return ok ? 0 : -EIO;
}

extern "C" void fuxi_mm_rail_put(uint32_t client_bit) {
    if (!fuxi_mm_client_bit_valid(client_bit)) return;
    MmStateLock stateGuard;
    if (!stateGuard.ready()) return;
    const int plan = fuxi_mm_rail_plan_put(&gMm.state, client_bit);
    if (plan < 0) return;
    const bool init = (__atomic_load_n(&gMm.initialized, __ATOMIC_ACQUIRE) != 0u);
    if (plan == 0) {
        // If Camera idle collapse cleared MM1 while VideoProbe or another Camera ref still holds rails,
        // keep MM1 asserted.
        if (client_bit == FUXI_MM_CLIENT_CAMERA && gMm.state.clients_mask != 0u && init) {
            const uint32_t mm1On = fuxi_mm_rail_bcm_cmd(1u);
            FuxiRpmhTcsLock tcsGuard;
            if (tcsGuard.ready()) (void)sendActiveBatchLocked(&gMm.mm1Addr, &mm1On, 1u);
        }
        return;
    }
    bool ok = false;
    if (init) {
        // NEVER send mmcx.lvl=0 or mxc.lvl=0 while awake: on SM8550 disp_cc_mdss_core_gdsc
        // (DPU9 + DSI0) is supplied by pm_v6e_s1_level (mmcx.lvl / mxc.lvl), so lowering them
        // collapses the live display. Only gate off MM1 while awake; SLEEP_SET handles panel-off sleep.
        const uint32_t mm1Off = fuxi_mm_rail_bcm_cmd(0u);
        FuxiRpmhTcsLock tcsGuard;
        if (tcsGuard.ready()) ok = sendActiveBatchLocked(&gMm.mm1Addr, &mm1Off, 1u);
    }
    fuxi_mm_rail_commit_put(&gMm.state, client_bit, ok ? 1 : 0);
}

extern "C" int fuxi_mm_rails_program_sleep_wake(int panel_off) {
    if (!ensureResources()) return -EIO;
    MmStateLock stateGuard;
    if (!stateGuard.ready()) return -EBUSY;
    if (__atomic_load_n(&gMm.initialized, __ATOMIC_ACQUIRE) == 0u) return -EIO;
    FuxiRpmhTcsLock tcsGuard;
    if (!tcsGuard.ready()) return -EBUSY;
    if (!panel_off) {
        const bool okSleep = programSleepWakeTcsLocked(kSleepTcs, nullptr, nullptr, 0u);
        const bool okWake  = programSleepWakeTcsLocked(kWakeTcs, nullptr, nullptr, 0u);
        return (okSleep && okWake) ? 0 : -EIO;
    }
    // Sleep entry (panel already off): drop MM1 first, then mmcx.lvl and mxc.lvl to 0.
    const uint32_t sleepAddrs[3] = {gMm.mm1Addr, gMm.mmcxAddr, gMm.mxcAddr};
    const uint32_t sleepVals[3]  = {fuxi_mm_rail_bcm_cmd(0u), 0u, 0u};
    // Wake exit: restore mxc.lvl and mmcx.lvl to NOM for MDSS/DSI0, plus MM1 if any MM client holds refs.
    const uint32_t wakeAddrs[3] = {gMm.mxcAddr, gMm.mmcxAddr, gMm.mm1Addr};
    const uint32_t wakeVals[3]  = {gMm.mxcNom,  gMm.mmcxNom,  fuxi_mm_rail_bcm_cmd(1u)};
    const unsigned wakeCount = (gMm.state.clients_mask != 0u) ? 3u : 2u;
    const bool okSleep = programSleepWakeTcsLocked(kSleepTcs, sleepAddrs, sleepVals, 3u);
    const bool okWake  = programSleepWakeTcsLocked(kWakeTcs, wakeAddrs, wakeVals, wakeCount);
    return (okSleep && okWake) ? 0 : -EIO;
}

extern "C" uint32_t fuxi_mm_rail_active_mask(void) {
    return __atomic_load_n(&gMm.state.active_mask, __ATOMIC_ACQUIRE);
}

extern "C" uint32_t fuxi_mm_rail_clients_mask(void) {
    return __atomic_load_n(&gMm.state.clients_mask, __ATOMIC_ACQUIRE);
}
