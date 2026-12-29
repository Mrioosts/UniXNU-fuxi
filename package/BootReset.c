// SPDX-License-Identifier: BSD-2-Clause-Patent
// Xiaomi 13 (fuxi, SM8550) PMIC SDAM bootloader-reason mark, Gunyah hypervisor watchdog,
// and PSCI SYSTEM_RESET control (verified against MiCode qcom-reboot-reason.c and live fuxi DT:
// spmi@c42d000 core=0xc400000 cnfg=0xc42d000 obsrvr=0xc440000 chnls=0xc500000 ee=0,
// pmk8550@0/sdam@7100/restart@48 bits=<1 7> bootloader=0x02, hypervisor/qcom,gh-watchdog).
#include <kern/startup.h>
#include <kern/thread.h>
#include <machine/machine_routines.h>
#include <string.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <kern/sched.h>
#include <pexpert/pexpert.h>
#include "BootResetCore.h"
#define FUXI_SPMI_LOCK_IMPL 1
#include "FuxiSpmiLock.h"

extern void boot_log_panic_flush(void) __attribute__((weak_import));

enum {
    SpmiCore = 0xc400000,
    SpmiCoreSize = 0x3000,
    SpmiObsrvr = 0xc440000,
    SpmiChnls = 0xc500000,
    SpmiCnfg = 0xc42d000,
    SpmiCnfgSize = 0x4000,
};

enum {
    PsciVersion = 0x84000000u,
    PsciFeatures = 0x8400000au,
    PsciSystemOff = 0x84000008u,
    PsciSystemReset = 0x84000009u,
    PsciSystemReset2_32 = 0x84000012u,
    PsciSystemReset2_64 = 0xc4000012u,
};

static volatile uint8_t gSpmiSdamBusy;

int fuxi_spmi_sdam_lock(void) {
    for (unsigned i = 0; i < 2000u; ++i) {
        if (!__atomic_test_and_set(&gSpmiSdamBusy, __ATOMIC_ACQUIRE)) {
            return 1;
        }
        IODelay(10);
    }
    return 0;
}

void fuxi_spmi_sdam_unlock(void) {
    __atomic_clear(&gSpmiSdamBusy, __ATOMIC_RELEASE);
}

static uint64_t boot_reset_page_size(void) { return (uint64_t)PAGE_SIZE; }

static uint64_t boot_reset_page_round(uint64_t size) {
    const uint64_t mask = boot_reset_page_size() - 1u;
    return (size + mask) & ~mask;
}

static uint64_t smc2(uint64_t fid, uint64_t a1, uint64_t a2, uint64_t *r2) {
    register uint64_t x0 __asm__("x0") = fid;
    register uint64_t x1 __asm__("x1") = a1;
    register uint64_t x2 __asm__("x2") = a2;
    register uint64_t x3 __asm__("x3") = 0;
    __asm__ volatile("smc #0"
                     : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3)
                     :
                     : "memory", "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11",
                       "x12", "x13", "x14", "x15", "x16", "x17");
    if (r2) *r2 = x2;
    return x0;
}

static uint64_t psci(uint64_t fid, uint64_t a1) {
    register uint64_t x0 __asm__("x0") = fid;
    register uint64_t x1 __asm__("x1") = a1;
    register uint64_t x2 __asm__("x2") = 0;
    register uint64_t x3 __asm__("x3") = 0;
    __asm__ volatile("smc #0"
                     : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3)
                     :
                     : "memory", "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11",
                       "x12", "x13", "x14", "x15", "x16", "x17");
    return x0;
}

extern vm_offset_t ml_io_map_unmappable(vm_offset_t phys_addr, vm_size_t size, uint32_t flags);

static volatile uint32_t *map_io(uint64_t phys, uint64_t size) {
    return (volatile uint32_t *)ml_io_map_unmappable((vm_offset_t)phys, (vm_size_t)size, 7);
}

// Persistent once-mapped SPMI windows (ml_io_map_unmappable() mappings must never be unmapped).
// Protected by fuxi_spmi_sdam_lock() / fuxi_spmi_sdam_unlock().
struct reset_maps {
    struct br_arbiter a;
    struct br_found f;
    volatile uint32_t *core_map, *cnfg_map, *obs, *chn;
    uint64_t core_size, cnfg_size, obs_size, chn_size;
    int find;
    int found_valid;
};

static struct reset_maps gResetMaps = { .find = -1 };
static unsigned gBootloaderMarked;

static int ensure_maps_locked(int want_write) {
    const uint64_t mask = boot_reset_page_size() - 1u;
    const uint64_t cnfg_off = (uint64_t)SpmiCnfg & mask;
    const uint64_t cnfg_base = (uint64_t)SpmiCnfg & ~mask;
    gResetMaps.a.ee = 0;
    if (!gResetMaps.core_map) {
        gResetMaps.core_size = boot_reset_page_round(SpmiCoreSize);
        gResetMaps.core_map = map_io(SpmiCore, gResetMaps.core_size);
    }
    if (!gResetMaps.cnfg_map) {
        gResetMaps.cnfg_size = boot_reset_page_round(cnfg_off + SpmiCnfgSize);
        gResetMaps.cnfg_map = map_io(cnfg_base, gResetMaps.cnfg_size);
    }
    if (!gResetMaps.core_map || !gResetMaps.cnfg_map) return 1;
    gResetMaps.a.core = gResetMaps.core_map;
    gResetMaps.a.cnfg = (volatile uint32_t *)((volatile uint8_t *)gResetMaps.cnfg_map + cnfg_off);
    if (!gResetMaps.found_valid) {
        gResetMaps.find = br_find(&gResetMaps.a, &gResetMaps.f);
        if (gResetMaps.find) return 2;
        gResetMaps.found_valid = 1;
    }
    if (!gResetMaps.obs) {
        gResetMaps.obs_size = boot_reset_page_round((uint64_t)BR_OBS_APID_STRIDE * ((uint64_t)gResetMaps.f.apid + 1u));
        gResetMaps.obs = map_io(SpmiObsrvr, gResetMaps.obs_size);
        if (!gResetMaps.obs) return 3;
    }
    if (want_write && !gResetMaps.chn) {
        gResetMaps.chn_size = boot_reset_page_round((uint64_t)BR_CHNL_APID_STRIDE * ((uint64_t)gResetMaps.f.apid + 1u));
        gResetMaps.chn = map_io(SpmiChnls, gResetMaps.chn_size);
        if (!gResetMaps.chn) return 4;
    }
    return 0;
}

static void boot_reset_install_halt_restart(void);

int boot_reset_probe(char *text, unsigned cap) {
    boot_reset_install_halt_restart();
    const uint64_t ver = psci(PsciVersion, 0);
    const int64_t f_reset = (int64_t)psci(PsciFeatures, PsciSystemReset);
    const int64_t f2_32 = (int64_t)psci(PsciFeatures, PsciSystemReset2_32);
    const int64_t f2_64 = (int64_t)psci(PsciFeatures, PsciSystemReset2_64);
    uint8_t cell = 0xff;
    int open_rc = 6, read_rc = -1, find_rc = -1, apid = -1, owner = -1, writable = 0;
    uint32_t spmi_ver = 0u, spmi_apids = 0u;
    if (fuxi_spmi_sdam_lock()) {
        open_rc = ensure_maps_locked(0);
        find_rc = gResetMaps.find;
        if (gResetMaps.a.core) {
            spmi_ver = gResetMaps.f.version;
            spmi_apids = gResetMaps.f.apids;
        }
        if (!open_rc) {
            apid = gResetMaps.f.apid;
            owner = gResetMaps.f.owner;
            read_rc = br_read8(gResetMaps.obs, &gResetMaps.a, gResetMaps.f.apid, BR_REBOOT_CELL, &cell);
            writable = !read_rc && gResetMaps.f.owner == gResetMaps.a.ee;
        }
        fuxi_spmi_sdam_unlock();
    }
    if (text && cap) {
        snprintf(text, cap,
                 "psci v%x reset=%lld reset2_32=%lld reset2_64=%lld | spmi v%08x apids=%u open=%d find=%d apid=%d owner=%d sdam48=%02x read=%d ok=%d",
                 (unsigned)ver, (long long)f_reset, (long long)f2_32, (long long)f2_64,
                 spmi_ver, spmi_apids, open_rc, find_rc,
                 find_rc ? -1 : apid, find_rc ? -1 : owner, cell, read_rc, writable);
    }
    return writable ? 0 : 1;
}

int boot_reset_mark_bootloader(char *text, unsigned cap) {
    uint8_t before = 0xff, after = 0xff;
    if (!fuxi_spmi_sdam_lock()) {
        if (text && cap) snprintf(text, cap, "mark refused: spmi busy");
        return 6;
    }
    int rc = ensure_maps_locked(1);
    if (rc) {
        const int find_rc = gResetMaps.find;
        fuxi_spmi_sdam_unlock();
        if (text && cap) snprintf(text, cap, "mark refused: open=%d find=%d", rc, find_rc);
        return rc;
    }
    if (gResetMaps.f.owner != gResetMaps.a.ee) {
        const int apid = gResetMaps.f.apid, owner = gResetMaps.f.owner;
        fuxi_spmi_sdam_unlock();
        if (text && cap) snprintf(text, cap, "mark refused: apid %d is owned by EE %d", apid, owner);
        return 5;
    }
    rc = br_set_bootloader(gResetMaps.obs, gResetMaps.chn, &gResetMaps.a, gResetMaps.f.apid, &before, &after);
    fuxi_spmi_sdam_unlock();
    if (!rc) __atomic_store_n(&gBootloaderMarked, 1u, __ATOMIC_RELEASE);
    if (text && cap) snprintf(text, cap, "mark: cell %02x -> %02x rc=%d", before, after, rc);
    return rc ? 10 + rc : 0;
}

_Static_assert(BR_WDT_TIMEOUT_MS <= 32000, "Gunyah watchdog timeout exceeds the hypervisor limit");

volatile int32_t boot_reset_wdt_stats[4];   // [0] status, [1] set-time/ping, [2] enable, [3] pings sent
volatile int32_t boot_reset_wdt_sleep[3];   // [0] suspended, [1] resumed, [2] last control rc
static uint32_t wdt_deadline;
static unsigned wdt_stopped;
static unsigned wdt_pinging;
static unsigned wdt_armed;
static unsigned wdt_sleep_off;
static volatile uint8_t gWdtLock;

// Serialize all BR_WDT_PING / BR_WDT_CONTROL SMCs with interrupts disabled so wdt_thread
// cannot be preempted mid-SMC and can never race sleep suspend/resume or halt disable.
static int wdt_smc_lock(boolean_t *irq_state) {
    *irq_state = ml_set_interrupts_enabled(FALSE);
    for (unsigned i = 0; i < 2000u; ++i) {
        if (!__atomic_test_and_set(&gWdtLock, __ATOMIC_ACQUIRE)) {
            return 1;
        }
        IODelay(10);
    }
    ml_set_interrupts_enabled(*irq_state);
    return 0;
}

static void wdt_smc_unlock(boolean_t irq_state) {
    __atomic_clear(&gWdtLock, __ATOMIC_RELEASE);
    ml_set_interrupts_enabled(irq_state);
}

void boot_reset_watchdog_stop(void) {
    __atomic_store_n(&wdt_stopped, 1u, __ATOMIC_RELEASE);
}

int boot_reset_wdt_active(void) {
    return __atomic_load_n(&wdt_pinging, __ATOMIC_ACQUIRE) ? 1 : 0;
}

static uint64_t watchdog_ticks(void) {
    uint64_t value;
    __asm__ volatile("isb\n\tmrs %0, cntpct_el0" : "=r"(value));
    return value;
}

static void wdt_thread(void *arg, wait_result_t wr) {
    (void)arg;
    (void)wr;
    thread_set_thread_name(current_thread(), "boot_watchdog");
    while (!__atomic_load_n(&wdt_armed, __ATOMIC_ACQUIRE) &&
           !__atomic_load_n(&wdt_stopped, __ATOMIC_ACQUIRE)) {
        IOSleep(10);
    }
    if (__atomic_load_n(&wdt_stopped, __ATOMIC_ACQUIRE)) {
        __atomic_store_n(&wdt_pinging, 0u, __ATOMIC_RELEASE);
        return;
    }
    uint64_t f = 0;
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(f));
    if (!f) f = 19200000;
    const uint64_t start = watchdog_ticks();
    const uint32_t deadline = __atomic_load_n(&wdt_deadline, __ATOMIC_ACQUIRE);
    __atomic_store_n(&wdt_pinging, 1u, __ATOMIC_RELEASE);
    while (!__atomic_load_n(&wdt_stopped, __ATOMIC_ACQUIRE) &&
           (!deadline || (watchdog_ticks() - start) / f < deadline)) {
        boolean_t irq = FALSE;
        if (wdt_smc_lock(&irq)) {
            if (__atomic_load_n(&wdt_armed, __ATOMIC_ACQUIRE) &&
                !__atomic_load_n(&wdt_stopped, __ATOMIC_ACQUIRE) &&
                !__atomic_load_n(&wdt_sleep_off, __ATOMIC_ACQUIRE)) {
                (void)smc2(BR_WDT_PING, 0, 0, NULL);
                __atomic_fetch_add(&boot_reset_wdt_stats[3], 1, __ATOMIC_RELAXED);
            }
            wdt_smc_unlock(irq);
        }
        IOSleep(10000);
    }
    __atomic_store_n(&wdt_pinging, 0u, __ATOMIC_RELEASE);
    // Dead-man switch: ONLY disable Gunyah WDT on explicit boot_reset_watchdog_stop() (wdt_stopped != 0).
    // When wdt_deadline expires, leave hardware WDT armed so Gunyah resets a hung boot.
    if (__atomic_load_n(&wdt_stopped, __ATOMIC_ACQUIRE) != 0u) {
        boolean_t irq = FALSE;
        if (wdt_smc_lock(&irq)) {
            if (__atomic_exchange_n(&wdt_armed, 0u, __ATOMIC_ACQ_REL) &&
                !__atomic_load_n(&wdt_sleep_off, __ATOMIC_ACQUIRE)) {
                (void)smc2(BR_WDT_CONTROL, BR_WDT_DISABLE, 0, NULL);
            }
            wdt_smc_unlock(irq);
        }
    }
}

void boot_reset_watchdog_ping(void) {
    boolean_t irq = FALSE;
    if (!wdt_smc_lock(&irq)) return;
    if (__atomic_load_n(&wdt_pinging, __ATOMIC_ACQUIRE) &&
        __atomic_load_n(&wdt_armed, __ATOMIC_ACQUIRE) &&
        !__atomic_load_n(&wdt_stopped, __ATOMIC_ACQUIRE) &&
        !__atomic_load_n(&wdt_sleep_off, __ATOMIC_ACQUIRE)) {
        (void)smc2(BR_WDT_PING, 0, 0, NULL);
        __atomic_fetch_add(&boot_reset_wdt_stats[3], 1, __ATOMIC_RELAXED);
    }
    wdt_smc_unlock(irq);
}

int boot_reset_watchdog_sleep_suspend(void) {
    boolean_t irq = FALSE;
    if (!wdt_smc_lock(&irq)) return -1;
    if (!__atomic_load_n(&wdt_pinging, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&wdt_stopped, __ATOMIC_ACQUIRE) ||
        !__atomic_load_n(&wdt_armed, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&wdt_sleep_off, __ATOMIC_ACQUIRE)) {
        wdt_smc_unlock(irq);
        return 0;
    }
    __atomic_store_n(&wdt_sleep_off, 1u, __ATOMIC_RELEASE);
    const int32_t rc = (int32_t)smc2(BR_WDT_CONTROL, BR_WDT_DISABLE, 0, NULL);
    boot_reset_wdt_sleep[2] = rc;
    if (rc != 0) {
        __atomic_store_n(&wdt_sleep_off, 0u, __ATOMIC_RELEASE);
        wdt_smc_unlock(irq);
        return rc;
    }
    __atomic_fetch_add(&boot_reset_wdt_sleep[0], 1, __ATOMIC_RELAXED);
    wdt_smc_unlock(irq);
    return 0;
}

void boot_reset_watchdog_sleep_resume(void) {
    boolean_t irq = FALSE;
    if (!wdt_smc_lock(&irq)) return;
    if (!__atomic_exchange_n(&wdt_sleep_off, 0u, __ATOMIC_ACQ_REL)) {
        wdt_smc_unlock(irq);
        return;
    }
    if (__atomic_load_n(&wdt_stopped, __ATOMIC_ACQUIRE) ||
        !__atomic_load_n(&wdt_armed, __ATOMIC_ACQUIRE)) {
        wdt_smc_unlock(irq);
        return;
    }
    const int32_t rc = (int32_t)smc2(BR_WDT_CONTROL, BR_WDT_ENABLE, 0, NULL);
    boot_reset_wdt_sleep[2] = rc;
    if (rc != 0) {
        __atomic_store_n(&wdt_armed, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&wdt_pinging, 0u, __ATOMIC_RELEASE);
        wdt_smc_unlock(irq);
        return;
    }
    (void)smc2(BR_WDT_PING, 0, 0, NULL);
    __atomic_fetch_add(&boot_reset_wdt_sleep[1], 1, __ATOMIC_RELAXED);
    wdt_smc_unlock(irq);
}

int boot_reset_watchdog(uint32_t deadline, char *text, unsigned cap) {
    uint64_t since = 0;
    const int64_t status = (int64_t)smc2(BR_WDT_STATUS, 0, 0, &since);
    boot_reset_wdt_stats[0] = (int32_t)status;
    if (status != 0) {
        if (text && cap) snprintf(text, cap, "watchdog: status %lld, not armed", (long long)status);
        return 1;
    }
    uint32_t inherited = 0;
    PE_parse_boot_argn("uefi-watchdog", &inherited, sizeof inherited);
    if (inherited) {
        boot_reset_wdt_stats[1] = (int32_t)smc2(BR_WDT_PING, 0, 0, NULL);
    } else {
        (void)smc2(BR_WDT_CONTROL, BR_WDT_DISABLE, 0, NULL);
        boot_reset_wdt_stats[1] = (int32_t)smc2(BR_WDT_SET_TIME, BR_WDT_TIMEOUT_MS, BR_WDT_TIMEOUT_MS, NULL);
    }
    if (boot_reset_wdt_stats[1]) {
        if (text && cap) snprintf(text, cap, "watchdog: prepare %d", boot_reset_wdt_stats[1]);
        return 2;
    }
    // Start the feeder thread BEFORE enabling the hardware watchdog so thread-start failure
    // can never leave Gunyah WDT armed without a keeper.
    __atomic_store_n(&wdt_deadline, deadline, __ATOMIC_RELEASE);
    __atomic_store_n(&wdt_stopped, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&wdt_sleep_off, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&wdt_armed, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&wdt_pinging, 0u, __ATOMIC_RELEASE);
    thread_t thread = THREAD_NULL;
    if (kernel_thread_start_priority(wdt_thread, NULL, MAXPRI_KERNEL, &thread) != KERN_SUCCESS) {
        if (inherited) (void)smc2(BR_WDT_CONTROL, BR_WDT_DISABLE, 0, NULL);
        if (text && cap) snprintf(text, cap, "watchdog: no thread");
        return 3;
    }
    thread_deallocate(thread);
    boot_reset_wdt_stats[2] = inherited ? 0 : (int32_t)smc2(BR_WDT_CONTROL, BR_WDT_ENABLE, 0, NULL);
    if (boot_reset_wdt_stats[2]) {
        __atomic_store_n(&wdt_stopped, 1u, __ATOMIC_RELEASE);
        if (text && cap) snprintf(text, cap, "watchdog: enable %d", boot_reset_wdt_stats[2]);
        return 4;
    }
    (void)smc2(BR_WDT_PING, 0, 0, NULL);
    __atomic_store_n(&wdt_armed, 1u, __ATOMIC_RELEASE);
    __atomic_store_n(&wdt_pinging, 1u, __ATOMIC_RELEASE);
    if (text && cap) {
        snprintf(text, cap, "watchdog: armed=1 inherited=%u timeout=%u ms deadline=%us last-ping=%llu ms",
                 inherited, BR_WDT_TIMEOUT_MS, deadline, (unsigned long long)since);
    }
    return 0;
}

static void boot_reset_clear_reason_best_effort(void) {
    // Only touch pre-mapped SPMI windows here so shutdown/reboot never allocates VM with IRQs masked.
    if (!fuxi_spmi_sdam_lock()) return;
    if (gResetMaps.found_valid && gResetMaps.obs && gResetMaps.chn &&
        gResetMaps.f.owner == gResetMaps.a.ee) {
        uint8_t before = 0xff, after = 0xff;
        (void)br_set_reason(gResetMaps.obs, gResetMaps.chn, &gResetMaps.a,
                            gResetMaps.f.apid, BR_REBOOT_NORMAL, &before, &after);
    }
    fuxi_spmi_sdam_unlock();
}

static int (*gPrevHaltRestart)(unsigned int type);
static unsigned gHaltRestartInstalled;
static unsigned gPanicRestartDepth;

static int fuxi_halt_restart(unsigned int type) {
    switch (type) {
    case kPEHaltCPU: {
        boot_reset_watchdog_stop();
        boolean_t irq = FALSE;
        const int locked = wdt_smc_lock(&irq);
        if (__atomic_exchange_n(&wdt_armed, 0u, __ATOMIC_ACQ_REL)) {
            __atomic_store_n(&wdt_pinging, 0u, __ATOMIC_RELEASE);
            if (!__atomic_load_n(&wdt_sleep_off, __ATOMIC_ACQUIRE)) {
                (void)smc2(BR_WDT_CONTROL, BR_WDT_DISABLE, 0, NULL);
            }
        }
        if (locked) wdt_smc_unlock(irq);
        (void)psci(PsciSystemOff, 0);
        return gPrevHaltRestart ? gPrevHaltRestart(type) : -1;
    }
    case kPERestartCPU:
        if (!__atomic_load_n(&gBootloaderMarked, __ATOMIC_ACQUIRE)) {
            boot_reset_clear_reason_best_effort();
        }
        (void)psci(PsciSystemReset, 0);
        return gPrevHaltRestart ? gPrevHaltRestart(type) : -1;
    case kPEPanicRestartCPU: {
        const unsigned depth = __atomic_add_fetch(&gPanicRestartDepth, 1u, __ATOMIC_ACQ_REL);
        if (depth >= 2u) {
            (void)psci(PsciSystemReset, 0);
            return -1;
        }
        if (&boot_log_panic_flush) boot_log_panic_flush();
        (void)psci(PsciSystemReset, 0);
        return gPrevHaltRestart ? gPrevHaltRestart(type) : -1;
    }
    default:
        return gPrevHaltRestart ? gPrevHaltRestart(type) : 0;
    }
}

static void boot_reset_install_halt_restart(void) {
    if (__atomic_exchange_n(&gHaltRestartInstalled, 1u, __ATOMIC_ACQ_REL)) return;
    // Pre-map SPMI windows while VM is active so kPERestartCPU can clear SDAM2 cleanly with IRQs off.
    if (fuxi_spmi_sdam_lock()) {
        (void)ensure_maps_locked(1);
        fuxi_spmi_sdam_unlock();
    }
    int (*prev)(unsigned int) = PE_halt_restart;
    if (prev != fuxi_halt_restart) {
        gPrevHaltRestart = prev;
        PE_halt_restart = fuxi_halt_restart;
    }
}
STARTUP(EARLY_BOOT, STARTUP_RANK_LAST, boot_reset_install_halt_restart);

int boot_reset_bootloader(char *text, unsigned cap) {
    uint8_t before = 0xff, after = 0xff;
    if (!fuxi_spmi_sdam_lock()) {
        if (text && cap) snprintf(text, cap, "reset refused: spmi busy");
        return 6;
    }
    int rc = ensure_maps_locked(1);
    if (rc) {
        const int find_rc = gResetMaps.find;
        fuxi_spmi_sdam_unlock();
        if (text && cap) snprintf(text, cap, "reset refused: open=%d find=%d", rc, find_rc);
        return rc;
    }
    if (gResetMaps.f.owner != gResetMaps.a.ee) {
        const int apid = gResetMaps.f.apid, owner = gResetMaps.f.owner;
        fuxi_spmi_sdam_unlock();
        if (text && cap) snprintf(text, cap, "reset refused: apid %d is owned by EE %d", apid, owner);
        return 5;
    }
    rc = br_set_bootloader(gResetMaps.obs, gResetMaps.chn, &gResetMaps.a, gResetMaps.f.apid, &before, &after);
    fuxi_spmi_sdam_unlock();
    if (!rc) __atomic_store_n(&gBootloaderMarked, 1u, __ATOMIC_RELEASE);
    if (text && cap) snprintf(text, cap, "reset: cell %02x -> %02x rc=%d", before, after, rc);
    if (rc) return 10 + rc;
    (void)psci(PsciSystemReset, 0);
    return 99;
}

void boot_reset_psci_emergency(void) {
    (void)psci(PsciSystemReset, 0);
}
