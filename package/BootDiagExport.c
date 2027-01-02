// SPDX-License-Identifier: BSD-2-Clause-Patent
// Xiaomi 13 (fuxi) diagnostic and UBWC scanout sysctl exports (aligned with UniXNU-sheng).
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kauth.h>
#include <sys/sysctl.h>
#include <kern/clock.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <IOKit/IOLib.h>
#if __has_include(<sys/msgbuf.h>)
#include <sys/msgbuf.h>
#define BDE_MSGBUF_TYPE struct msgbuf
#else
struct bde_msgbuf {
    int32_t msg_magic;
    int32_t msg_size;
    int32_t msg_bufx;
    int32_t msg_bufr;
    char *msg_bufc;
};
extern struct bde_msgbuf *msgbufp;
#define BDE_MSGBUF_TYPE struct bde_msgbuf
#endif

#define BDE_DC __attribute__((section("__DATA_CONST,__const")))

SYSCTL_DECL(_hw);
SYSCTL_DECL(_kern);

extern volatile int32_t native_dpu9_ubwc_mode __attribute__((weak_import));
extern bool native_dpu_ubwc_ready(void) __attribute__((weak_import));
extern bool fuxi_board_clock_monotonic_active(void) __attribute__((weak_import));
extern int fuxi_board_clock_monotonic_usecs(uint64_t sample[2]) __attribute__((weak_import));
extern int fuxi_board_clock_get_offset_us(int64_t *out) __attribute__((weak_import));
extern int fuxi_board_clock_set_offset_us(int64_t offset_us) __attribute__((weak_import));
extern int fuxi_gpu_smmu_diag(char *out, size_t cap) __attribute__((weak_import));
extern int fuxi_charger_diag(char *out, size_t cap) __attribute__((weak_import));
extern int fuxi_haptics_text(char *out, size_t capacity) __attribute__((weak_import));
extern int fuxi_haptics_play(uint32_t id, uint32_t magnitude) __attribute__((weak_import));
extern int fuxi_haptics_vibrate(uint32_t magnitude, uint32_t duration_ms) __attribute__((weak_import));
extern int fuxi_haptics_gain_control(int set, int value) __attribute__((weak_import));
extern size_t fuxi_llcc_text(char *out, size_t capacity) __attribute__((weak_import));
extern int fuxi_llcc_slice(unsigned slice, int on) __attribute__((weak_import));
extern volatile uint32_t sheng_power_mode __attribute__((weak_import));
extern void sheng_power_policy_set_mode(uint32_t mode, int from_userspace) __attribute__((weak_import));
extern volatile int32_t sheng_sleep_stats[8] __attribute__((weak_import));
extern volatile int32_t native_sleep_board_stats[7] __attribute__((weak_import));

static int unixnu_require_root(const struct sysctl_req *req) {
    if (!req->newptr) return 0;
    return kauth_cred_getuid(kauth_cred_get()) == 0 ? 0 : EPERM;
}

static int unixnu_dpu_ubwc_scanout SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    const bool ready = &native_dpu_ubwc_ready && native_dpu_ubwc_ready();
    int value = (ready && &native_dpu9_ubwc_mode)
        ? (int)__atomic_load_n(&native_dpu9_ubwc_mode, __ATOMIC_ACQUIRE)
        : 0;
    const int error = sysctl_handle_int(oidp, &value, 0, req);
    if (error || !req->newptr) return error;
    const int auth = unixnu_require_root(req);
    if (auth) return auth;
    if (value < 0 || value > 2) return EINVAL;
    if (value && !ready) return ENOTSUP;
    if (!&native_dpu9_ubwc_mode) return ENOTSUP;
    __atomic_store_n(&native_dpu9_ubwc_mode, (int32_t)value, __ATOMIC_RELEASE);
    return 0;
}

static const char d_dpu_ubwc_scanout[] BDE_DC =
    "Enable DPU UBWC 4.0 direct scanout (0=off, 1=apps, 2=all)";
SYSCTL_PROC(_hw, OID_AUTO, unixnu_dpu_ubwc_scanout,
            CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
            unixnu_dpu_ubwc_scanout, "I", d_dpu_ubwc_scanout);

static int unixnu_console_log SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    if (!req->newptr) return 0;
    const int auth = unixnu_require_root(req);
    if (auth) return auth;
    char buf[768];
    size_t len = req->newlen;
    if (len == 0) return 0;
    if (len >= sizeof(buf)) len = sizeof(buf) - 1;
    const int error = SYSCTL_IN(req, buf, len);
    if (error) return error;
    buf[len] = '\0';
    while (len > 0 && (buf[len - 1] == '\n' || buf[len - 1] == '\r')) {
        buf[--len] = '\0';
    }
    if (len > 0) printf("%s\n", buf);
    return 0;
}

static const char d_console_log[] BDE_DC =
    "Append root diagnostic line to kernel msgbuf";
SYSCTL_PROC(_hw, OID_AUTO, unixnu_console_log,
            CTLTYPE_STRING | CTLFLAG_WR | CTLFLAG_LOCKED, NULL, 0,
            unixnu_console_log, "A", d_console_log);

static int unixnu_dmesg SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    BDE_MSGBUF_TYPE *m = msgbufp;
    if (!m || !m->msg_bufc || m->msg_size <= 0) {
        const char empty = '\0';
        return SYSCTL_OUT(req, &empty, 1);
    }
    const char *ring = m->msg_bufc;
    uint32_t msg_size = (uint32_t)m->msg_size;
    if (msg_size > 1048576u) msg_size = 1048576u;
    int32_t raw_bufx = m->msg_bufx;
    const uint32_t start = (raw_bufx >= 0 && (uint32_t)raw_bufx < msg_size)
        ? (uint32_t)raw_bufx : 0u;

    /* Count non-NUL bytes in linearized ring order [start, msg_size) then [0, start). */
    size_t non_nul = 0;
    for (uint32_t i = start; i < msg_size; ++i) {
        if (ring[i] != '\0') ++non_nul;
    }
    for (uint32_t i = 0; i < start; ++i) {
        if (ring[i] != '\0') ++non_nul;
    }

    if (req->oldptr == USER_ADDR_NULL) {
        size_t hint = non_nul + 1u;
        if (non_nul > 0u) {
            hint += 4096u;
            if (hint > (size_t)msg_size + 1u) hint = (size_t)msg_size + 1u;
        }
        return SYSCTL_OUT(req, NULL, hint);
    }
    if (req->oldlen == 0) return ENOMEM;

    const size_t max_chars = req->oldlen - 1u;
    size_t skip = (non_nul > max_chars) ? (non_nul - max_chars) : 0u;
    size_t emitted = 0;
    char chunk[1024];
    size_t cpos = 0;

    for (unsigned pass = 0u; pass < 2u && emitted < max_chars; ++pass) {
        const uint32_t lo = (pass == 0u) ? start : 0u;
        const uint32_t hi = (pass == 0u) ? msg_size : start;
        for (uint32_t i = lo; i < hi && emitted < max_chars; ++i) {
            const char ch = ring[i];
            if (ch == '\0') continue;
            if (skip > 0u) {
                --skip;
                continue;
            }
            chunk[cpos++] = ch;
            ++emitted;
            if (cpos == sizeof(chunk)) {
                const int err = SYSCTL_OUT(req, chunk, cpos);
                if (err) return err;
                cpos = 0;
            }
        }
    }
    if (cpos > 0u) {
        const int err = SYSCTL_OUT(req, chunk, cpos);
        if (err) return err;
    }
    const char nul = '\0';
    return SYSCTL_OUT(req, &nul, 1);
}

static const char d_dmesg[] BDE_DC =
    "Read-only linearized kernel msgbuf (dmesg)";
SYSCTL_PROC(_hw, OID_AUTO, unixnu_dmesg,
            CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
            unixnu_dmesg, "A", d_dmesg);

static int unixnu_gpu_smmu_diag SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    char buf[512];
    memset(buf, 0, sizeof(buf));
    if (&fuxi_gpu_smmu_diag) {
        if (fuxi_gpu_smmu_diag(buf, sizeof(buf)) != 0) {
            strlcpy(buf, "error", sizeof(buf));
        }
    } else {
        strlcpy(buf, "unavailable", sizeof(buf));
    }
    buf[sizeof(buf) - 1] = '\0';
    const size_t len = strlen(buf);
    if (req->oldptr == USER_ADDR_NULL) {
        const size_t hint = (len + 33 < sizeof(buf)) ? (len + 33) : sizeof(buf);
        return SYSCTL_OUT(req, buf, hint);
    }
    size_t out_len = len + 1;
    if (req->oldlen < out_len) {
        if (req->oldlen == 0) return ENOMEM;
        buf[req->oldlen - 1] = '\0';
        out_len = req->oldlen;
    }
    return SYSCTL_OUT(req, buf, out_len);
}

static const char d_gpu_smmu_diag[] BDE_DC =
    "Read-only Adreno 740 GPU SMMU CB0 and table-switch diagnostics";
SYSCTL_PROC(_hw, OID_AUTO, unixnu_gpu_smmu_diag,
            CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
            unixnu_gpu_smmu_diag, "A", d_gpu_smmu_diag);

static int unixnu_charger_diag SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    char buf[512];
    memset(buf, 0, sizeof(buf));
    if (&fuxi_charger_diag) {
        if (fuxi_charger_diag(buf, sizeof(buf)) != 0) {
            strlcpy(buf, "error", sizeof(buf));
        }
    } else {
        strlcpy(buf, "unavailable", sizeof(buf));
    }
    buf[sizeof(buf) - 1] = '\0';
    const size_t len = strlen(buf);
    if (req->oldptr == USER_ADDR_NULL) {
        const size_t hint = (len + 33 < sizeof(buf)) ? (len + 33) : sizeof(buf);
        return SYSCTL_OUT(req, buf, hint);
    }
    size_t out_len = len + 1;
    if (req->oldlen < out_len) {
        if (req->oldlen == 0) return ENOMEM;
        buf[req->oldlen - 1] = '\0';
        out_len = req->oldlen;
    }
    return SYSCTL_OUT(req, buf, out_len);
}

static const char d_charger_diag[] BDE_DC =
    "Read-only Xiaomi 13 USB-PD/MiPPS charger auth, ICL, UCSI, and thermal diagnostics";
SYSCTL_PROC(_hw, OID_AUTO, unixnu_charger_diag,
            CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
            unixnu_charger_diag, "A", d_charger_diag);

static int unixnu_sleep_stats SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    char buf[256];
    memset(buf, 0, sizeof(buf));
    if (&sheng_sleep_stats && &native_sleep_board_stats) {
        const int32_t st  = __atomic_load_n(&sheng_sleep_stats[0], __ATOMIC_RELAXED);
        const int32_t pr  = __atomic_load_n(&native_sleep_board_stats[1], __ATOMIC_RELAXED);
        const int32_t rs  = __atomic_load_n(&native_sleep_board_stats[2], __ATOMIC_RELAXED);
        const int32_t pw  = __atomic_load_n(&native_sleep_board_stats[3], __ATOMIC_RELAXED);
        const int32_t tc  = __atomic_load_n(&native_sleep_board_stats[4], __ATOMIC_RELAXED);
        const int32_t rj  = __atomic_load_n(&native_sleep_board_stats[5], __ATOMIC_RELAXED);
        const int32_t li  = __atomic_load_n(&native_sleep_board_stats[6], __ATOMIC_RELAXED);
        const int32_t reg = __atomic_load_n(&sheng_sleep_stats[5], __ATOMIC_RELAXED);
        const int32_t ws  = __atomic_load_n(&sheng_sleep_stats[6], __ATOMIC_RELAXED);
        const int32_t po  = __atomic_load_n(&sheng_sleep_stats[7], __ATOMIC_RELAXED);
        snprintf(buf, sizeof(buf),
                 "state=%d prep=%d rest=%d pwr=%d touch=%d rej=%d last_intid=%d will_sleep=%d powered_on=%d reg_rc=%d",
                 st, pr, rs, pw, tc, rj, li, ws, po, reg);
    } else if (&sheng_sleep_stats) {
        const int32_t st  = __atomic_load_n(&sheng_sleep_stats[0], __ATOMIC_RELAXED);
        const int32_t pr  = __atomic_load_n(&sheng_sleep_stats[1], __ATOMIC_RELAXED);
        const int32_t tc  = __atomic_load_n(&sheng_sleep_stats[2], __ATOMIC_RELAXED);
        const int32_t pw  = __atomic_load_n(&sheng_sleep_stats[3], __ATOMIC_RELAXED);
        const int32_t reg = __atomic_load_n(&sheng_sleep_stats[5], __ATOMIC_RELAXED);
        const int32_t ws  = __atomic_load_n(&sheng_sleep_stats[6], __ATOMIC_RELAXED);
        const int32_t po  = __atomic_load_n(&sheng_sleep_stats[7], __ATOMIC_RELAXED);
        snprintf(buf, sizeof(buf),
                 "state=%d prep=%d pwr=%d touch=%d will_sleep=%d powered_on=%d reg_rc=%d",
                 st, pr, pw, tc, ws, po, reg);
    } else {
        strlcpy(buf, "unavailable", sizeof(buf));
    }
    buf[sizeof(buf) - 1] = '\0';
    const size_t len = strlen(buf);
    if (req->oldptr == USER_ADDR_NULL) {
        const size_t hint = (len + 33 < sizeof(buf)) ? (len + 33) : sizeof(buf);
        return SYSCTL_OUT(req, buf, hint);
    }
    size_t out_len = len + 1;
    if (req->oldlen < out_len) {
        if (req->oldlen == 0) return ENOMEM;
        buf[req->oldlen - 1] = '\0';
        out_len = req->oldlen;
    }
    return SYSCTL_OUT(req, buf, out_len);
}

static const char d_sleep_stats[] BDE_DC =
    "Read-only SM8550 platform sleep/wake counters";
SYSCTL_PROC(_hw, OID_AUTO, unixnu_sleep_stats,
            CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
            unixnu_sleep_stats, "A", d_sleep_stats);

static int unixnu_power_mode SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    int value = (&sheng_power_mode)
        ? (int)__atomic_load_n(&sheng_power_mode, __ATOMIC_ACQUIRE)
        : 0;
    const int error = sysctl_handle_int(oidp, &value, 0, req);
    if (error || !req->newptr) return error;
    const int auth = unixnu_require_root(req);
    if (auth) return auth;
    if (value < 0 || value > 2) return EINVAL;
    if (&sheng_power_policy_set_mode) {
        sheng_power_policy_set_mode((uint32_t)value, 1);
        return 0;
    }
    if (&sheng_power_mode) {
        __atomic_store_n(&sheng_power_mode, (uint32_t)value, __ATOMIC_RELEASE);
        return 0;
    }
    return ENOTSUP;
}

static const char d_power_mode[] BDE_DC =
    "Platform power mode (0=auto, 1=low_power, 2=high_power)";
SYSCTL_PROC(_kern, OID_AUTO, unixnu_power_mode,
            CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
            unixnu_power_mode, "I", d_power_mode);

// Monotonic clock sysctls expected by XNU clock_initialize_calendar, PerfPowerServices, locationd, and timed.
// Matches stock AppleDialogSPMIPMURTC 5 OIDs (0x4914140..0x4914288): CTLFLAG_KERN on all 5 OIDs,
// 4-byte IU kern.monotonicclock, 8B/16B kern.monotonicclock_usecs, RW+ANYBODY kern.monotoniclock_offset_usecs,
// and RW+ANYBODY kern.nvram_offset_usecs.
// Uses PMK8550 hardware RTC + SDAM2 persistence when board-clock!=0 is active, otherwise 1-us mach_continuous_time().
static int fuxi_read_monotonic_clock(uint64_t sample[2]) {
    if (&fuxi_board_clock_monotonic_active && fuxi_board_clock_monotonic_active() &&
        &fuxi_board_clock_monotonic_usecs) {
        return fuxi_board_clock_monotonic_usecs(sample);
    }
    const uint64_t cont = mach_continuous_time();
    const uint64_t abs_ticks = mach_absolute_time();
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(cont, &ns);
    sample[0] = ns / 1000ULL;
    sample[1] = abs_ticks;
    return 0;
}

static int fuxi_sysctl_monotonicclock SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    uint32_t secs = 0;
    if (req->oldptr != USER_ADDR_NULL) {
        uint64_t sample[2] = {0, 0};
        const int error = fuxi_read_monotonic_clock(sample);
        if (error) return error;
        secs = (uint32_t)(sample[0] / 1000000ULL);
    }
    return SYSCTL_OUT(req, &secs, sizeof(secs));
}

static int fuxi_sysctl_monotonicclock_usecs SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    uint64_t sample[2] = {0, 0};
    const size_t size = req->oldlen > sizeof(sample[0]) ? sizeof(sample) : sizeof(sample[0]);
    if (req->oldptr != USER_ADDR_NULL) {
        const int error = fuxi_read_monotonic_clock(sample);
        if (error) return error;
    }
    return SYSCTL_OUT(req, sample, size);
}

static int fuxi_sysctl_monotonicclock_rate_usecs SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    const uint64_t rate = (&fuxi_board_clock_monotonic_active && fuxi_board_clock_monotonic_active())
        ? 1000000ULL
        : 1ULL;
    return SYSCTL_OUT(req, &rate, sizeof(rate));
}

static int64_t fuxi_monotoniclock_offset_us;
static uint32_t fuxi_monotoniclock_offset_set;
static int64_t fuxi_nvram_offset_us;
static uint32_t fuxi_nvram_offset_set;

static int fuxi_compute_live_offset_us(int64_t *out) {
    uint64_t sample[2] = {0, 0};
    const int error = fuxi_read_monotonic_clock(sample);
    if (error) return error;
    clock_sec_t secs = 0;
    clock_usec_t usecs = 0;
    clock_get_calendar_microtime(&secs, &usecs);
    const int64_t cal_us = (int64_t)secs * 1000000LL + (int64_t)usecs;
    *out = cal_us - (int64_t)sample[0];
    return 0;
}

static int fuxi_store_offset_us(int64_t next_offset) {
    int bc_rc = ENODEV;
    if (&fuxi_board_clock_set_offset_us) {
        bc_rc = fuxi_board_clock_set_offset_us(next_offset);
    }
    if (bc_rc == 0) {
        // BoardClock is authoritative and synced to SDAM2; clear fallback cache so settimeofday()
        // updates are never shadowed by stale cached values.
        __atomic_store_n(&fuxi_monotoniclock_offset_us, next_offset, __ATOMIC_RELEASE);
        __atomic_store_n(&fuxi_monotoniclock_offset_set, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&fuxi_nvram_offset_us, next_offset, __ATOMIC_RELEASE);
        __atomic_store_n(&fuxi_nvram_offset_set, 1u, __ATOMIC_RELEASE);
        return 0;
    }
    if (bc_rc == ENODEV) {
        __atomic_store_n(&fuxi_monotoniclock_offset_us, next_offset, __ATOMIC_RELEASE);
        __atomic_store_n(&fuxi_monotoniclock_offset_set, 1u, __ATOMIC_RELEASE);
        __atomic_store_n(&fuxi_nvram_offset_us, next_offset, __ATOMIC_RELEASE);
        __atomic_store_n(&fuxi_nvram_offset_set, 1u, __ATOMIC_RELEASE);
        return 0;
    }
    return bc_rc;
}

static int fuxi_sysctl_monotoniclock_offset_usecs SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    int64_t offset = 0;
    if (req->oldptr != USER_ADDR_NULL) {
        int bc_rc = ENODEV;
        if (&fuxi_board_clock_get_offset_us) {
            bc_rc = fuxi_board_clock_get_offset_us(&offset);
        }
        if (bc_rc != 0) {
            if (bc_rc == ENODEV && __atomic_load_n(&fuxi_monotoniclock_offset_set, __ATOMIC_ACQUIRE)) {
                offset = __atomic_load_n(&fuxi_monotoniclock_offset_us, __ATOMIC_ACQUIRE);
            } else {
                const int error = fuxi_compute_live_offset_us(&offset);
                if (error) return error;
            }
        }
    }
    int error = SYSCTL_OUT(req, &offset, sizeof(offset));
    if (error || req->newptr == USER_ADDR_NULL) return error;
    if (req->newlen != sizeof(offset)) return EINVAL;
    int64_t next_offset = 0;
    error = SYSCTL_IN(req, &next_offset, sizeof(next_offset));
    if (error) return error;
    return fuxi_store_offset_us(next_offset);
}

static int fuxi_sysctl_nvram_offset_usecs SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    int64_t offset = 0;
    if (req->oldptr != USER_ADDR_NULL) {
        int bc_rc = ENODEV;
        if (&fuxi_board_clock_get_offset_us) {
            bc_rc = fuxi_board_clock_get_offset_us(&offset);
        }
        if (bc_rc != 0) {
            if (__atomic_load_n(&fuxi_nvram_offset_set, __ATOMIC_ACQUIRE)) {
                offset = __atomic_load_n(&fuxi_nvram_offset_us, __ATOMIC_ACQUIRE);
            } else if (__atomic_load_n(&fuxi_monotoniclock_offset_set, __ATOMIC_ACQUIRE)) {
                offset = __atomic_load_n(&fuxi_monotoniclock_offset_us, __ATOMIC_ACQUIRE);
            } else {
                offset = 0;
            }
        }
    }
    int error = SYSCTL_OUT(req, &offset, sizeof(offset));
    if (error || req->newptr == USER_ADDR_NULL) return error;
    if (req->newlen != sizeof(offset)) return EINVAL;
    int64_t next_offset = 0;
    error = SYSCTL_IN(req, &next_offset, sizeof(next_offset));
    if (error) return error;
    return fuxi_store_offset_us(next_offset);
}

static const char d_monotonicclock[] BDE_DC =
    "Monotonic clock seconds";
static const char d_monotonicclock_usecs[] BDE_DC =
    "Monotonic clock microseconds with optional Mach absolute time sample";
static const char d_monotonicclock_rate_usecs[] BDE_DC =
    "Monotonic clock resolution in microseconds";
static const char d_monotoniclock_offset_usecs[] BDE_DC =
    "Calendar minus monotonic clock offset in microseconds";
static const char d_nvram_offset_usecs[] BDE_DC =
    "NVRAM-synchronized RTC offset in microseconds";

SYSCTL_PROC(_kern, OID_AUTO, monotonicclock,
            CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_KERN | CTLFLAG_LOCKED, NULL, 0,
            fuxi_sysctl_monotonicclock, "IU", d_monotonicclock);
SYSCTL_PROC(_kern, OID_AUTO, monotonicclock_usecs,
            CTLTYPE_QUAD | CTLFLAG_RD | CTLFLAG_KERN | CTLFLAG_LOCKED, NULL, 0,
            fuxi_sysctl_monotonicclock_usecs, "Q", d_monotonicclock_usecs);
SYSCTL_PROC(_kern, OID_AUTO, monotonicclock_rate_usecs,
            CTLTYPE_QUAD | CTLFLAG_RD | CTLFLAG_KERN | CTLFLAG_LOCKED, NULL, 0,
            fuxi_sysctl_monotonicclock_rate_usecs, "Q", d_monotonicclock_rate_usecs);
SYSCTL_PROC(_kern, OID_AUTO, monotoniclock_offset_usecs,
            CTLTYPE_QUAD | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_KERN | CTLFLAG_LOCKED,
            NULL, 0, fuxi_sysctl_monotoniclock_offset_usecs, "Q",
            d_monotoniclock_offset_usecs);
SYSCTL_PROC(_kern, OID_AUTO, nvram_offset_usecs,
            CTLTYPE_QUAD | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_KERN | CTLFLAG_LOCKED,
            NULL, 0, fuxi_sysctl_nvram_offset_usecs, "Q",
            d_nvram_offset_usecs);

static int unixnu_haptics SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    char out[768];
    if (!&fuxi_haptics_text) return ENOTSUP;
    (void)fuxi_haptics_text(out, sizeof(out));
    return SYSCTL_OUT(req, out, strlen(out) + 1);
}
static const char d_haptics[] BDE_DC =
    "Haptics module, resonance period, waveform sessions with FIFO fill levels, SPMI time";
SYSCTL_PROC(_kern, OID_AUTO, unixnu_haptics,
            CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
            unixnu_haptics, "A", d_haptics);

static int unixnu_haptics_play SYSCTL_HANDLER_ARGS {
#pragma unused(arg1, arg2)
    if (!&fuxi_haptics_play || !&fuxi_haptics_vibrate) return ENOTSUP;
    int value = 0;
    const int error = sysctl_handle_int(oidp, &value, 0, req);
    if (error || !req->newptr) return error;
    const int auth = unixnu_require_root(req);
    if (auth) return auth;
    const int rc = (value >= 10 && value <= 2000)
        ? fuxi_haptics_vibrate(0x7fffu, (uint32_t)value)
        : fuxi_haptics_play((uint32_t)value, 0x7fffu);
    return !rc ? 0 : EIO;
}
static const char d_haptics_play[] BDE_DC =
    "Plays at full strength: 0..5 effect_0..5, 32768..32776 primitive_0..8, 10..2000 constant vibration ms";
SYSCTL_PROC(_kern, OID_AUTO, unixnu_haptics_play,
            CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
            unixnu_haptics_play, "I", d_haptics_play);

static int unixnu_haptics_gain SYSCTL_HANDLER_ARGS {
#pragma unused(arg1, arg2)
    if (!&fuxi_haptics_gain_control) return ENOTSUP;
    int value = fuxi_haptics_gain_control(0, 0);
    const int error = sysctl_handle_int(oidp, &value, 0, req);
    if (error || !req->newptr) return error;
    const int auth = unixnu_require_root(req);
    if (auth) return auth;
    return fuxi_haptics_gain_control(1, value) == 0 ? 0 : EINVAL;
}
static const char d_haptics_gain[] BDE_DC =
    "Strength of iOS haptic waveforms, 0..32767 for 0..7200 mV, from the next waveform on";
SYSCTL_PROC(_kern, OID_AUTO, unixnu_haptics_gain,
            CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
            unixnu_haptics_gain, "I", d_haptics_gain);

static int unixnu_llcc SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    enum { kBytes = 8192 };
    if (!&fuxi_llcc_text || !&fuxi_llcc_slice) return ENOTSUP;
    if (req->newptr) {
        char text[8] = "";
        const int auth = unixnu_require_root(req);
        if (auth) return auth;
        const int error = sysctl_handle_string(oidp, text, sizeof(text), req);
        if (error) return error;
        char *end = NULL;
        const unsigned slice = (unsigned)strtouq(text, &end, 10);
        if (end == text || *end != '=') return EINVAL;
        return fuxi_llcc_slice(slice, end[1] == '1') ? EIO : 0;
    }
    if (!req->oldptr) {
        req->oldidx = kBytes;
        return 0;
    }
    char *text = IOMallocData(kBytes);
    if (!text) return ENOMEM;
    const size_t bytes = fuxi_llcc_text(text, kBytes);
    const int error = bytes ? SYSCTL_OUT(req, text, bytes) : ENXIO;
    IOFreeData(text, kBytes);
    return error;
}
static const char d_llcc[] BDE_DC =
    "Slices of the system level cache; <slice>=0 or 1 switches one of the always active ones";
SYSCTL_PROC(_kern, OID_AUTO, unixnu_llcc,
            CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
            unixnu_llcc, "A", d_llcc);
