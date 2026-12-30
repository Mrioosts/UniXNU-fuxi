// SPDX-License-Identifier: MIT
// Board boot policy and built-in boot-args for Xiaomi 13 (fuxi, SM8550).
// Runs after writable persistent Data mounts, before the unchanged launchd exec.
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/proc.h>
#include <sys/sysproto.h>
#include <sys/fcntl.h>
#include <sys/stat.h>
#include <sys/vnode.h>
#include <sys/uio.h>
#include <sys/kauth.h>
#include <kern/kalloc.h>
#include <pexpert/pexpert.h>

extern void boot_log_startup_result(const char *, int) __attribute__((weak_import));
extern uint32_t vm_compressor_mode __attribute__((weak_import));
extern int memorystatus_freeze_enabled __attribute__((weak_import));
static int policy_step(const char *stage, int result) {
    if (&boot_log_startup_result) boot_log_startup_result(stage, result);
    return result;
}
#define POLICY_CALL(stage, expression) (policy_step(stage " enter", 0), policy_step(stage " returned", (expression)))

static const char policy_head[] __attribute__((section("__DATA_CONST,__const"))) =
    "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
    "<!DOCTYPE plist PUBLIC \"-//Apple//DTD PLIST 1.0//EN\" \"http://www.apple.com/DTDs/PropertyList-1.0.dtd\">\n"
    "<plist version=\"1.0\"><dict>";
static const char policy_watchdogd[] __attribute__((section("__DATA_CONST,__const"))) =
    "<key>com.apple.watchdogd</key><true/>";
static const char policy_tail[] __attribute__((section("__DATA_CONST,__const"))) = "</dict></plist>\n";

// lite=1: background indexing / analytics / crash-loop daemons disabled on bring-up.
// CRITICAL: Never disable com.apple.CommCenter, com.apple.identityservicesd, com.apple.locationd,
// com.apple.passd, com.apple.apsd, com.apple.cameracaptured, com.apple.PerfPowerServices,
// com.apple.cloudd, com.apple.cloudphotod, com.apple.bird, com.apple.cdpd, com.apple.akd,
// com.apple.accountsd, com.apple.appleaccountd, com.apple.SecureBackupDaemon,
// com.apple.ProtectedCloudKeySyncing, com.apple.siriactionsd, or com.apple.duetexpertd —
// fuxi has active pure-kernel camera, SDX70 CommCenter, GNSS locationd, AppleAuthStore auth/iCloud/APNS,
// native battery/thermal reporting, Control Center WidgetKit controls (INAppIntent -> VCVoiceShortcutClient
// sync XPC to com.apple.siri.VoiceShortcuts.xpc hosted by siriactionsd; disabling it makes every Control
// Center widget extension hit WidgetKit/ControlAction.swift fatalError), and PosterBoard gallery (duetexpertd).
// Always-disabled daemons whose Apple hardware (SEP FairPlay / GF2, U2/Rose UWB, macOS FSKit,
// Apple Always-On Sensor, MagSafe/Centauri NFC) does not exist on SM8550 Xiaomi 13, plus
// com.apple.ReportMemoryException (kept here rather than built-in disable-jobs= so passing a
// custom disable-jobs= on the bootloader command line never re-enables it). Kept separate from
// lite_jobs[] so disabling lite=0 does not re-enable crash-looping hardware-absent daemons
// (notably lskdd, whose launchd throttling deadlocks mediaplaybackd PKDGetSystemCPC sync XPC,
// and centaurid, which loops every 10 s after Chip::hasHardware: no, builtIn: no); individual
// labels remain overridable via enable-jobs=.
static const char always_disabled_jobs[] __attribute__((section("__DATA_CONST,__const"))) =
    "com.apple.fairplayd.H2,com.apple.fairplayd.A2,com.apple.lskdd,"
    "com.apple.filesystems.fskitd,com.apple.aonsensed,com.apple.centaurid,"
    "com.apple.ReportMemoryException";

static const char lite_jobs[] __attribute__((section("__DATA_CONST,__const"))) =
    "com.apple.photoanalysisd,com.apple.mediaanalysisd,com.apple.mediastream.mstreamd,"
    "com.apple.findmy.findmybeaconingd,"
    "com.apple.softwareupdateservicesd,com.apple.ndoagent,com.apple.biomesyncd,"
    "com.apple.eyereliefd,"
    "com.apple.mobile.obliteration,com.apple.coreduetd,com.apple.perfpowermetricd,"
    "com.apple.siriinferenced,com.apple.siriknowledged,"
    "com.apple.modelcatalogd,com.apple.coresymbolicationd,"
    "com.apple.pfd";

// Always-on board switches (pexpert/gen/bootargs.c reads these after the bootloader command line,
// which always wins so any switch can be overridden at boot). Keeps board.toml kernel_args well
// below the 1000-byte bootloader limit while matching full SM8550/sheng performance & reliability.
// Hardware-verified on Xiaomi 13 iOS 27.0.1: gpu-ifpc=1 (paired with safe zeroed CB0_TTBR1),
// cpufreq-panel-off-park=1 (parks 5 P/Prime cores 1 s after panel-off with 0 ms wake restore),
// platform-sleep=1 (SM8550 Idle Sleep + clean full wake), armcpu-edge=1, armcpu-psci-idle=2,
// board-clock=1 (PMK8550 monotonic RTC + in-memory wall offset without trusting or clobbering
// Android HyperOS's dual-boot SDAM2 0xbc cell), cpufreq-boost-max-c=90 (aligned with ThermalPolicy
// 85/90/95 C envelope), and lite=1 (disables 16 background analytics/indexing daemons). On iOS,
// ThermalLevel runs full in-kernel multi-source pressure fusion automatically (state=2) without
// exposing macOS's 1-key AppleSMCSensorDispatcher stub to iOS thermalmonitord; macOS-only
// gop-timed-present=1, thermal-level=1, and board-clock=7 stay gated to XNU_TARGET_OS_OSX.
// NOTE: vmm-hide is intentionally NOT set here because fuxi-vmm-present-proc-filter.patch defines
// the complete 47-process iOS 27 native_vmm_hide_default[] (including Weather/WeatherWidget,
// corebrightnessd, ControlCenter, wifip2pd, sharingd, rapportd, backboardd, CommCenter*, AppStore,
// Music, jetpackassetd, audiomxd, cameracaptured); setting vmm-hide= here would override that list.
char PE_builtin_boot_args[] =
    "owner-staged-apps=1 owner-dataprotect=1 uefi-watchdog=0 log=1 "
    "sched_preemption_disable_debug_mode=0 interrupt-masked-debug-mode=0 validation_disables=0x11040 "
    "timebase-user=1 boot-payload-release=1 "
    "thermal=1 thermal-ms=100 board-clock=1 "
    "cpufreq-boost=1 cpufreq-boost-max-c=90 gpu-pool=0 "
    "gpu-ifpc=1 gpu-dcvs-boost-ms=100 gpu-dcvs-hid-boost=1 "
    "cpufreq-panel-off-park=1 platform-sleep=1 "
    "vsync-fixed=1 kernel_stack_pages=2 acm_fastsim=1 "
    "wifi-aspm=1 native-ufs-ah8=15 armcpu-psci-idle=2 armcpu-edge=1 "
    "exec-env=iconservicesagent:CI_ENABLE_MPS=0 ci-mps=0 "
    "gpu-owned-coherent=1 disable-watchdogd=1 offline-legacy-cpu-present=1 sheng-video=1 "
    "lite=1 no-lc=1 jetsam-min-mb=256 "
    "ios-auth-compat=1 ios-store-compat=1 unixnu-fp-pager=1 thid_should_crash=0"
#if defined(XNU_TARGET_OS_OSX) && XNU_TARGET_OS_OSX
    " gop-timed-present=1 thermal-level=1 board-clock=7"
#endif
    ;

enum {
    kPolicyBufCap = 16384u,
    kPolicyExistingMax = 16384u,
};
volatile int sheng_watchdog_policy_status = -1;

// setup=1 or data-reset=2: remove Setup's completion flags once so this boot shows the Hello page.
static int sheng_boot_setup_reset(proc_t p, uint64_t scratch) {
    static const char *const files[] = {
        "/private/var/mobile/Library/Preferences/com.apple.purplebuddy.plist",
        "/private/var/mobile/Library/Preferences/com.apple.purplebuddy.notbackedup.plist"
    };
    for (unsigned i = 0; i < sizeof(files) / sizeof(files[0]); ++i) {
        int32_t result = 0;
        int error = copyout(files[i], scratch, strlen(files[i]) + 1);
        if (error) return error;
        struct unlink_args rm = {.path = scratch};
        error = unlink(p, &rm, &result);
        if (error && error != ENOENT) return error;
    }
    return 0;
}

static int policy_append_bytes(char *buf, size_t *len, size_t cap, const char *src, size_t n) {
    if (*len + n + 1u > cap) return EINVAL;
    memcpy(buf + *len, src, n);
    *len += n;
    buf[*len] = '\0';
    return 0;
}

static int policy_append_str(char *buf, size_t *len, size_t cap, const char *s) {
    return policy_append_bytes(buf, len, cap, s, strlen(s));
}

static const char *find_bytes(const char *hay, size_t hay_len, const char *needle, size_t needle_len) {
    if (!needle_len || hay_len < needle_len) return NULL;
    const size_t limit = hay_len - needle_len;
    for (size_t i = 0; i <= limit; ++i) {
        if (hay[i] == needle[0] && memcmp(hay + i, needle, needle_len) == 0) {
            return hay + i;
        }
    }
    return NULL;
}

static int policy_has_key(const char *buf, size_t len, const char *key, size_t key_len) {
    if (!key_len || len < key_len + 11u) return 0;
    const char *p = buf;
    const char *end = buf + len;
    while (p < end) {
        const char *open_tag = find_bytes(p, (size_t)(end - p), "<key>", 5u);
        if (!open_tag) break;
        const char *k = open_tag + 5;
        if ((size_t)(end - k) >= key_len + 6u &&
            memcmp(k, key, key_len) == 0 &&
            memcmp(k + key_len, "</key>", 6u) == 0) {
            return 1;
        }
        p = k;
    }
    return 0;
}

static int policy_append_kv(char *buf, size_t *len, size_t cap, const char *key, size_t key_len, int disabled) {
    if (!key_len) return 0;
    if (policy_has_key(buf, *len, key, key_len)) return 0;
    const char *val = disabled ? "</key><true/>" : "</key><false/>";
    const size_t val_len = disabled ? 13u : 14u;
    const size_t tail_reserve = sizeof(policy_tail);
    if (*len + 5u + key_len + val_len + tail_reserve > cap) return EINVAL;
    (void)policy_append_bytes(buf, len, cap, "<key>", 5u);
    (void)policy_append_bytes(buf, len, cap, key, key_len);
    (void)policy_append_bytes(buf, len, cap, val, val_len);
    return 0;
}

static int append_job_state(char *buf, size_t *len, size_t cap, const char **cursor, int disabled) {
    const char *c = *cursor, *e = c;
    while (*e && *e != ',') ++e;
    int error = 0;
    if (e > c) {
        error = policy_append_kv(buf, len, cap, c, (size_t)(e - c), disabled);
    }
    *cursor = *e ? e + 1 : e;
    return error;
}

static int append_job(char *buf, size_t *len, size_t cap, const char **cursor) {
    return append_job_state(buf, len, cap, cursor, 1);
}

static int job_in_list(const char *list, const char *start, size_t len) {
    for (const char *p = list; *p;) {
        const char *q = p;
        while (*q && *q != ',') ++q;
        if ((size_t)(q - p) == len && !memcmp(p, start, len)) return 1;
        p = *q ? q + 1 : q;
    }
    return 0;
}

static int key_equals_lit(const char *key, size_t klen, const char *lit) {
    const size_t n = strlen(lit);
    return klen == n && memcmp(key, lit, n) == 0;
}

// Keys governed by board policy or boot-args (lite=, modem=, disable-watchdogd=, always_disabled_jobs):
// stale <true/> entries left in disabled.plist by an earlier boot must NEVER override the current boot's
// explicit enabled policy (e.g. lite=0, modem=1, disable-watchdogd=0).
static int is_board_managed_job(const char *key, size_t klen) {
    if (key_equals_lit(key, klen, "com.apple.watchdogd") ||
        key_equals_lit(key, klen, "com.apple.CommCenter") ||
        key_equals_lit(key, klen, "com.apple.iconservices.iconservicesagent") ||
        key_equals_lit(key, klen, "com.apple.siriactionsd") ||
        key_equals_lit(key, klen, "com.apple.duetexpertd")) {
        return 1;
    }
    return job_in_list(always_disabled_jobs, key, klen) ||
           job_in_list(lite_jobs, key, klen);
}

static int xml_key_char_valid(char ch) {
    const unsigned char u = (unsigned char)ch;
    if (u <= 0x20u || u >= 0x7fu) return 0;
    return ch != '<' && ch != '>' && ch != '&' && ch != '"' && ch != '\'';
}

static const char *skip_xml_ws(const char *p, const char *end) {
    while (p < end && (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n')) ++p;
    return p;
}

// Read existing disabled.plist via kernel VFS without truncating; returns NULL if absent/unreadable/corrupt.
static char *read_existing_policy(const char *path, size_t *out_len, size_t *out_alloc, int *out_meta_ok) {
    *out_len = 0;
    *out_alloc = 0;
    *out_meta_ok = 0;
    vfs_context_t ctx = vfs_context_kernel();
    vnode_t vp = NULL;
    int err = vnode_open(path, FREAD | O_NOFOLLOW, 0, 0, &vp, ctx);
    if (err || !vp) return NULL;
    struct vnode_attr va;
    VATTR_INIT(&va);
    VATTR_WANTED(&va, va_data_size);
    VATTR_WANTED(&va, va_mode);
    VATTR_WANTED(&va, va_uid);
    VATTR_WANTED(&va, va_gid);
    err = vnode_getattr(vp, &va, ctx);
    char *buf = NULL;
    size_t len = 0, alloc_size = 0;
    if (!err && vnode_vtype(vp) == VREG &&
        va.va_data_size > 0 && va.va_data_size <= kPolicyExistingMax) {
        len = (size_t)va.va_data_size;
        alloc_size = len + 1u;
        buf = (char *)kalloc_data(alloc_size, Z_WAITOK);
        if (buf) {
            int resid = 0;
            err = vn_rdwr(UIO_READ, vp, (caddr_t)buf, (int)len, 0, UIO_SYSSPACE, IO_NOAUTH,
                          vfs_context_ucred(ctx), &resid, vfs_context_proc(ctx));
            if (err || resid != 0) {
                kfree_data(buf, alloc_size);
                buf = NULL;
                len = 0;
                alloc_size = 0;
            } else {
                buf[len] = '\0';
                if (VATTR_IS_SUPPORTED(&va, va_uid) && va.va_uid == 0 &&
                    VATTR_IS_SUPPORTED(&va, va_gid) && va.va_gid == 0 &&
                    VATTR_IS_SUPPORTED(&va, va_mode) && (va.va_mode & 0777) == 0644) {
                    *out_meta_ok = 1;
                }
            }
        }
    }
    (void)vnode_close(vp, FREAD, ctx);
    *out_len = len;
    *out_alloc = alloc_size;
    return buf;
}

// Merge valid <key>...</key><true/>|<false/> pairs from an existing XML disabled.plist that are
// not already governed by board policy or boot-args. Gracefully stops on non-XML/corrupt input.
static unsigned merge_existing_policy(char *buf, size_t *len, size_t cap,
                                      const char *existing, size_t existing_len) {
    if (!existing || existing_len < 13u) return 0;
    // Reject binary plists or NUL-containing files cleanly.
    for (size_t i = 0; i < existing_len; ++i) {
        if (existing[i] == '\0') return 0;
    }
    const char *dict = find_bytes(existing, existing_len, "<dict>", 6u);
    if (!dict) return 0;
    const char *cur = dict + 6;
    const char *existing_end = existing + existing_len;
    const char *dict_end = find_bytes(cur, (size_t)(existing_end - cur), "</dict>", 7u);
    if (!dict_end) return 0;
    unsigned preserved = 0;
    while (cur < dict_end) {
        cur = skip_xml_ws(cur, dict_end);
        if (cur >= dict_end) break;
        if ((size_t)(dict_end - cur) < 5u || memcmp(cur, "<key>", 5u) != 0) break;
        const char *kstart = cur + 5;
        const char *kend = find_bytes(kstart, (size_t)(dict_end - kstart), "</key>", 6u);
        if (!kend || kend >= dict_end) break;
        const size_t klen = (size_t)(kend - kstart);
        cur = skip_xml_ws(kend + 6, dict_end);
        int disabled = -1;
        if ((size_t)(dict_end - cur) >= 7u && memcmp(cur, "<true/>", 7u) == 0) {
            disabled = 1;
            cur += 7;
        } else if ((size_t)(dict_end - cur) >= 8u && memcmp(cur, "<true />", 8u) == 0) {
            disabled = 1;
            cur += 8;
        } else if ((size_t)(dict_end - cur) >= 8u && memcmp(cur, "<false/>", 8u) == 0) {
            disabled = 0;
            cur += 8;
        } else if ((size_t)(dict_end - cur) >= 9u && memcmp(cur, "<false />", 9u) == 0) {
            disabled = 0;
            cur += 9;
        } else {
            break;
        }
        int valid = (klen > 0u && klen < 256u);
        for (size_t i = 0; valid && i < klen; ++i) {
            if (!xml_key_char_valid(kstart[i])) valid = 0;
        }
        if (!valid || is_board_managed_job(kstart, klen) || policy_has_key(buf, *len, kstart, klen)) continue;
        if (policy_append_kv(buf, len, cap, kstart, klen, disabled) != 0) break;
        preserved++;
    }
    return preserved;
}

int sheng_boot_watchdog_policy(void *process, uint64_t scratch) {
#ifdef KERNEL
    extern void sheng_wait_display_ready(uint32_t timeout_ms) __attribute__((weak_import));
    if (&sheng_wait_display_ready) sheng_wait_display_ready(3000u);
#endif
    proc_t p = process;
    char jobs[256], enable_jobs[256];
    int enabled = 0, error = 0, fd = -1, skipped_write = 0, tmp_created = 0;
    unsigned preserved = 0;
    int32_t result = 0;
    PE_parse_boot_argn("disable-watchdogd", &enabled, sizeof(enabled));
    if (!PE_parse_boot_argn("disable-jobs", jobs, sizeof(jobs))) jobs[0] = 0;
    jobs[sizeof(jobs) - 1] = 0;
    if (!PE_parse_boot_argn("enable-jobs", enable_jobs, sizeof(enable_jobs))) enable_jobs[0] = 0;
    enable_jobs[sizeof(enable_jobs) - 1] = 0;
    int lite = 0;
    PE_parse_boot_argn("lite", &lite, sizeof(lite));
    if (lite != 1 && lite != 2) lite = 0;
    int modem = 1;
    PE_parse_boot_argn("modem", &modem, sizeof(modem));
    if (enabled != 1) enabled = 0;
    for (const char *c = enable_jobs; *c; ++c) {
        if (!((*c >= 'a' && *c <= 'z') || (*c >= 'A' && *c <= 'Z') || (*c >= '0' && *c <= '9') ||
              *c == '.' || *c == '-' || *c == '_' || *c == ','))
            return EINVAL;
    }
    for (const char *c = jobs; *c; ++c) {
        if (!((*c >= 'a' && *c <= 'z') || (*c >= 'A' && *c <= 'Z') || (*c >= '0' && *c <= '9') ||
              *c == '.' || *c == '-' || *c == '_' || *c == ','))
            return EINVAL;
    }
    int setup = 0, reset = 0;
    PE_parse_boot_argn("setup", &setup, sizeof(setup));
    PE_parse_boot_argn("data-reset", &reset, sizeof(reset));
    if (reset == 2) setup = 1;
    if (setup == 1 && (error = sheng_boot_setup_reset(p, scratch))) {
        sheng_watchdog_policy_status = error;
        printf("fuxi setup flags reset failed: %d\n", error);
        return error;
    }
    if (setup == 1) printf("fuxi setup flags reset: Hello page on this boot\n");
    // Ensure /private/var/vm exists on both fresh and existing persistent Data volumes
    // so iOS 27 Memory Freezer (VM_PAGER_FREEZER_WITH_SWAP = 32) can create /private/var/vm/swapfileN.
    const char *vm_dir = "/private/var/vm";
    int vm_dir_error = copyout(vm_dir, scratch, strlen(vm_dir) + 1);
    if (!vm_dir_error) {
        struct mkdir_args vm_md = {.path = scratch, .mode = 0755};
        vm_dir_error = POLICY_CALL("vm swap dir mkdir", mkdir(p, &vm_md, &result));
        if (vm_dir_error == EEXIST) vm_dir_error = 0;
    }
    if (vm_dir_error) {
        printf("fuxi vm swap dir (/private/var/vm) mkdir failed: %d\n", vm_dir_error);
    }

    char *policy = (char *)kalloc_data(kPolicyBufCap, Z_WAITOK);
    char *existing = NULL;
    size_t policy_len = 0, existing_len = 0, existing_alloc = 0;
    int existing_meta_ok = 0;
    if (!policy) {
        sheng_watchdog_policy_status = ENOMEM;
        return ENOMEM;
    }
    policy[0] = '\0';

    const char *directory = "/private/var/db/com.apple.xpc.launchd";
    const char *path = "/private/var/db/com.apple.xpc.launchd/disabled.plist";
    const char *tmp_path = "/private/var/db/com.apple.xpc.launchd/disabled.plist.tmp";
    existing = read_existing_policy(path, &existing_len, &existing_alloc, &existing_meta_ok);

    if ((error = policy_append_str(policy, &policy_len, kPolicyBufCap, policy_head))) goto done;
    if (enabled && !job_in_list(enable_jobs, "com.apple.watchdogd", sizeof("com.apple.watchdogd") - 1u)) {
        if ((error = policy_append_str(policy, &policy_len, kPolicyBufCap, policy_watchdogd))) goto done;
    }
    for (const char *c = always_disabled_jobs; *c;) {
        const char *e = c;
        while (*e && *e != ',') ++e;
        if (e > c && job_in_list(enable_jobs, c, (size_t)(e - c))) {
            c = *e ? e + 1 : e;
            continue;
        }
        if ((error = append_job(policy, &policy_len, kPolicyBufCap, &c))) goto done;
    }
    if (lite) {
        for (const char *c = lite_jobs; *c;) {
            const char *e = c;
            while (*e && *e != ',') ++e;
            if (e > c && (job_in_list(enable_jobs, c, (size_t)(e - c)) ||
                          job_in_list(always_disabled_jobs, c, (size_t)(e - c)))) {
                c = *e ? e + 1 : e;
                continue;
            }
            if ((error = append_job(policy, &policy_len, kPolicyBufCap, &c))) goto done;
        }
    }
    // Disable CommCenter whenever modem=0 is explicitly requested (even when lite=0).
    if (modem == 0 && !job_in_list(enable_jobs, "com.apple.CommCenter", sizeof("com.apple.CommCenter") - 1u)) {
        const char *cc = "com.apple.CommCenter";
        if ((error = append_job(policy, &policy_len, kPolicyBufCap, &cc))) goto done;
    }
    if (lite == 2) {
        const char *icon_agent = "com.apple.iconservices.iconservicesagent";
        if (!job_in_list(enable_jobs, icon_agent, strlen(icon_agent))) {
            if ((error = append_job(policy, &policy_len, kPolicyBufCap, &icon_agent))) goto done;
        }
    }
    for (const char *c = jobs; *c;) {
        const char *e = c;
        while (*e && *e != ',') ++e;
        if (e > c && job_in_list(enable_jobs, c, (size_t)(e - c))) {
            c = *e ? e + 1 : e;
            continue;
        }
        if ((error = append_job(policy, &policy_len, kPolicyBufCap, &c))) goto done;
    }
    for (const char *c = enable_jobs; *c;) {
        if ((error = append_job_state(policy, &policy_len, kPolicyBufCap, &c, 0))) goto done;
    }
    if (existing) {
        preserved = merge_existing_policy(policy, &policy_len, kPolicyBufCap, existing, existing_len);
    }
    if ((error = policy_append_str(policy, &policy_len, kPolicyBufCap, policy_tail))) goto done;

    if ((error = copyout(directory, scratch, strlen(directory) + 1))) goto done;
    struct mkdir_args md = {.path = scratch, .mode = 0755};
    error = POLICY_CALL("launch policy mkdir", mkdir(p, &md, &result));
    if (error && error != EEXIST) goto done;
    error = 0;

    if (existing && existing_meta_ok && existing_len == policy_len &&
        memcmp(existing, policy, policy_len) == 0) {
        skipped_write = 1;
        goto done;
    }

    // Write atomically via disabled.plist.tmp + fsync + rename instead of O_TRUNC in-place
    // so a power cut or write failure never leaves disabled.plist empty or truncated.
    if ((error = copyout(tmp_path, scratch, strlen(tmp_path) + 1))) goto done;
    struct open_args op = {.path = scratch, .flags = O_WRONLY | O_CREAT | O_TRUNC | O_NOFOLLOW, .mode = 0644};
    if ((error = POLICY_CALL("launch policy open", open(p, &op, &result)))) goto done;
    fd = result;
    tmp_created = 1;
    for (size_t sent = 0; sent < policy_len;) {
        size_t piece = policy_len - sent < 0x1f0 ? policy_len - sent : 0x1f0;
        if ((error = copyout(policy + sent, scratch + 0x200, piece))) goto done;
        struct write_args wr = {.fd = fd, .cbuf = scratch + 0x200, .nbyte = piece};
        user_ssize_t written = 0;
        if ((error = POLICY_CALL("launch policy write", write(p, &wr, &written)))) goto done;
        if (written != (user_ssize_t)piece) { error = EIO; goto done; }
        sent += piece;
    }
    struct fchown_args owner = {.fd = fd, .uid = 0, .gid = 0};
    if ((error = POLICY_CALL("launch policy chown", fchown(p, &owner, &result)))) goto done;
    struct fchmod_args mode = {.fd = fd, .mode = 0644};
    if ((error = POLICY_CALL("launch policy chmod", fchmod(p, &mode, &result)))) goto done;
    struct fsync_args sync = {.fd = fd};
    if ((error = POLICY_CALL("launch policy fsync", fsync(p, &sync, &result)))) goto done;
    struct fstat64_args sa = {.fd = fd, .ub = scratch + 0x800};
    struct stat64 st = {0};
    if ((error = POLICY_CALL("launch policy stat", sys_fstat64(p, &sa, &result))) ||
        (error = copyin(sa.ub, &st, sizeof(st))))
        goto done;
    if (st.st_uid != 0 || st.st_gid != 0 || !S_ISREG(st.st_mode) ||
        (st.st_mode & 0777) != 0644 || st.st_size != (off_t)policy_len) {
        error = EINVAL;
        goto done;
    }
    {
        struct close_args cl = {.fd = fd};
        fd = -1;
        if ((error = POLICY_CALL("launch policy close", sys_close(p, &cl, &result)))) goto done;
    }
    if ((error = copyout(tmp_path, scratch, strlen(tmp_path) + 1)) ||
        (error = copyout(path, scratch + 0x100, strlen(path) + 1))) {
        goto done;
    }
    struct rename_args rn = {.from = scratch, .to = scratch + 0x100};
    if ((error = POLICY_CALL("launch policy rename", rename(p, &rn, &result)))) goto done;
    tmp_created = 0;
done:
    if (fd >= 0) {
        struct close_args cl = {.fd = fd};
        int e = POLICY_CALL("launch policy close", sys_close(p, &cl, &result));
        if (!error) error = e;
    }
    if (error && tmp_created) {
        if (copyout(tmp_path, scratch, strlen(tmp_path) + 1) == 0) {
            struct unlink_args rm = {.path = scratch};
            (void)unlink(p, &rm, &result);
        }
    }
    if (existing) kfree_data(existing, existing_alloc);
    kfree_data(policy, kPolicyBufCap);
    if (!error) {
        const char *marker = "/private/var/db/com.apple.xpc.launchd/disabled.migrated";
        error = copyout(marker, scratch, strlen(marker) + 1);
        if (!error) {
            struct open_args mark = {.path = scratch, .flags = O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW, .mode = 0644};
            error = POLICY_CALL("launch policy marker open", open(p, &mark, &result));
            if (!error) {
                struct close_args cl = {.fd = result};
                error = POLICY_CALL("launch policy close", sys_close(p, &cl, &result));
            } else if (error == EEXIST) {
                error = 0;
            }
        }
    }
    sheng_watchdog_policy_status = error;
    printf("fuxi launch policy: %d (disable-watchdogd=%d lite=%d modem=%d preserved=%u skipped=%d vm_dir=%d vm_compressor=%u freeze=%d)\n",
        error, enabled, lite, modem, preserved, skipped_write, vm_dir_error,
        (&vm_compressor_mode) ? vm_compressor_mode : 0u,
        (&memorystatus_freeze_enabled) ? memorystatus_freeze_enabled : -1);
    return error;
}
