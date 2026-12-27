// SPDX-License-Identifier: MIT
// Xiaomi 13 (fuxi) iOS 27 live console diagnostic log streamer.
//
// The unified log is not persisted on this port, so its history cannot be read; the live stream can (what `log stream` uses:
// LoggingSupport's os_activity_stream). This daemon follows it and keeps the messages of the processes behind Apple's online
// services (App Store, accounts, FairPlay, activation, push, attestation, weather, location, trust), and prints them:
//   - to stdout, which the launchd job hands to /dev/console: the serial capture carries only critical/error/fault "FXLOG"
//     lines (rate limited, no disk writes, INFO/DEBUG omitted to keep boot overhead minimal).
// Optional: /private/var/ngpu/etc/logdump/processes.txt, one process name (or path part) per line, replaces the built-in list.
#import <Foundation/Foundation.h>
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <notify.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <unistd.h>
#include <time.h>

// The public ActivityStreamAPI.h entry, with the extra word the iOS 17 port found after proc_id; which of the two layouts this
// system uses is decided per entry from where the image path pointer is (see imagePath).
typedef struct fx_stream_entry {
    uint32_t type;
    int32_t pid;
    uint64_t proc_id;
    uint64_t word16;
    uint64_t word24;
    uint64_t word32;
    uint64_t word40;
    uint64_t word48;
    uint64_t word56;
    uint8_t rest[];
} fx_stream_entry;
typedef bool (^fx_stream_block)(fx_stream_entry *entry, int error);

static const char *const kDefaultProcesses[] = {
    "audiomxd", "VirtualAudio", "mediaserverd",
    "hapticd", "mediaplaybackd", "AudioConverterService", "voicememod",
    "cameracaptured", "Camera", "Photos", "MobileSlideShow", "assetsd", "Files", "Weather", "weatherd", "backboardd", "SpringBoard",
    "AppStore", "appstored", "itunesstored", "jetpackassetd",
    "Music", "amsengagementd", "storekitd", "itunescloudd",
    "Journal", "Podcasts", "MobileStore", "Freeform", "Translate", "translationd", "mobileassetd",
    "Setup", "budd", "mobileactivationd", "purplebuddy",
    "akd", "Preferences", "accountsd", "appleaccountd", "familycircled", "Family", "cdpd",
    "amsaccountsd", "adid", "absd", "unixnu-anisetted", "unixnu-sapd", "fuxi-cellular", "CommCenter", "abm-helper", "installd", "fairplayd.H2",
    "locationd", "Measure", "GeneralMapsWidget", "Maps",
    "wifid", "wifip2pd", "rapportd", "PerfPowerServices", "powerd", "bluetoothd", "sharingd",
    "NativeAdrenoMetal",
};
static char gProcesses[96][48];
static unsigned gProcessCount;

static void loadProcesses(void)
{
    FILE *f = fopen("/private/var/ngpu/etc/logdump/processes.txt", "r");
    char line[64];
    while (f && fgets(line, sizeof line, f) && gProcessCount < 96) {
        line[strcspn(line, "\r\n#")] = 0;
        if (line[0]) strlcpy(gProcesses[gProcessCount++], line, sizeof gProcesses[0]);
    }
    if (f) fclose(f);
    if (gProcessCount) return;
    for (unsigned i = 0; i < sizeof kDefaultProcesses / sizeof kDefaultProcesses[0] && i < 96; ++i)
        strlcpy(gProcesses[gProcessCount++], kDefaultProcesses[i], sizeof gProcesses[0]);
}

static bool plausible(uint64_t p)
{
    return p >= 0x100000000ULL && p < 0x1000000000ULL;   // strings need not be aligned (round 19 kept nothing)
}

// The image path: at word40 in the layout with the extra word, else at word32. A pointer counts when it is plausible and
// points at "/". *messageOffset gets where the log message starts.
static const char *imagePath(const fx_stream_entry *e, size_t *messageOffset)
{
    // fuxi round 22: the iOS 27 entry is packed on 4 bytes (round 21 raw dump): pointers at 20 and 28. The message is taken
    // to follow the path pointer by 24 bytes, as in the older layouts (path +24 = message).
    static const size_t at[] = {28, 20, 40, 32};
    for (unsigned k = 0; k < 4; ++k) {
        uint64_t p;
        memcpy(&p, (const uint8_t *)e + at[k], 8);
        if (plausible(p) && *(const char *)(uintptr_t)p == '/') {*messageOffset = at[k] + 24; return (const char *)(uintptr_t)p;}
    }
    return NULL;
}

static bool wanted(const char *path)
{
    const char *name = strrchr(path, '/');
    name = name ? name + 1 : path;
    for (unsigned i = 0; i < gProcessCount; ++i) {
        if (!strcmp(name, gProcesses[i])) return true;
        if (strchr(gProcesses[i], '/') && strstr(path, gProcesses[i])) return true;
    }
    return false;
}

static bool noisy(const char *text)
{
    static const char *const skip[] = {
        "MediaSafetyNet", "runningboardd", "Decoded RBSProcessHandle",
        "Received state update", "Update skipped", "Hit the server",
        "CFPrefsManagedSource", "Update delivered for", "Country code",
        "country code", "Ping timer fired", "IOPowerSources",
        "com.apple.iokit.powerdxpc", "Monitoring process with pid",
        "Updating configuration of monitor", "Successfully synced configuration",
        "VirtualAudio_PlugIn.mm:5943", "VirtualAudio_PlugIn.mm:6300", "VirtualAudio_PlugIn.mm:6303",
        "Checking whether the alternate", "Alternate device specification",
        "Creating alternate vad specification",
        "HALS_IOStreamDSP.cpp:756", "HALS_IOStreamDSP.cpp:642",
        "BindingEvaluator::CreateWithBundleInfo", "Truncating a list of bindings",
        "Successfully built alternate concrete route", "Alt VAD type", "Attempt ActivateFor",
        "Using cached colistening", "Applying PolicyMute",
        "nw_", "CFPrefs", "CloudKit", "APSConnection", "CKErrorDomain",
        "Transaction created", "Transaction released", "rtaid::Manager",
        "MXAccessor.mm", "AudioSessionServerImpCommon.mm", "CMSMDebugUtility",
        "Evaluating dispatch of UIEvent", "Sending UIEvent", "CADisplayLink",
        "Reloading input views", "FigPlayMonitor", "MX_SystemStatus",
        "MX_RunningBoardServices", "DetectorNode.cpp", "Detector.cpp",
        "SpatializationManager", "SessionCore_NotificationHandlers",
        "AVAudioSessionCallbackDispatcher", "SessionMap.mm",
        "AVAudioSessionCachingUtils", "Recording audio file exists",
        "AudioSessionClock", "audioSessionClock_GetAnchorTime",
        "Sampling value:", "Flush manager", "personaAttributesForPersonaType",
        "Current reporterIDs", "Destroying reporter", "Stopping reporter",
        "Sending message. { reporterID=",
        "discoveryManager_updateDiscoveryModeForType", "figXPCConnection_validateReplyType",
        "com.apple.coremedia.endpointmanager.xpc", "exceeded 60 renewals per 60.0 minutes",
        "CILoadBinaryArchive Failed loading", "loadArchiveWithURL:",
    };
    for (unsigned i = 0; i < sizeof skip / sizeof skip[0]; ++i) if (strstr(text, skip[i])) return true;
    return false;
}

static bool urgent(const char *text)
{
    static const char *const words[] = {
        "rror", "ail", "fault", "ault", "denied", "Denied", "nvalid", "nable to", "annot",
        "imeout", "imed out", "rejected", "not allowed", "unsupported", "nsupported",
        "EXCEPTION", "Exception", "Terminating", "unrecognized", "ASSERTION", "PRECONDITION", "CAException", "ExceptionBarrier",
        "Could not", "Unknown product", "Initial route", "SubPort", "ssrc",
        "NativeIOA2", "19.2MHz", "AHSFirmwareReadyNotifier",
        "AQMEIO", "AudioQueue", "-66681", "StartIO", "StartInput",
        "DigitalMic", "PlayAndRecord", "ClientEntry.mm:921", "SynthOutput.mm:725",
        "AppleH16CamIn", "BWFigCapture", "FigCapture",
        "[fuxi-metal-refuse]", "native-metal:", "protection", "GeneralMaps", "MKMapSnapshot", "VectorKit",
        "Activation", "activation", "Buddy", "buddy", "Setup", "Passcode", "passcode", "Biometric", "Pearl", "Keybag",
        "AppleAuthStore", "AARequest", "AAResponse", "AAAbsintheSigner", "AKURLSessHdrs", "AKSessionHeaders",
        "AKAnisette", "AIASSession", "WireReq", "unixnu-anisetted", "unixnu-sapd", "fuxi-cellular", "anisette", "AuthKit", "AppleAccount", "GrandSlam",
        "AKAuthentication", "authkit", "fairplay",
        "PencilKit", "InstalledApps", "SettingsHost", "AppSystemSettings",
        "AMSBag", "AMSError", "Journaling", "Moments", "Freeform", "Podcasts", "MobileStore", "Translate",
        "AppStore", "appstored", "itunesstored", "jetpackassetd", "Music", "amsengagementd", "storekitd", "itunescloudd", "Weather", "weatherd", "kbsync", "Mescal", "FairPlay",
        "AutoJoin", "autojoin", "auto-join", "Auto-Join", "KnownNetwork", "WiFiAutoJoin", "FirstAutoJoin",
        "AppleSmartBattery", "BatteryHealth", "PLBatteryAgent", "AirPods",
        "awdl0", "AWDL", "AirDrop", "wifip2pd",
        "ABM", "Baseband", "BBUpdater", "Mav25", "bootstage", "pbl", "qmux",
    };
    for (unsigned i = 0; i < sizeof words / sizeof words[0]; ++i) if (strstr(text, words[i])) return true;
    return false;
}

static double now(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (double)t.tv_sec + t.tv_nsec / 1e9;
}

static void fxlog(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void fxlog(const char *fmt, ...)
{
    char buf[768];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    size_t len = (size_t)n;
    if (len >= sizeof(buf)) len = sizeof(buf) - 1;
    while (len > 0 && (buf[len - 1] == '\n' || buf[len - 1] == '\r')) buf[--len] = '\0';
    if (len == 0) return;
    /* Route through kernel printf (msgbuf + UART) so FXUFSLOG captures FXLOG lines;
     * fall back to /dev/console stdout if the sysctl is unavailable. */
    if (sysctlbyname("hw.unixnu_console_log", NULL, NULL, buf, len) != 0) {
        fputs(buf, stdout);
        fputc('\n', stdout);
    }
}

/* Ensure bluetoothd / audioaccessoryd / sharingd do not stay stuck in
 * BYSetupAssistantNeedsToRun()==true on persistent Data volumes seeded without
 * ForceNoBuddy / SetupVersion=27 / SetupLastExit. Runs once at boot before
 * exiting cleanly on normal (non-debug) boots so zero resident daemon remains. */
static int queryBuddyNeedsToRun(void)
{
    static int (*fn)(void);
    static bool resolved;
    if (!resolved) {
        resolved = true;
        void *h = dlopen("/System/Library/PrivateFrameworks/SetupAssistant.framework/SetupAssistant", RTLD_LAZY);
        if (h) *(void **)&fn = dlsym(h, "BYSetupAssistantNeedsToRun");
    }
    return fn ? (fn() ? 1 : 0) : -1;
}

static bool bootArgWantsSetup(const char *bootargs)
{
    return bootargs && (strstr(bootargs, "setup=1") != NULL || strstr(bootargs, "data-reset=2") != NULL);
}

static void syncPurpleBuddyPrefs(NSDate *exitDate)
{
    const CFStringRef domain = CFSTR("com.apple.purplebuddy");
    const CFStringRef users[2] = { CFSTR("mobile"), kCFPreferencesCurrentUser };
    for (int i = 0; i < 2; i++) {
        CFStringRef user = users[i];
        CFPreferencesSetValue(CFSTR("ForceNoBuddy"), kCFBooleanTrue, domain, user, kCFPreferencesAnyHost);
        CFPreferencesSetValue(CFSTR("SetupDone"), kCFBooleanTrue, domain, user, kCFPreferencesAnyHost);
        CFPreferencesSetValue(CFSTR("SetupFinishedAllSteps"), kCFBooleanTrue, domain, user, kCFPreferencesAnyHost);
        CFPreferencesSetValue(CFSTR("SetupVersion"), (__bridge CFNumberRef)@27, domain, user, kCFPreferencesAnyHost);
        CFPreferencesSetValue(CFSTR("UserChoseLanguage"), kCFBooleanTrue, domain, user, kCFPreferencesAnyHost);
        CFPreferencesSetValue(CFSTR("SetupLastExit"), (__bridge CFDateRef)exitDate, domain, user, kCFPreferencesAnyHost);
        CFPreferencesSetValue(CFSTR("daemonizeNeedsToRun"), kCFBooleanFalse, domain, user, kCFPreferencesAnyHost);
        CFPreferencesSetValue(CFSTR("SetupState"), NULL, domain, user, kCFPreferencesAnyHost);
        CFPreferencesSynchronize(domain, user, kCFPreferencesAnyHost);
    }
}

static void ensurePurpleBuddyComplete(const char *bootargs)
{
    if (bootArgWantsSetup(bootargs)) {
        fxlog("[fuxi-buddy] skipped (setup=1 boot-arg)");
        return;
    }
    const int before = queryBuddyNeedsToRun();
    NSString *mobilePath = @"/private/var/mobile/Library/Preferences/com.apple.purplebuddy.plist";
    NSMutableDictionary *d = [NSMutableDictionary dictionaryWithContentsOfFile:mobilePath];
    if (!d) d = [NSMutableDictionary dictionary];
    NSNumber *ver = d[@"SetupVersion"];
    BOOL badState = [d[@"SetupState"] isKindOfClass:[NSNumber class]];
    BOOL needsUpdate = (![d[@"ForceNoBuddy"] boolValue] || ![d[@"SetupDone"] boolValue] ||
                        ![d[@"SetupFinishedAllSteps"] boolValue] || !ver ||
                        [ver integerValue] < 27 || !d[@"SetupLastExit"] || badState);
    NSDate *exitDate = [d[@"SetupLastExit"] isKindOfClass:[NSDate class]] ? d[@"SetupLastExit"] : [NSDate date];
    if (needsUpdate || before == 1) {
        d[@"ForceNoBuddy"] = @YES;
        d[@"SetupDone"] = @YES;
        d[@"SetupFinishedAllSteps"] = @YES;
        d[@"SetupVersion"] = @27;
        d[@"UserChoseLanguage"] = @YES;
        d[@"SetupLastExit"] = exitDate;
        d[@"daemonizeNeedsToRun"] = @NO;
        if (badState) [d removeObjectForKey:@"SetupState"];
        NSData *bin = [NSPropertyListSerialization dataWithPropertyList:d
                                                                 format:NSPropertyListBinaryFormat_v1_0
                                                                options:0
                                                                  error:nil];
        if (bin) {
            if ([bin writeToFile:mobilePath atomically:YES]) {
                (void)chown([mobilePath fileSystemRepresentation], 501, 501);
                (void)chmod([mobilePath fileSystemRepresentation], 0644);
            }
            NSString *rootPath = @"/private/var/root/Library/Preferences/com.apple.purplebuddy.plist";
            if ([bin writeToFile:rootPath atomically:YES]) {
                (void)chmod([rootPath fileSystemRepresentation], 0644);
            }
        }
        syncPurpleBuddyPrefs(exitDate);
        notify_post("com.apple.purplebuddy.setupdone");
    }
    const int after = queryBuddyNeedsToRun();
    fxlog("[fuxi-buddy] ensure updated=%d needsToRun before=%d after=%d",
          needsUpdate || before == 1, before, after);
}

int main(void)
{
    @autoreleasepool {
        char bootargs[1024] = {0};
        size_t bootargs_len = sizeof(bootargs) - 1;
        const bool haveBootargs = (sysctlbyname("kern.bootargs", bootargs, &bootargs_len, NULL, 0) == 0);
        // One-shot PurpleBuddy completion sync runs once at boot even on non-debug builds,
        // then exits 0 immediately (KeepAlive: {SuccessfulExit: False} -> zero resident daemon).
        ensurePurpleBuddyComplete(haveBootargs ? bootargs : NULL);
        // Only run live console os_log streaming on usb_debug=true diagnostic builds.
        if (!haveBootargs || !strstr(bootargs, "qcom-usb-debug=1")) {
            return 0;
        }
        // fuxi round 19: launchd did not start the job with StandardOutPath /dev/console (no AMFI exec line in round 18);
        // the console is opened here instead.
        const int console = open("/dev/console", O_WRONLY | O_NOCTTY);
        if (console >= 0) {dup2(console, 1); dup2(console, 2); if (console > 2) close(console);}
        setvbuf(stdout, NULL, _IOLBF, 0);
        loadProcesses();
        void *ls = dlopen("/System/Library/PrivateFrameworks/LoggingSupport.framework/LoggingSupport", RTLD_NOW);
        void *(*forPid)(pid_t, uint32_t, fx_stream_block) = ls ? (void *(*)(pid_t, uint32_t, fx_stream_block))dlsym(ls, "os_activity_stream_for_pid") : NULL;
        void (*resume)(void *) = ls ? (void (*)(void *))dlsym(ls, "os_activity_stream_resume") : NULL;
        char *(*formatted)(void *) = ls ? (char *(*)(void *))dlsym(ls, "os_log_copy_formatted_message") : NULL;
        fxlog("FXLOG start: LoggingSupport %d stream %d resume %d format %d processes %u (default/error/fault only)",
              ls != NULL, forPid != NULL, resume != NULL, formatted != NULL, gProcessCount);
        if (!forPid || !resume || !formatted) {sleep(3600); return 1;}
        static double windowStart;
        static unsigned windowLines, dropped, seen, kept, printed;
        const double started = now();
        // flags=0: stream Default/Error/Fault ONLY (omit 0x100 OS_ACTIVITY_STREAM_INFO and 0x20 OS_ACTIVITY_STREAM_DEBUG,
        // which flooded diagnosticd + fuxi-logdump with ~500k messages and ~10.7 s CPU during boot).
        void *stream = forPid(-1, 0, ^bool(fx_stream_entry *entry, int error) {
            if (error || !entry) return true;
            if (entry->type != 0x400 && entry->type != 0x480) return true;
            size_t offset = 0;
            const char *path = imagePath(entry, &offset);
            if (!path) return true;
            ++seen;
            if (!wanted(path)) return true;
            const char *name = strrchr(path, '/');
            name = name ? name + 1 : path;
            char *text = formatted((uint8_t *)entry + offset);
            if (!text) return true;
            ++kept;
            const bool isSb = !strcmp(name, "SpringBoard");
            const bool sbAllowed = !isSb || strstr(text, "FuxiAutoLock") || strstr(text, "IdleTimer") || strstr(text, "AutoLock");
            const bool isWifi = !strcmp(name, "wifid");
            const bool wifiAllowed = !isWifi || strstr(text, "AutoJoin") || strstr(text, "autojoin") ||
                                     strstr(text, "auto-join") || strstr(text, "Auto-Join") ||
                                     strstr(text, "Known") || strstr(text, "Join") || strstr(text, "join") ||
                                     strstr(text, "Keychain") || strstr(text, "keychain") ||
                                     strstr(text, "Password") || strstr(text, "password") ||
                                     strstr(text, "Unlock") || strstr(text, "unlock") ||
                                     strstr(text, "Restrict") || strstr(text, "restrict") ||
                                     strstr(text, "{IP") || strstr(text, "Primary") || strstr(text, "routable") ||
                                     strstr(text, "fail") || strstr(text, "Fail") ||
                                     strstr(text, "error") || strstr(text, "Error");
            if (sbAllowed && wifiAllowed && !noisy(text) && (urgent(text) || isWifi)) {
                const double t = now();
                const double at = t - started;
                if (t - windowStart >= 1.0) {
                    if (dropped) fxlog("FXLOG %9.3f (%u critical lines throttled)", at, dropped);
                    windowStart = t; windowLines = 0; dropped = 0;
                }
                if (windowLines < 60u) {
                    ++windowLines;
                    ++printed;
                    if (strstr(text, "AWRemoteClient") || strstr(text, "FuxiAutoLock")) {
                        fxlog("FXLOG %9.3f %s[%d] %.640s", at, name, entry->pid, text);
                    } else {
                        fxlog("FXLOG %9.3f %s[%d] %.420s", at, name, entry->pid, text);
                    }
                } else ++dropped;
            }
            free(text);
            return true;
        });
        fxlog("FXLOG stream %s", stream ? "open" : "failed");
        if (!stream) {sleep(3600); return 1;}
        resume(stream);
        for (;;) {
            sleep(300);
            fxlog("FXLOG status: seen %u kept %u printed %u", seen, kept, printed);
        }
    }
}
