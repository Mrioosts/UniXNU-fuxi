// SPDX-License-Identifier: MIT
// Fuxi iOS 27 Apple ID / Activation / Keychain / AMS / Absinthe compatibility dylib.
// Injected into mobileactivationd, akd, accountsd, appleaccountd, appstored, itunesstored,
// amsaccountsd, Preferences, and AppStore via kernel FUXI_P_LCOMPAT (DYLD_INSERT_LIBRARIES).
#import <Foundation/Foundation.h>
#import <Security/Security.h>
#include <arpa/inet.h>
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#include <mach-o/dyld.h>
#include <objc/message.h>
#include <objc/runtime.h>
#include <os/lock.h>
#include <os/log.h>
#include <stdlib.h>
#include <string.h>

extern "C" CFTypeRef MGCopyAnswer(CFStringRef key);

enum : unsigned {
    kRoleNone       = 0,
    kRoleActivation = 1u << 0,
    kRoleKeychain   = 1u << 1,
    kRoleBagShim    = 1u << 2,
    kRoleFairPlayUA = 1u << 3,
    kRoleAbsinthe   = 1u << 4,
    kRoleAnisette   = 1u << 5,
    kRoleMescal     = 1u << 6,
};

static unsigned gRoles = kRoleNone;
static os_unfair_lock gLock = OS_UNFAIR_LOCK_INIT;
static os_log_t gLog = NULL;

static const char *kAbsintheRequestsJson =
    "[{\"criteria\":{\"path\":\"/buyProduct\",\"buyParams\":{\"addFunds\":\"true\"},"
    "\"host\":\"buy.itunes.apple.com\"},\"body\":true},"
    "{\"headers\":[\"X-Apple-I-Client-Time\"],"
    "\"criteria\":{\"regex\":\"^https://.*-?buy[.]itunes[.]apple[.]com.*/offers/device($|[?].*)\"},\"body\":true},"
    "{\"criteria\":{\"regex\":\"^(http|https)://.*-?buy[.]itunes[.]apple[.]com/commerce/adoption/eligibility.*\"},"
    "\"body\":true},"
    "{\"criteria\":{\"regex\":\"^(http|https)://.*-?buy[.]itunes[.]apple[.]com/WebObjects/MZFinance[.]woa/wa"
    "((/com[.]apple[.]jingle[.]app[.]finance[.]DirectAction)?)/adopt.*\"},\"body\":false,"
    "\"params\":[\"udid\",\"serial-no\"]},"
    "{\"criteria\":{\"regex\":\"^(http|https)://play[.]itunes[.]apple[.]com/WebObjects/MZPlay[.]woa/wa/"
    "eligibility/deviceAccountCheck.*\"},\"body\":true},"
    "{\"criteria\":{\"regex\":\"^(http|https)://musicstatus[.]itunes[.]apple[.]com/v1/eligibility/"
    "deviceAccountCheck.*\"},\"body\":true},"
    "{\"criteria\":{\"regex\":\"^(http|https)://mzstorekit(-sb)?[.]itunes[.]apple[.]com/inApps/v1/refund.*\"},"
    "\"body\":false,\"params\":[\"guid\"]},"
    "{\"criteria\":{\"path\":\"/v1/owl/signToken\",\"host\":\"news-client.apple.com\","
    "\"params\":[\"udid\",\"serial-no\"]},\"body\":true},"
    "{\"criteria\":{\"path\":\"/account/reengagement/token/evaluate\"},\"body\":true},"
    "{\"criteria\":{\"path\":\"/adAttribution/reengagement/token/evaluate\"},\"body\":true},"
    "{\"criteria\":{\"regex\":\"^(http|https)://amp-api[.]apps-marketplace[.]apple[.]com/report/2/xp_app_install\"},"
    "\"body\":true}]";

// ============================================================================
// 1. Activation (mobileactivationd)
// ============================================================================
static CFTypeRef fuxi_mg_copy_answer(CFStringRef key) {
    if ((gRoles & kRoleActivation) && key) {
        char name[64];
        if (CFStringGetCString(key, name, sizeof(name), kCFStringEncodingUTF8)) {
            int val = -1;
            if (!strcmp(name, "CertificateProductionStatus") || !strcmp(name, "EffectiveProductionStatusAp")) {
                val = 0;
            } else if (!strcmp(name, "CertificateSecurityMode") || !strcmp(name, "EffectiveSecurityModeSEP")) {
                val = 1;
            }
            if (val >= 0) {
                return CFNumberCreate(kCFAllocatorDefault, kCFNumberIntType, &val);
            }
        }
    }
    return MGCopyAnswer(key);
}

static BOOL fuxi_should_hactivate(id self, SEL _cmd) {
    (void)self;
    (void)_cmd;
    return YES;
}

// ============================================================================
// 2. Software Keychain Downgrade (akd, accountsd, appleaccountd, Preferences)
// ============================================================================
static CFDictionaryRef fuxi_downgrade_attrs(CFDictionaryRef attrs) {
    if (!attrs) return NULL;
    if (CFDictionaryGetValue(attrs, kSecAttrAccessControl) != NULL) {
        CFMutableDictionaryRef copy = CFDictionaryCreateMutableCopy(kCFAllocatorDefault, 0, attrs);
        if (!copy) return NULL;
        CFDictionaryRemoveValue(copy, kSecAttrAccessControl);
        CFDictionarySetValue(copy, kSecAttrAccessible, kSecAttrAccessibleAfterFirstUnlockThisDeviceOnly);
        return copy;
    }
    CFTypeRef acc = CFDictionaryGetValue(attrs, kSecAttrAccessible);
    if (acc && CFGetTypeID(acc) == CFStringGetTypeID() &&
        CFEqual(acc, kSecAttrAccessibleWhenPasscodeSetThisDeviceOnly)) {
        CFMutableDictionaryRef copy = CFDictionaryCreateMutableCopy(kCFAllocatorDefault, 0, attrs);
        if (!copy) return NULL;
        CFDictionarySetValue(copy, kSecAttrAccessible, kSecAttrAccessibleAfterFirstUnlockThisDeviceOnly);
        return copy;
    }
    return NULL;
}

static id fuxi_downgrade_dict(id dict) {
    if (![dict isKindOfClass:NSDictionary.class]) return dict;
    CFDictionaryRef fixed = fuxi_downgrade_attrs((__bridge CFDictionaryRef)dict);
    return fixed ? CFBridgingRelease(fixed) : dict;
}

static id fuxi_downgrade_acc(id acc) {
    if ([acc isKindOfClass:NSString.class] &&
        CFEqual((__bridge CFTypeRef)acc, kSecAttrAccessibleWhenPasscodeSetThisDeviceOnly)) {
        return (__bridge id)kSecAttrAccessibleAfterFirstUnlockThisDeviceOnly;
    }
    return acc;
}

static OSStatus fuxi_sec_item_add(CFDictionaryRef attributes, CFTypeRef *result) {
    if (gRoles & kRoleKeychain) {
        CFDictionaryRef fixed = fuxi_downgrade_attrs(attributes);
        if (fixed) {
            OSStatus st = SecItemAdd(fixed, result);
            CFRelease(fixed);
            return st;
        }
    }
    return SecItemAdd(attributes, result);
}

static OSStatus fuxi_sec_item_update(CFDictionaryRef query, CFDictionaryRef attributesToUpdate) {
    if (gRoles & kRoleKeychain) {
        CFDictionaryRef fixed = fuxi_downgrade_attrs(attributesToUpdate);
        if (fixed) {
            OSStatus st = SecItemUpdate(query, fixed);
            CFRelease(fixed);
            return st;
        }
    }
    return SecItemUpdate(query, attributesToUpdate);
}

__attribute__((used)) static const struct {
    const void *replacement;
    const void *original;
} gInterpose[] __attribute__((section("__DATA,__interpose"))) = {
    {(const void *)fuxi_mg_copy_answer, (const void *)MGCopyAnswer},
    {(const void *)fuxi_sec_item_add, (const void *)SecItemAdd},
    {(const void *)fuxi_sec_item_update, (const void *)SecItemUpdate},
};

static IMP gOrigAcdAdd, gOrigAcdUpdate, gOrigAcdMgrAdd, gOrigAcdMgrSet;
static BOOL gHookedAcdAdd, gHookedAcdUpdate, gHookedAcdMgrAdd, gHookedAcdMgrSet;

static void fuxi_acd_add(id self, SEL _cmd, id svc, id user, id grp, id pwd, id opts, NSError **err) {
    auto orig = (void (*)(id, SEL, id, id, id, id, id, NSError **))gOrigAcdAdd;
    orig(self, _cmd, svc, user, grp, pwd, fuxi_downgrade_dict(opts), err);
}

static void fuxi_acd_update(id self, SEL _cmd, id svc, id user, id grp, id vals, id opts, NSError **err) {
    auto orig = (void (*)(id, SEL, id, id, id, id, id, NSError **))gOrigAcdUpdate;
    orig(self, _cmd, svc, user, grp, fuxi_downgrade_dict(vals), fuxi_downgrade_dict(opts), err);
}

static void fuxi_acd_mgr_add(id self, SEL _cmd, id item, id svc, id user, id grp, id acc, BOOL sync, BOOL touchID, NSError **err) {
    (void)touchID;
    auto orig = (void (*)(id, SEL, id, id, id, id, id, BOOL, BOOL, NSError **))gOrigAcdMgrAdd;
    orig(self, _cmd, item, svc, user, grp, fuxi_downgrade_acc(acc), sync, NO, err);
}

static void fuxi_acd_mgr_set(id self, SEL _cmd, id item, id svc, id user, id grp, id acc, BOOL sync, BOOL touchID, id opts, NSError **err) {
    (void)touchID;
    auto orig = (void (*)(id, SEL, id, id, id, id, id, BOOL, BOOL, id, NSError **))gOrigAcdMgrSet;
    orig(self, _cmd, item, svc, user, grp, fuxi_downgrade_acc(acc), sync, NO, fuxi_downgrade_dict(opts), err);
}

// ============================================================================
// 3. AMS Bag Shim (absinthe-requests) + AMSUserAgent FairPlay bypass
// ============================================================================
static IMP gOrigBagArray, gOrigBagValue, gFrozenBagImp;
static Class gBagValueClass, gFailingBagValueClass;
static BOOL gHookedBagArray, gHookedBagValue, gHookedFpUA;

static NSArray *fuxi_absinthe_requests(void) {
    static NSArray *cached;
    static dispatch_once_t once;
    dispatch_once(&once, ^{
        NSData *d = [NSData dataWithBytesNoCopy:(void *)kAbsintheRequestsJson length:strlen(kAbsintheRequestsJson) freeWhenDone:NO];
        id p = [NSJSONSerialization JSONObjectWithData:d options:0 error:nil];
        if ([p isKindOfClass:NSArray.class]) cached = p;
    });
    return cached;
}

static id fuxi_frozen_bag_value(id key, NSUInteger valueType) {
    if (valueType != 0 || !gBagValueClass || !gFrozenBagImp) return nil;
    NSArray *reqs = fuxi_absinthe_requests();
    if (!reqs) return nil;
    auto fn = (id (*)(id, SEL, id, id, NSUInteger))gFrozenBagImp;
    return fn(gBagValueClass, sel_registerName("frozenBagValueWithKey:value:valueType:"), key, reqs, valueType);
}

static BOOL fuxi_bag_missing(id r) {
    return !r || (gFailingBagValueClass && [r isKindOfClass:gFailingBagValueClass]);
}

static id fuxi_bag_array_for_key(id self, SEL _cmd, id key) {
    auto orig = (id (*)(id, SEL, id))gOrigBagArray;
    id r = orig(self, _cmd, key);
    if ([key isKindOfClass:NSString.class] && [key isEqualToString:@"absinthe-requests"] && fuxi_bag_missing(r)) {
        id frozen = fuxi_frozen_bag_value(key, 0);
        if (frozen) return frozen;
    }
    return r;
}

static id fuxi_bag_value_for_key(id self, SEL _cmd, id key, NSUInteger valueType) {
    auto orig = (id (*)(id, SEL, id, NSUInteger))gOrigBagValue;
    id r = orig(self, _cmd, key, valueType);
    if (valueType == 0 && [key isKindOfClass:NSString.class] && [key isEqualToString:@"absinthe-requests"] && fuxi_bag_missing(r)) {
        id frozen = fuxi_frozen_bag_value(key, valueType);
        if (frozen) return frozen;
    }
    return r;
}

static id fuxi_fp_device_type(id self, SEL _cmd) {
    (void)self;
    (void)_cmd;
    return nil;
}

// ============================================================================
// 4. Unicorn CoreADI Client + AppleAccount Absinthe-free endpoint + UA alignment
// ============================================================================
static IMP gOrigAaSerial, gOrigAaResponseInit, gOrigAaUrlRequest, gOrigAaSigner;
static BOOL gHookedAaSigner, gHookedAaAddAbsinthe, gHookedAaSerial, gHookedAaResponse, gHookedAaUrlRequest;

static NSDictionary *fuxi_fetch_unicorn_anisette(void) {
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return nil;
    struct timeval tv = { 15, 0 };
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    struct sockaddr_in addr = {};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons(6969);
    if (connect(fd, (struct sockaddr *)&addr, sizeof(addr)) != 0) {
        int err = errno;
        close(fd);
        os_log(gLog, "FuxiAppleID: fpengine connect(127.0.0.1:6969) failed errno=%d", err);
        return nil;
    }
    const char *req = "GET /anisette HTTP/1.1\r\nHost: 127.0.0.1:6969\r\nConnection: close\r\n\r\n";
    send(fd, req, strlen(req), 0);
    NSMutableData *resp = [NSMutableData data];
    char buf[1024];
    ssize_t n;
    while ((n = recv(fd, buf, sizeof(buf), 0)) > 0) {
        [resp appendBytes:buf length:(NSUInteger)n];
    }
    close(fd);
    NSData *sep = [@"\r\n\r\n" dataUsingEncoding:NSUTF8StringEncoding];
    NSRange r = [resp rangeOfData:sep options:0 range:NSMakeRange(0, resp.length)];
    if (r.location == NSNotFound) return nil;
    NSData *body = [resp subdataWithRange:NSMakeRange(NSMaxRange(r), resp.length - NSMaxRange(r))];
    id obj = [NSJSONSerialization JSONObjectWithData:body options:0 error:nil];
    if ([obj isKindOfClass:NSDictionary.class] && [obj[@"ok"] boolValue]) {
        return (NSDictionary *)obj;
    }
    return nil;
}

static NSString *fuxi_iso_utc_now(void) {
    NSDateFormatter *df = [[NSDateFormatter alloc] init];
    df.locale = [NSLocale localeWithLocaleIdentifier:@"en_US_POSIX"];
    df.timeZone = [NSTimeZone timeZoneWithAbbreviation:@"UTC"];
    df.dateFormat = @"yyyy-MM-dd'T'HH:mm:ss'Z'";
    return [df stringFromDate:[NSDate date]];
}

static NSURLRequest *fuxi_aa_url_request(id self, SEL _cmd) {
    auto orig = (NSURLRequest *(*)(id, SEL))gOrigAaUrlRequest;
    NSURLRequest *req = orig(self, _cmd);
    if (!req || !req.URL) return req;
    NSString *urlStr = req.URL.absoluteString ?: @"";
    if ([urlStr containsString:@"icloud.com"] || [urlStr containsString:@"apple.com"]) {
        NSMutableURLRequest *mreq = [req isKindOfClass:NSMutableURLRequest.class]
            ? (NSMutableURLRequest *)req : [req mutableCopy];
        BOOL rewritten = NO;
        // Round 141: Do NOT rewrite /setup/signin/v2/login; test native absd + fairplayd.H2
        NSArray *hdrKeys = [mreq.allHTTPHeaderFields.allKeys sortedArrayUsingSelector:@selector(compare:)];
        NSString *bodyKeys = @"";
        if (mreq.HTTPBody.length > 0 && mreq.HTTPBody.length < 8192) {
            id plist = [NSPropertyListSerialization propertyListWithData:mreq.HTTPBody options:0 format:nil error:nil];
            if ([plist isKindOfClass:NSDictionary.class]) {
                NSArray *ks = [[(NSDictionary *)plist allKeys] sortedArrayUsingSelector:@selector(compare:)];
                bodyKeys = [ks componentsJoinedByString:@","];
            }
        }
        os_log(gLog, "FuxiAppleID: AARequest(native) method=%{public}@ bodyLen=%lu bodyKeys=%{public}@ url=%{public}@ hdrs=%{public}@",
               mreq.HTTPMethod ?: @"GET", (unsigned long)mreq.HTTPBody.length, bodyKeys,
               urlStr, [hdrKeys componentsJoinedByString:@","]);
        return mreq;
    }
    return req;
}

static bool fuxi_load_absinthe_relay(char *hostOut, size_t hostCap, uint16_t *portOut) {
    static const char *const kPaths[] = {
        "/private/var/db/fuxi-absinthe-relay.txt",
        "/private/var/ngpu/etc/absinthe-relay.txt",
    };
    for (size_t i = 0; i < sizeof(kPaths) / sizeof(kPaths[0]); ++i) {
        FILE *f = fopen(kPaths[i], "r");
        if (!f) continue;
        char line[128] = {0};
        const char *got = fgets(line, sizeof(line), f);
        fclose(f);
        if (!got) continue;
        line[strcspn(line, "\r\n \t#")] = 0;
        if (!line[0]) continue;
        uint16_t port = 16969;
        char *colon = strchr(line, ':');
        if (colon) {
            *colon = 0;
            unsigned long p = strtoul(colon + 1, NULL, 10);
            if (p > 0 && p <= 65535) port = (uint16_t)p;
        }
        if (!line[0]) continue;
        strlcpy(hostOut, line, hostCap);
        *portOut = port;
        return true;
    }
    return false;
}

static NSData *fuxi_relay_absinthe_sign(NSData *payload) {
    if (!payload) return nil;
    char host[64] = {0};
    uint16_t port = 16969;
    if (!fuxi_load_absinthe_relay(host, sizeof(host), &port)) {
        return nil;
    }
    struct sockaddr_in addr = {};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    if (inet_pton(AF_INET, host, &addr.sin_addr) != 1) {
        return nil;
    }
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return nil;
    int fl = fcntl(fd, F_GETFL, 0);
    if (fl >= 0) fcntl(fd, F_SETFL, fl | O_NONBLOCK);
    int crc = connect(fd, (struct sockaddr *)&addr, sizeof(addr));
    if (crc != 0) {
        if (errno != EINPROGRESS) {
            close(fd);
            return nil;
        }
        struct pollfd pfd = { fd, POLLOUT, 0 };
        int prc = poll(&pfd, 1, 3000);
        int soerr = 0;
        socklen_t solen = sizeof(soerr);
        if (prc <= 0 || getsockopt(fd, SOL_SOCKET, SO_ERROR, &soerr, &solen) != 0 || soerr != 0) {
            close(fd);
            return nil;
        }
    }
    if (fl >= 0) fcntl(fd, F_SETFL, fl);
    struct timeval tv = {8, 0};
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    char hdr[256];
    int hl = snprintf(hdr, sizeof(hdr),
                      "POST /absinthe-sign HTTP/1.1\r\nHost: %s:%u\r\nContent-Length: %lu\r\nConnection: close\r\n\r\n",
                      host, (unsigned)port, (unsigned long)payload.length);
    send(fd, hdr, (size_t)hl, 0);
    if (payload.length > 0) send(fd, payload.bytes, payload.length, 0);
    NSMutableData *resp = [NSMutableData data];
    char buf[2048];
    ssize_t n;
    while ((n = recv(fd, buf, sizeof(buf), 0)) > 0) {
        [resp appendBytes:buf length:(NSUInteger)n];
    }
    close(fd);
    NSData *sep = [@"\r\n\r\n" dataUsingEncoding:NSUTF8StringEncoding];
    NSRange r = [resp rangeOfData:sep options:0 range:NSMakeRange(0, resp.length)];
    if (r.location == NSNotFound) return nil;
    NSData *sig = [resp subdataWithRange:NSMakeRange(NSMaxRange(r), resp.length - NSMaxRange(r))];
    return sig.length > 0 ? sig : nil;
}

static void fuxi_aa_signer_sig_for_data(id self, SEL _cmd, NSData *data, void (^completion)(NSData *sig, NSError *err)) {
    (void)self;
    (void)_cmd;
    NSData *copy = [data copy];
    dispatch_async(dispatch_get_global_queue(QOS_CLASS_USER_INITIATED, 0), ^{
        NSData *sig = fuxi_relay_absinthe_sign(copy);
        os_log(gLog, "FuxiAppleID: AAAbsintheSigner RELAY signed %lu bytes -> sigLen=%lu",
               (unsigned long)copy.length, (unsigned long)sig.length);
        if (completion) completion(sig, nil);
    });
}

static void fuxi_req_add_absinthe_header(id self, SEL _cmd) {
    (void)self;
    (void)_cmd;
    os_log(gLog, "FuxiAppleID: skipped aa_addAbsintheHeader");
}

static id fuxi_aa_serial_number(id self, SEL _cmd) {
    auto orig = (id (*)(id, SEL))gOrigAaSerial;
    id s = orig(self, _cmd);
    if ([s isKindOfClass:NSString.class] && [(NSString *)s length] > 0) return s;
    return @"HPXHP9DMWR";
}

static id fuxi_aa_response_init(id self, SEL _cmd, NSHTTPURLResponse *httpResp, NSData *data, BOOL isPlist) {
    auto orig = (id (*)(id, SEL, NSHTTPURLResponse *, NSData *, BOOL))gOrigAaResponseInit;
    id r = orig(self, _cmd, httpResp, data, isPlist);
    if (httpResp) {
        NSString *urlStr = httpResp.URL.absoluteString ?: @"(nil)";
        long code = (long)httpResp.statusCode;
        NSString *preview = @"";
        if (data.length > 0 && data.length < 4096) {
            preview = [[NSString alloc] initWithData:data encoding:NSUTF8StringEncoding] ?: @"<binary>";
            preview = [[preview stringByReplacingOccurrencesOfString:@"\n" withString:@" "]
                       stringByReplacingOccurrencesOfString:@"\r" withString:@" "];
            if (preview.length > 480) preview = [preview substringToIndex:480];
        }
        NSString *reason = httpResp.allHeaderFields[@"x-apple-reason-code"]
            ?: httpResp.allHeaderFields[@"X-Apple-Reason-Code"] ?: @"";
        os_log(gLog, "FuxiAppleID: AAResponse status=%ld reason=%{public}@ url=%{public}@ len=%lu body=%{public}@",
               code, reason, urlStr, (unsigned long)data.length, preview);
    }
    return r;
}

// ============================================================================
// System-wide AuthKit Anisette (AKAnisetteProvisioningController + AKAppleIDSession)
// ============================================================================
static IMP gOrigAkAniErr, gOrigAkAniComp, gOrigAkAniReqErr, gOrigAkAniReqComp;
static IMP gOrigAkFetchErr, gOrigAkFetchComp, gOrigAkPrivFetchErr, gOrigAkPrivFetchComp;
static IMP gOrigAkNativeRinfo, gOrigAkNativeDsid, gOrigAkNativeBaa;
static IMP gOrigAkSessGenTask, gOrigAkSessGenReq;
static IMP gOrigNsDataTask, gOrigNsDataTaskComp, gOrigNsLocalDataTask, gOrigNsLocalDataTaskComp, gOrigAaDevProvAdd;
static BOOL gHookedAkAniErr, gHookedAkAniComp, gHookedAkAniReqErr, gHookedAkAniReqComp;
static BOOL gHookedAkFetchErr, gHookedAkFetchComp, gHookedAkPrivFetchErr, gHookedAkPrivFetchComp;
static BOOL gHookedAkNativeRinfo, gHookedAkNativeDsid, gHookedAkNativeBaa;
static BOOL gHookedAkSessGenTask, gHookedAkSessGenReq;
static BOOL gHookedNsDataTask, gHookedNsDataTaskComp, gHookedNsLocalDataTask, gHookedNsLocalDataTaskComp, gHookedAaDevProvAdd;

static IMP gOrigAkUrlSessHdrs, gOrigAkUrlSessReqOrHdrs, gOrigAkUrlSessReqOrHdrsComp;
static BOOL gHookedAkUrlSessHdrs, gHookedAkUrlSessReqOrHdrs, gHookedAkUrlSessReqOrHdrsComp;

static NSString *const kFuxiMdLuFallback = @"53B61E30966EFBBD6F15539294FF5FA753B61E30966EFBBD6F15539294FF5FA7";
static NSString *const kFuxiClientInfoFallback = @"<MacBookPro13,3> <Mac OS X;26.6;25F84> <com.apple.AuthKit/1 (com.apple.akd/1.0)>";

static void fuxi_strip_baa_keys(NSMutableDictionary *dict) {
    if (!dict) return;
    for (NSString *k in [dict.allKeys copy]) {
        if (![k isKindOfClass:NSString.class]) continue;
        NSString *lk = k.lowercaseString;
        if ([lk hasPrefix:@"x-apple-baa"] || [lk isEqualToString:@"x-apple-i-device-type"]) {
            [dict removeObjectForKey:k];
        }
    }
}

static void fuxi_set_ci_dict_value(NSMutableDictionary *dict, NSString *canonicalKey, id value) {
    if (!dict || !canonicalKey || !value) return;
    NSString *target = canonicalKey.lowercaseString;
    for (id k in [dict.allKeys copy]) {
        if ([k isKindOfClass:NSString.class] && [[(NSString *)k lowercaseString] isEqualToString:target] &&
            ![(NSString *)k isEqualToString:canonicalKey]) {
            [dict removeObjectForKey:k];
        }
    }
    dict[canonicalKey] = value;
}

static id fuxi_get_ci_dict_value(NSDictionary *dict, NSString *key) {
    if (!dict || !key) return nil;
    id exact = dict[key];
    if (exact) return exact;
    NSString *target = key.lowercaseString;
    for (id k in dict.allKeys) {
        if ([k isKindOfClass:NSString.class] && [[(NSString *)k lowercaseString] isEqualToString:target]) {
            return dict[k];
        }
    }
    return nil;
}

static void fuxi_patch_gsa_header_dict(NSMutableDictionary *m, NSDictionary *ani, BOOL isGsa) {
    if (!m) return;
    fuxi_strip_baa_keys(m);
    NSString *mdLu = ani[@"X-Apple-I-MD-LU"] ?: kFuxiMdLuFallback;
    NSString *clientInfo = ani[@"X-MMe-Client-Info"] ?: kFuxiClientInfoFallback;
    NSString *srlNo = ani[@"X-Apple-I-SRL-NO"] ?: @"0";
    if (ani) {
        if (ani[@"X-Apple-I-MD"]) fuxi_set_ci_dict_value(m, @"X-Apple-I-MD", ani[@"X-Apple-I-MD"]);
        if (ani[@"X-Apple-I-MD-M"]) fuxi_set_ci_dict_value(m, @"X-Apple-I-MD-M", ani[@"X-Apple-I-MD-M"]);
        if (ani[@"X-Apple-I-MD-RINFO"]) fuxi_set_ci_dict_value(m, @"X-Apple-I-MD-RINFO", ani[@"X-Apple-I-MD-RINFO"]);
        if (ani[@"X-Mme-Device-Id"]) fuxi_set_ci_dict_value(m, @"X-Mme-Device-Id", ani[@"X-Mme-Device-Id"]);
    }
    fuxi_set_ci_dict_value(m, @"X-Apple-I-MD-LU", mdLu);
    if (isGsa) {
        fuxi_set_ci_dict_value(m, @"X-Apple-I-SRL-NO", srlNo);
        fuxi_set_ci_dict_value(m, @"X-MMe-Client-Info", clientInfo);
    }
}

static void fuxi_sapd_log(NSString *msg);

static NSURLRequest *fuxi_apply_wire_headers(NSURLRequest *req) {
    if (!req || !req.URL) return req;
    NSString *host = req.URL.host.lowercaseString ?: @"";
    if ([host isEqualToString:@"127.0.0.1"] || [host isEqualToString:@"localhost"]) return req;

    if ((gRoles & kRoleMescal) && [host isEqualToString:@"auth.itunes.apple.com"] &&
        [req.URL.path isEqualToString:@"/auth/v1/native"]) {
        const char *prog = getprogname();
        if (prog && !strcmp(prog, "accountsd")) {
            NSURLComponents *comps = [NSURLComponents componentsWithURL:req.URL resolvingAgainstBaseURL:NO];
            if (comps) {
                comps.path = @"/auth/v1/native/fast";
                NSMutableURLRequest *rewritten = [req isKindOfClass:NSMutableURLRequest.class]
                    ? (NSMutableURLRequest *)req : [req mutableCopy];
                rewritten.URL = comps.URL;
                fuxi_sapd_log([NSString stringWithFormat:@"REWRITE[%s] /auth/v1/native -> /auth/v1/native/fast", prog]);
                req = rewritten;
            }
        }
    }

    NSString *urlStr = req.URL.absoluteString ?: @"";

    BOOL isGsa = [host hasSuffix:@"gsa.apple.com"] ||
                 [host hasSuffix:@"idmsa.apple.com"] ||
                 [host hasSuffix:@"appleid.apple.com"];
    BOOL isSetup = [urlStr containsString:@"/setup/signin/v2/login"] ||
                   [urlStr containsString:@"/setup/prefpane/"] ||
                   [urlStr containsString:@"/setup/iosbuddy/"] ||
                   [urlStr containsString:@"/setup/authenticate"] ||
                   [urlStr containsString:@"absinthe"];
    if (!isGsa && !isSetup) return req;

    NSMutableURLRequest *mreq = [req isKindOfClass:NSMutableURLRequest.class]
        ? (NSMutableURLRequest *)req : [req mutableCopy];

    int cpdPatched = 0;
    NSString *cpdKeysStr = @"";
    NSDictionary *ani = (gRoles & kRoleAnisette) ? fuxi_fetch_unicorn_anisette() : nil;
    if (ani) {
        NSString *md = ani[@"X-Apple-I-MD"];
        NSString *mdm = ani[@"X-Apple-I-MD-M"];
        NSString *rinfo = ani[@"X-Apple-I-MD-RINFO"];
        NSString *devId = ani[@"X-Mme-Device-Id"];
        NSString *mdLu = ani[@"X-Apple-I-MD-LU"] ?: kFuxiMdLuFallback;
        NSString *clientInfo = ani[@"X-MMe-Client-Info"] ?: kFuxiClientInfoFallback;
        NSString *srlNo = ani[@"X-Apple-I-SRL-NO"] ?: @"0";

        /* Strip BAA headers and force-align every Anisette-bound identity header (including
         * Mac OS X + com.apple.akd/1.0 X-MMe-Client-Info) to match the exact profile that
         * fuxi-fpengine provisioned with CoreADI (avoiding both WAF HTTP 503 on macOS;/Xcode
         * and GSA backend ec=-22410 on Android/iOS27 identity mismatch). */
        NSDictionary *existing = mreq.allHTTPHeaderFields ?: @{};
        for (NSString *k in existing.allKeys) {
            NSString *lk = k.lowercaseString;
            if ([lk hasPrefix:@"x-apple-baa"] || [lk isEqualToString:@"x-apple-i-device-type"]) {
                [mreq setValue:nil forHTTPHeaderField:k];
            }
        }
        if (md) [mreq setValue:md forHTTPHeaderField:@"X-Apple-I-MD"];
        if (mdm) [mreq setValue:mdm forHTTPHeaderField:@"X-Apple-I-MD-M"];
        if (rinfo) [mreq setValue:rinfo forHTTPHeaderField:@"X-Apple-I-MD-RINFO"];
        if (devId) [mreq setValue:devId forHTTPHeaderField:@"X-Mme-Device-Id"];
        [mreq setValue:mdLu forHTTPHeaderField:@"X-Apple-I-MD-LU"];
        if (isGsa) {
            [mreq setValue:srlNo forHTTPHeaderField:@"X-Apple-I-SRL-NO"];
            [mreq setValue:clientInfo forHTTPHeaderField:@"X-MMe-Client-Info"];
        }

        /* AppleIDAuthSupport SRP (gsa.apple.com/grandslam/GsService2) embeds a second copy of
         * the Anisette + device-ID fields inside the XML plist POST body under Request.cpd, and
         * akd can sit in APSTokenPopulate for 30 s before sending. Refresh Request.cpd in-place
         * right before transmit so both HTTP headers and SRP cpd carry the exact same fresh OTP
         * and provisioned X-Mme-Device-Id / X-Apple-I-MD-LU / X-MMe-Client-Info. */
        if (isGsa && mreq.HTTPBody.length > 0 && mreq.HTTPBody.length < 65536) {
            NSPropertyListFormat fmt = NSPropertyListXMLFormat_v1_0;
            id plist = [NSPropertyListSerialization propertyListWithData:mreq.HTTPBody
                                                                 options:NSPropertyListMutableContainersAndLeaves
                                                                  format:&fmt
                                                                   error:nil];
            if ([plist isKindOfClass:NSMutableDictionary.class]) {
                NSMutableDictionary *root = (NSMutableDictionary *)plist;
                id reqDict = root[@"Request"];
                if ([reqDict isKindOfClass:NSMutableDictionary.class]) {
                    id cpdObj = reqDict[@"cpd"];
                    if ([cpdObj isKindOfClass:NSMutableDictionary.class]) {
                        NSMutableDictionary *cpd = (NSMutableDictionary *)cpdObj;
                        fuxi_strip_baa_keys(cpd);
                        if (md) fuxi_set_ci_dict_value(cpd, @"X-Apple-I-MD", md);
                        if (mdm) fuxi_set_ci_dict_value(cpd, @"X-Apple-I-MD-M", mdm);
                        if (rinfo) {
                            id prevRinfo = fuxi_get_ci_dict_value(cpd, @"X-Apple-I-MD-RINFO");
                            id rinfoVal = [prevRinfo isKindOfClass:NSNumber.class]
                                ? @((unsigned long long)strtoull(rinfo.UTF8String, NULL, 10))
                                : (id)rinfo;
                            fuxi_set_ci_dict_value(cpd, @"X-Apple-I-MD-RINFO", rinfoVal);
                        }
                        if (devId) fuxi_set_ci_dict_value(cpd, @"X-Mme-Device-Id", devId);
                        fuxi_set_ci_dict_value(cpd, @"X-Apple-I-MD-LU", mdLu);
                        fuxi_set_ci_dict_value(cpd, @"X-Apple-I-SRL-NO", srlNo);
                        fuxi_set_ci_dict_value(cpd, @"X-Apple-I-Client-Time", fuxi_iso_utc_now());
                        if (fuxi_get_ci_dict_value(cpd, @"X-MMe-Client-Info") != nil) {
                            fuxi_set_ci_dict_value(cpd, @"X-MMe-Client-Info", clientInfo);
                        }
                        NSArray *cks = [cpd.allKeys sortedArrayUsingSelector:@selector(compare:)];
                        cpdKeysStr = [cks componentsJoinedByString:@","];
                        cpdPatched = 1;
                    }
                }
                if (cpdPatched) {
                    NSData *newBody = [NSPropertyListSerialization dataWithPropertyList:root
                                                                                 format:fmt
                                                                                options:0
                                                                                  error:nil];
                    if (newBody.length > 0) {
                        mreq.HTTPBody = newBody;
                        for (NSString *k in (mreq.allHTTPHeaderFields ?: @{}).allKeys) {
                            if ([k.lowercaseString isEqualToString:@"content-length"]) {
                                [mreq setValue:[NSString stringWithFormat:@"%lu", (unsigned long)newBody.length]
                                    forHTTPHeaderField:k];
                                break;
                            }
                        }
                    }
                }
            }
        }
    }

    NSDictionary *hdrs = mreq.allHTTPHeaderFields ?: @{};
    NSArray *hks = [hdrs.allKeys sortedArrayUsingSelector:@selector(compare:)];
    NSString *sig = hdrs[@"X-Apple-ActionSignature"];
    os_log(gLog, "FuxiAppleID: WireReq(%s) method=%{public}@ bodyLen=%lu cpd=%d mdLen=%lu mdmLen=%lu rinfo=%{public}@ dev=%{public}@ ct=%{public}@ sigLen=%lu ci=%{public}@ url=%{public}@ keys=%{public}@ cpdKeys=%{public}@",
           isGsa ? "gsa" : "setup",
           mreq.HTTPMethod ?: @"GET",
           (unsigned long)mreq.HTTPBody.length,
           cpdPatched,
           (unsigned long)[hdrs[@"X-Apple-I-MD"] length],
           (unsigned long)[hdrs[@"X-Apple-I-MD-M"] length],
           hdrs[@"X-Apple-I-MD-RINFO"] ?: @"",
           hdrs[@"X-Mme-Device-Id"] ?: @"",
           hdrs[@"X-Apple-I-Client-Time"] ?: @"",
           (unsigned long)sig.length,
           hdrs[@"X-MMe-Client-Info"] ?: @"",
           urlStr,
           [hks componentsJoinedByString:@","],
           cpdKeysStr);
    return mreq;
}

static NSURLSessionDataTask *fuxi_ns_data_task(id self, SEL _cmd, NSURLRequest *req) {
    NSURLRequest *patched = fuxi_apply_wire_headers(req);
    return ((NSURLSessionDataTask *(*)(id, SEL, NSURLRequest *))gOrigNsDataTask)(self, _cmd, patched);
}

static NSURLSessionDataTask *fuxi_ns_data_task_comp(id self, SEL _cmd, NSURLRequest *req,
                                                    void (^completion)(NSData *, NSURLResponse *, NSError *)) {
    NSURLRequest *patched = fuxi_apply_wire_headers(req);
    return ((NSURLSessionDataTask *(*)(id, SEL, NSURLRequest *, void (^)(NSData *, NSURLResponse *, NSError *)))gOrigNsDataTaskComp)(self, _cmd, patched, completion);
}

static NSURLSessionDataTask *fuxi_ns_local_data_task(id self, SEL _cmd, NSURLRequest *req) {
    NSURLRequest *patched = fuxi_apply_wire_headers(req);
    return ((NSURLSessionDataTask *(*)(id, SEL, NSURLRequest *))gOrigNsLocalDataTask)(self, _cmd, patched);
}

static NSURLSessionDataTask *fuxi_ns_local_data_task_comp(id self, SEL _cmd, NSURLRequest *req,
                                                          void (^completion)(NSData *, NSURLResponse *, NSError *)) {
    NSURLRequest *patched = fuxi_apply_wire_headers(req);
    return ((NSURLSessionDataTask *(*)(id, SEL, NSURLRequest *, void (^)(NSData *, NSURLResponse *, NSError *)))gOrigNsLocalDataTaskComp)(self, _cmd, patched, completion);
}

static void fuxi_aa_dev_prov_add(id self, SEL _cmd, NSMutableURLRequest *req, BOOL sendEmpty) {
    (void)self;
    (void)_cmd;
    (void)sendEmpty;
    NSDictionary *ani = fuxi_fetch_unicorn_anisette();
    if (ani && req) {
        if (ani[@"X-Apple-I-MD"]) [req setValue:ani[@"X-Apple-I-MD"] forHTTPHeaderField:@"X-Apple-I-MD"];
        if (ani[@"X-Apple-I-MD-M"]) [req setValue:ani[@"X-Apple-I-MD-M"] forHTTPHeaderField:@"X-Apple-I-MD-M"];
        if (ani[@"X-Apple-I-MD-RINFO"]) [req setValue:ani[@"X-Apple-I-MD-RINFO"] forHTTPHeaderField:@"X-Apple-I-MD-RINFO"];
        if (ani[@"X-Mme-Device-Id"]) [req setValue:ani[@"X-Mme-Device-Id"] forHTTPHeaderField:@"X-Mme-Device-Id"];
        [req setValue:(ani[@"X-Apple-I-MD-LU"] ?: kFuxiMdLuFallback)
            forHTTPHeaderField:@"X-Apple-I-MD-LU"];
        os_log(gLog, "FuxiAppleID: AADeviceProvisioningSession injected Unicorn ADI");
        return;
    }
    ((void (*)(id, SEL, NSMutableURLRequest *, BOOL))gOrigAaDevProvAdd)(self, _cmd, req, sendEmpty);
}

static id fuxi_make_ak_anisette_data(NSDictionary **outDict) {
    NSDictionary *ani = fuxi_fetch_unicorn_anisette();
    if (outDict) *outDict = ani;
    if (!ani) return nil;
    Class cls = objc_getClass("AKAnisetteData");
    if (!cls) return nil;
    id obj = [[cls alloc] init];
    if (!obj) return nil;
    NSString *mid = ani[@"X-Apple-I-MD-M"];
    NSString *otp = ani[@"X-Apple-I-MD"];
    NSString *rinfoStr = ani[@"X-Apple-I-MD-RINFO"] ?: @"17106176";
    unsigned long long rinfo = strtoull(rinfoStr.UTF8String, NULL, 10);
    if (mid) ((void (*)(id, SEL, id))objc_msgSend)(obj, sel_registerName("setMachineID:"), mid);
    if (otp) ((void (*)(id, SEL, id))objc_msgSend)(obj, sel_registerName("setOneTimePassword:"), otp);
    ((void (*)(id, SEL, unsigned long long))objc_msgSend)(obj, sel_registerName("setRoutingInfo:"), rinfo);
    return obj;
}

static id fuxi_ak_native_rinfo(id self, SEL _cmd, NSError **err) {
    id d = fuxi_make_ak_anisette_data(NULL);
    if (d) {
        if (err) *err = nil;
        os_log(gLog, "FuxiAppleID: AKNativeAnisetteService(rinfo) -> Unicorn OK");
        return d;
    }
    return ((id (*)(id, SEL, NSError **))gOrigAkNativeRinfo)(self, _cmd, err);
}

static id fuxi_ak_native_dsid(id self, SEL _cmd, uint64_t dsid, NSError **err) {
    id d = fuxi_make_ak_anisette_data(NULL);
    if (d) {
        if (err) *err = nil;
        os_log(gLog, "FuxiAppleID: AKNativeAnisetteService(dsid=%llu) -> Unicorn OK", (unsigned long long)dsid);
        return d;
    }
    return ((id (*)(id, SEL, uint64_t, NSError **))gOrigAkNativeDsid)(self, _cmd, dsid, err);
}

static void fuxi_ak_native_should_baa(id self, SEL _cmd, void (^completion)(BOOL)) {
    (void)self;
    (void)_cmd;
    os_log(gLog, "FuxiAppleID: AKNativeAnisetteService(_shouldAddBAAV1Headers) -> NO");
    if (completion) completion(NO);
}

static id fuxi_ak_ani_err(id self, SEL _cmd, NSError **err) {
    id d = fuxi_make_ak_anisette_data(NULL);
    if (d) {
        if (err) *err = nil;
        os_log(gLog, "FuxiAppleID: AKAnisette(sync) -> Unicorn OK");
        return d;
    }
    return ((id (*)(id, SEL, NSError **))gOrigAkAniErr)(self, _cmd, err);
}

static void fuxi_ak_ani_comp(id self, SEL _cmd, void (^completion)(id, NSError *)) {
    id d = fuxi_make_ak_anisette_data(NULL);
    if (d) {
        os_log(gLog, "FuxiAppleID: AKAnisette(async) -> Unicorn OK");
        if (completion) completion(d, nil);
        return;
    }
    ((void (*)(id, SEL, void (^)(id, NSError *)))gOrigAkAniComp)(self, _cmd, completion);
}

static id fuxi_ak_ani_req_err(id self, SEL _cmd, NSURLRequest *req, NSError **err) {
    id d = fuxi_make_ak_anisette_data(NULL);
    if (d) {
        if (err) *err = nil;
        os_log(gLog, "FuxiAppleID: AKAnisette(req-sync) url=%{public}@ -> Unicorn OK", req.URL.absoluteString ?: @"");
        return d;
    }
    return ((id (*)(id, SEL, NSURLRequest *, NSError **))gOrigAkAniReqErr)(self, _cmd, req, err);
}

static void fuxi_ak_ani_req_comp(id self, SEL _cmd, NSURLRequest *req, void (^completion)(id, NSError *)) {
    id d = fuxi_make_ak_anisette_data(NULL);
    if (d) {
        os_log(gLog, "FuxiAppleID: AKAnisette(req-async) url=%{public}@ -> Unicorn OK", req.URL.absoluteString ?: @"");
        if (completion) completion(d, nil);
        return;
    }
    ((void (*)(id, SEL, NSURLRequest *, void (^)(id, NSError *)))gOrigAkAniReqComp)(self, _cmd, req, completion);
}

static id fuxi_ak_fetch_err(id self, SEL _cmd, BOOL prov, NSError **err) {
    id d = fuxi_make_ak_anisette_data(NULL);
    if (d) {
        if (err) *err = nil;
        os_log(gLog, "FuxiAppleID: AKAnisette(fetch-sync) -> Unicorn OK");
        return d;
    }
    return ((id (*)(id, SEL, BOOL, NSError **))gOrigAkFetchErr)(self, _cmd, prov, err);
}

static void fuxi_ak_fetch_comp(id self, SEL _cmd, BOOL prov, void (^completion)(id, NSError *)) {
    id d = fuxi_make_ak_anisette_data(NULL);
    if (d) {
        os_log(gLog, "FuxiAppleID: AKAnisette(fetch-async) -> Unicorn OK");
        if (completion) completion(d, nil);
        return;
    }
    ((void (*)(id, SEL, BOOL, void (^)(id, NSError *)))gOrigAkFetchComp)(self, _cmd, prov, completion);
}

static id fuxi_ak_priv_fetch_err(id self, SEL _cmd, BOOL prov, NSError **err) {
    id d = fuxi_make_ak_anisette_data(NULL);
    if (d) {
        if (err) *err = nil;
        os_log(gLog, "FuxiAppleID: AKAnisette(_fetch-sync) -> Unicorn OK");
        return d;
    }
    return ((id (*)(id, SEL, BOOL, NSError **))gOrigAkPrivFetchErr)(self, _cmd, prov, err);
}

static void fuxi_ak_priv_fetch_comp(id self, SEL _cmd, BOOL prov, void (^completion)(id, NSError *)) {
    id d = fuxi_make_ak_anisette_data(NULL);
    if (d) {
        os_log(gLog, "FuxiAppleID: AKAnisette(_fetch-async) -> Unicorn OK");
        if (completion) completion(d, nil);
        return;
    }
    ((void (*)(id, SEL, BOOL, void (^)(id, NSError *)))gOrigAkPrivFetchComp)(self, _cmd, prov, completion);
}

static NSDictionary *fuxi_patch_ak_headers(NSDictionary *origHdrs, NSURL *url) {
    NSMutableDictionary *m = origHdrs ? [origHdrs mutableCopy] : [NSMutableDictionary dictionary];
    NSDictionary *ani = fuxi_fetch_unicorn_anisette();
    int used = 0;
    if (ani) {
        if (ani[@"X-Apple-I-MD"]) m[@"X-Apple-I-MD"] = ani[@"X-Apple-I-MD"];
        if (ani[@"X-Apple-I-MD-M"]) m[@"X-Apple-I-MD-M"] = ani[@"X-Apple-I-MD-M"];
        if (ani[@"X-Apple-I-MD-RINFO"]) m[@"X-Apple-I-MD-RINFO"] = ani[@"X-Apple-I-MD-RINFO"];
        if (ani[@"X-Mme-Device-Id"]) m[@"X-Mme-Device-Id"] = ani[@"X-Mme-Device-Id"];
        used = 1;
    }
    NSString *urlStr = url.absoluteString ?: @"";
    if ([urlStr containsString:@"/setup/prefpane/"] || [urlStr containsString:@"/setup/signin/"]) {
        m[@"X-MMe-Client-Info"] = ani[@"X-MMe-Client-Info"] ?: kFuxiClientInfoFallback;
    }
    NSArray *ks = [m.allKeys sortedArrayUsingSelector:@selector(compare:)];
    NSString *md = m[@"X-Apple-I-MD"];
    NSString *mdm = m[@"X-Apple-I-MD-M"];
    os_log(gLog, "FuxiAppleID: AKSessionHeaders adi=%d mdLen=%lu mdmLen=%lu rinfo=%{public}@ url=%{public}@ keys=%{public}@",
           used, (unsigned long)md.length, (unsigned long)mdm.length,
           m[@"X-Apple-I-MD-RINFO"] ?: @"", urlStr, [ks componentsJoinedByString:@","]);
    return m;
}

static void fuxi_ak_sess_gen_task(id self, SEL _cmd, NSURLSessionTask *task, void (^completion)(NSDictionary *, NSError *)) {
    NSURL *url = task.currentRequest.URL ?: task.originalRequest.URL;
    void (^wrapped)(NSDictionary *, NSError *) = ^(NSDictionary *hdrs, NSError *err) {
        NSDictionary *patched = fuxi_patch_ak_headers(hdrs, url);
        if (completion) completion(patched, err);
    };
    ((void (*)(id, SEL, NSURLSessionTask *, void (^)(NSDictionary *, NSError *)))gOrigAkSessGenTask)(self, _cmd, task, wrapped);
}

static NSDictionary *fuxi_ak_sess_gen_req(id self, SEL _cmd, NSURLRequest *req, NSError **err) {
    NSDictionary *hdrs = ((NSDictionary *(*)(id, SEL, NSURLRequest *, NSError **))gOrigAkSessGenReq)(self, _cmd, req, err);
    return fuxi_patch_ak_headers(hdrs, req.URL);
}

static void fuxi_ak_urlsess_hdrs(id self, SEL _cmd, NSURLSession *sess, NSURLSessionTask *task,
                                 NSURLResponse *resp, void (^completion)(BOOL, NSDictionary *)) {
    NSURL *url = task.currentRequest.URL ?: task.originalRequest.URL;
    NSString *host = url.host.lowercaseString ?: @"";
    BOOL isGsa = [host hasSuffix:@"gsa.apple.com"] ||
                 [host hasSuffix:@"idmsa.apple.com"] ||
                 [host hasSuffix:@"appleid.apple.com"];
    void (^wrapped)(BOOL, NSDictionary *) = ^(BOOL ok, NSDictionary *hdrs) {
        NSMutableDictionary *m = hdrs ? [hdrs mutableCopy] : [NSMutableDictionary dictionary];
        NSString *baaErr = m[@"x-apple-baa-error"] ?: m[@"X-Apple-BAA-Error"] ?: @"";
        NSDictionary *ani = fuxi_fetch_unicorn_anisette();
        fuxi_patch_gsa_header_dict(m, ani, isGsa);
        NSArray *ks = [m.allKeys sortedArrayUsingSelector:@selector(compare:)];
        NSString *md = m[@"X-Apple-I-MD"];
        NSString *mdm = m[@"X-Apple-I-MD-M"];
        os_log(gLog, "FuxiAppleID: AKURLSessHdrs(clean) ok=%d strippedBaaErr=%{public}@ mdLen=%lu mdmLen=%lu rinfo=%{public}@ dev=%{public}@ url=%{public}@ keys=%{public}@",
               ok ? 1 : 0, baaErr, (unsigned long)md.length, (unsigned long)mdm.length,
               m[@"X-Apple-I-MD-RINFO"] ?: @"", m[@"X-Mme-Device-Id"] ?: @"",
               url.absoluteString ?: @"", [ks componentsJoinedByString:@","]);
        if (completion) completion(ok, m);
    };
    ((void (*)(id, SEL, NSURLSession *, NSURLSessionTask *, NSURLResponse *, void (^)(BOOL, NSDictionary *)))gOrigAkUrlSessHdrs)(
        self, _cmd, sess, task, resp, wrapped);
}

/* iOS 27 CFNetwork prefers -[AKAppleIDSession URLSession:task:getAppleIDRequestOrHeadersForResponse:completionHandler:]
 * (and completion:) over the legacy getAppleIDHeadersForResponse:completionHandler:, passing
 * (BOOL continueLoad, NSDictionary *headers, NSURLRequest *newRequest). Without hooking this,
 * akd's authenticator runs AFTER dataTaskWithRequest: and overwrites X-Mme-Device-Id /
 * X-Apple-I-MD-LU / X-Apple-I-SRL-NO back to iOS's non-provisioned values, causing ec=-22410. */
static void fuxi_ak_urlsess_req_or_hdrs_common(id self, SEL _cmd, IMP origImp, NSURLSession *sess,
                                               NSURLSessionTask *task, NSURLResponse *resp,
                                               void (^completion)(BOOL, id, id)) {
    NSURL *url = task.currentRequest.URL ?: task.originalRequest.URL;
    NSString *host = url.host.lowercaseString ?: @"";
    BOOL isGsa = [host hasSuffix:@"gsa.apple.com"] ||
                 [host hasSuffix:@"idmsa.apple.com"] ||
                 [host hasSuffix:@"appleid.apple.com"];
    void (^wrapped)(BOOL, id, id) = ^(BOOL ok, id arg1, id arg2) {
        id out1 = arg1;
        id out2 = arg2;
        NSDictionary *ani = ok ? fuxi_fetch_unicorn_anisette() : nil;
        if (ok) {
            if ([arg1 isKindOfClass:NSDictionary.class]) {
                NSMutableDictionary *m = [(NSDictionary *)arg1 mutableCopy];
                fuxi_patch_gsa_header_dict(m, ani, isGsa);
                out1 = m;
            } else if ([arg1 isKindOfClass:NSURLRequest.class]) {
                out1 = fuxi_apply_wire_headers((NSURLRequest *)arg1);
            }
            if ([arg2 isKindOfClass:NSDictionary.class]) {
                NSMutableDictionary *m = [(NSDictionary *)arg2 mutableCopy];
                fuxi_patch_gsa_header_dict(m, ani, isGsa);
                out2 = m;
            } else if ([arg2 isKindOfClass:NSURLRequest.class]) {
                out2 = fuxi_apply_wire_headers((NSURLRequest *)arg2);
            }
            NSDictionary *logDict = [out1 isKindOfClass:NSDictionary.class] ? (NSDictionary *)out1
                : ([out2 isKindOfClass:NSDictionary.class] ? (NSDictionary *)out2 : nil);
            NSArray *lks = logDict ? [logDict.allKeys sortedArrayUsingSelector:@selector(compare:)] : @[];
            os_log(gLog, "FuxiAppleID: AKURLSessReqOrHdrs(clean) ok=%d hdrs=%d req=%d mdLen=%lu mdmLen=%lu rinfo=%{public}@ dev=%{public}@ ci=%{public}@ url=%{public}@ keys=%{public}@",
                   ok ? 1 : 0,
                   logDict != nil ? 1 : 0,
                   ([out1 isKindOfClass:NSURLRequest.class] || [out2 isKindOfClass:NSURLRequest.class]) ? 1 : 0,
                   (unsigned long)[logDict[@"X-Apple-I-MD"] length],
                   (unsigned long)[logDict[@"X-Apple-I-MD-M"] length],
                   logDict[@"X-Apple-I-MD-RINFO"] ?: @"",
                   logDict[@"X-Mme-Device-Id"] ?: @"",
                   logDict[@"X-MMe-Client-Info"] ?: @"",
                   url.absoluteString ?: @"",
                   [lks componentsJoinedByString:@","]);
        }
        if (completion) completion(ok, out1, out2);
    };
    ((void (*)(id, SEL, NSURLSession *, NSURLSessionTask *, NSURLResponse *, void (^)(BOOL, id, id)))origImp)(
        self, _cmd, sess, task, resp, wrapped);
}

static void fuxi_ak_urlsess_req_or_hdrs(id self, SEL _cmd, NSURLSession *sess, NSURLSessionTask *task,
                                        NSURLResponse *resp, void (^completion)(BOOL, id, id)) {
    fuxi_ak_urlsess_req_or_hdrs_common(self, _cmd, gOrigAkUrlSessReqOrHdrs, sess, task, resp, completion);
}

static void fuxi_ak_urlsess_req_or_hdrs_comp(id self, SEL _cmd, NSURLSession *sess, NSURLSessionTask *task,
                                             NSURLResponse *resp, void (^completion)(BOOL, id, id)) {
    fuxi_ak_urlsess_req_or_hdrs_common(self, _cmd, gOrigAkUrlSessReqOrHdrsComp, sess, task, resp, completion);
}

// ============================================================================
// 5b. akd APSConnection publicToken fallback (eliminate 118s APSTokenPopulate stall)
// ============================================================================
static IMP gOrigApsPublicToken;
static BOOL gHookedApsPublicToken;

static id fuxi_aps_public_token(id self, SEL _cmd) {
    id tok = gOrigApsPublicToken ? ((id (*)(id, SEL))gOrigApsPublicToken)(self, _cmd) : nil;
    if (tok) return tok;
    static const uint8_t kFallbackApsToken[32] = {
        0x46, 0x55, 0x58, 0x49, 0x41, 0x50, 0x53, 0x54,
        0x4f, 0x4b, 0x45, 0x4e, 0x32, 0x34, 0x41, 0x34,
        0x34, 0x36, 0x56, 0x35, 0x37, 0x41, 0x50, 0x01,
        0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09
    };
    return [NSData dataWithBytes:kFallbackApsToken length:sizeof(kFallbackApsToken)];
}

// ============================================================================
// 6. App Store Mescal / SAP / AMD / KBSYNC / PAT fast-fail (Kerfand 3d1edfe + 1bc98e6)
// ============================================================================
static IMP gOrigMescalPromise, gOrigMescalSessSign, gOrigMescalSessSignBag;
static IMP gOrigMescalFpInit, gOrigMescalFpComplete, gOrigMescalFpSign;
static BOOL gHookedMescalPromise, gHookedMescalSessSign, gHookedMescalSessSignBag;
static BOOL gHookedMescalFpInit, gHookedMescalFpComplete, gHookedMescalFpSign;
static IMP gOrigPatFetch;
static BOOL gHookedPatFetch;
static IMP gOrigAmsPromiseFinishErr;
static BOOL gHookedAmsPromiseFinishErr;
static IMP gOrigAmsRespDecode;
static BOOL gHookedAmsRespDecode;
static IMP gOrigAmsUrlResultObj;
static BOOL gHookedAmsUrlResultObj;
static IMP gOrigAmsSessDataTask;
static BOOL gHookedAmsSessDataTask;
static IMP gOrigAmsAnisetteHdrs;
static BOOL gHookedAmsAnisetteHdrs;
static IMP gOrigKbSyncAcct, gOrigKbSyncLegacy, gOrigKbSyncSwift;
static BOOL gHookedKbSyncAcct, gHookedKbSyncLegacy, gHookedKbSyncSwift;

static void fuxi_sapd_log(NSString *msg) {
    if (!msg.length) return;
    NSData *payload = [msg dataUsingEncoding:NSUTF8StringEncoding];
    if (!payload.length) return;
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return;
    struct timeval tv = {2, 0};
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    struct sockaddr_in addr = {};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(8099);
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (connect(fd, (struct sockaddr *)&addr, sizeof(addr)) == 0) {
        char hdr[256];
        int hl = snprintf(hdr, sizeof(hdr),
                          "POST /log HTTP/1.1\r\nHost: 127.0.0.1:8099\r\nContent-Length: %lu\r\nConnection: close\r\n\r\n",
                          (unsigned long)payload.length);
        (void)send(fd, hdr, (size_t)hl, 0);
        (void)send(fd, payload.bytes, payload.length, 0);
    }
    close(fd);
}

static NSDictionary *fuxi_fpengine_get_json(NSString *path) {
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return nil;
    struct timeval tv = {15, 0};
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    struct sockaddr_in addr = {};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(6969);
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (connect(fd, (struct sockaddr *)&addr, sizeof(addr)) != 0) {
        close(fd);
        return nil;
    }
    char req[256];
    int rl = snprintf(req, sizeof(req), "GET %s HTTP/1.1\r\nHost: 127.0.0.1:6969\r\nConnection: close\r\n\r\n", path.UTF8String);
    (void)send(fd, req, (size_t)rl, 0);
    NSMutableData *resp = [NSMutableData data];
    char buf[2048];
    ssize_t n;
    while ((n = recv(fd, buf, sizeof(buf), 0)) > 0) [resp appendBytes:buf length:(size_t)n];
    close(fd);
    NSData *sep = [@"\r\n\r\n" dataUsingEncoding:NSASCIIStringEncoding];
    NSRange r = [resp rangeOfData:sep options:0 range:NSMakeRange(0, resp.length)];
    if (r.location == NSNotFound) return nil;
    NSData *body = [resp subdataWithRange:NSMakeRange(NSMaxRange(r), resp.length - NSMaxRange(r))];
    id parsed = [NSJSONSerialization JSONObjectWithData:body options:0 error:nil];
    return [parsed isKindOfClass:NSDictionary.class] ? (NSDictionary *)parsed : nil;
}

static uint64_t fuxi_extract_dsid(id obj) {
    if (!obj) return 0;
    if ([obj isKindOfClass:NSNumber.class]) return [(NSNumber *)obj unsignedLongLongValue];
    if ([obj isKindOfClass:NSString.class]) return strtoull([(NSString *)obj UTF8String], NULL, 10);
    if ([obj respondsToSelector:sel_registerName("ams_DSID")]) {
        id v = ((id (*)(id, SEL))objc_msgSend)(obj, sel_registerName("ams_DSID"));
        return fuxi_extract_dsid(v);
    }
    return 0;
}

static NSDictionary *fuxi_fetch_fpengine_amd(void) {
    NSDictionary *d = fuxi_fpengine_get_json(@"/store");
    if (!d) return nil;
    NSString *otp = d[@"X-Apple-AMD"];
    NSString *mid = d[@"X-Apple-AMD-M"];
    NSString *rinfo = d[@"X-Apple-AMD-RINFO"] ?: @"17106176";
    if (![otp isKindOfClass:NSString.class] || otp.length == 0 ||
        ![mid isKindOfClass:NSString.class] || mid.length == 0) {
        return nil;
    }
    return @{
        @"X-Apple-AMD": otp,
        @"X-Apple-AMD-M": mid,
        @"X-Apple-AMD-RINFO": rinfo,
    };
}

static id fuxi_ams_anisette_ihdrs(id self, SEL _cmd, id req, id account, long type) {
    if (type == 2L) {
        NSDictionary *amd = fuxi_fetch_fpengine_amd();
        if (amd) {
            fuxi_sapd_log([NSString stringWithFormat:@"AMD[%s] type=2 -> fpengine X-Apple-AMD(%lu) X-Apple-AMD-M(%lu) rinfo=%@",
                           getprogname() ?: "?",
                           (unsigned long)[amd[@"X-Apple-AMD"] length],
                           (unsigned long)[amd[@"X-Apple-AMD-M"] length],
                           amd[@"X-Apple-AMD-RINFO"]]);
            return amd;
        }
        fuxi_sapd_log([NSString stringWithFormat:@"AMD[%s] type=2 -> fpengine NIL, fallback", getprogname() ?: "?"]);
    } else if (type == 1L) {
        uint64_t dsid = fuxi_extract_dsid(account);
        if (dsid != 0ULL && dsid != UINT64_MAX && dsid != UINT64_MAX - 1ULL) {
            NSDictionary *d = fuxi_fpengine_get_json([NSString stringWithFormat:@"/md?dsid=%llu", (unsigned long long)dsid]);
            NSString *otp = d[@"X-Apple-MD"];
            NSString *mid = d[@"X-Apple-MD-M"];
            if ([otp isKindOfClass:NSString.class] && otp.length > 0 && [mid isKindOfClass:NSString.class] && mid.length > 0) {
                fuxi_sapd_log([NSString stringWithFormat:@"MD[%s] type=1 dsid=%llu -> X-Apple-MD(%lu)", getprogname() ?: "?", (unsigned long long)dsid, (unsigned long)otp.length]);
                return @{ @"X-Apple-MD": otp, @"X-Apple-MD-M": mid };
            }
            return @{};
        }
    }
    return ((id (*)(id, SEL, id, id, long))gOrigAmsAnisetteHdrs)(self, _cmd, req, account, type);
}

static id fuxi_kb_sync_common(IMP orig, id self, SEL _cmd, id accountID, unsigned int txType, NSError **error) {
    uint64_t dsid = fuxi_extract_dsid(accountID);
    if (dsid != 0ULL) {
        NSDictionary *d = fuxi_fpengine_get_json([NSString stringWithFormat:@"/kbsync?dsid=%llu", (unsigned long long)dsid]);
        NSString *b64 = d[@"kbsync"];
        if ([b64 isKindOfClass:NSString.class] && b64.length > 0) {
            NSData *pkt = [[NSData alloc] initWithBase64EncodedString:b64 options:0];
            if (pkt.length > 0) {
                fuxi_sapd_log([NSString stringWithFormat:@"KBSYNC[%s] dsid=%llu tx=%u -> %luB", getprogname() ?: "?", (unsigned long long)dsid, txType, (unsigned long)pkt.length]);
                if (error) *error = nil;
                return pkt;
            }
        }
    }
    return orig ? ((id (*)(id, SEL, id, unsigned int, NSError **))orig)(self, _cmd, accountID, txType, error) : nil;
}

static id fuxi_kb_sync_acct(id self, SEL _cmd, id accountID, unsigned int txType, NSError **error) {
    return fuxi_kb_sync_common(gOrigKbSyncAcct, self, _cmd, accountID, txType, error);
}
static id fuxi_kb_sync_legacy(id self, SEL _cmd, id accountID, unsigned int txType, NSError **error) {
    return fuxi_kb_sync_common(gOrigKbSyncLegacy, self, _cmd, accountID, txType, error);
}
static id fuxi_kb_sync_swift(id self, SEL _cmd, id accountID, unsigned int txType, NSError **error) {
    return fuxi_kb_sync_common(gOrigKbSyncSwift, self, _cmd, accountID, txType, error);
}

static BOOL fuxi_is_interesting_url(NSString *url) {
    if (!url.length) return NO;
    return [url containsString:@"auth.itunes"] || [url containsString:@"buy.itunes"] ||
           [url containsString:@"-buy.itunes"] || [url containsString:@"authenticate"] ||
           [url containsString:@"buyProduct"];
}

static id fuxi_ams_sess_data_task(id self, SEL _cmd, NSURLRequest *req) {
    @try {
        NSString *url = req.URL.absoluteString ?: @"";
        if (fuxi_is_interesting_url(url)) {
            NSDictionary *hdrs = req.allHTTPHeaderFields ?: @{};
            NSMutableArray *hk = [NSMutableArray array];
            for (NSString *k in hdrs) {
                NSString *v = hdrs[k];
                if ([k.lowercaseString containsString:@"cookie"] || [k.lowercaseString containsString:@"token"]) {
                    [hk addObject:[NSString stringWithFormat:@"%@=<%luB>", k, (unsigned long)v.length]];
                } else {
                    [hk addObject:[NSString stringWithFormat:@"%@=%@", k, v.length > 60 ? [[v substringToIndex:60] stringByAppendingString:@"..."] : v]];
                }
            }
            fuxi_sapd_log([NSString stringWithFormat:@"REQ[%s] %@ %@ body=%luB hdrs={%@}",
                           getprogname() ?: "?", req.HTTPMethod ?: @"?", url,
                           (unsigned long)req.HTTPBody.length, [hk componentsJoinedByString:@"; "]]);
        }
    } @catch (NSException *ex) {
        (void)ex;
    }
    return ((id (*)(id, SEL, NSURLRequest *))gOrigAmsSessDataTask)(self, _cmd, req);
}

static void fuxi_dump_url_result(const char *tag, id respObj, NSData *data, id decodedObj, NSError *err) {
    @try {
        NSString *url = [respObj respondsToSelector:@selector(URL)] ? [[respObj URL] absoluteString] : @"";
        if (!fuxi_is_interesting_url(url)) return;
        NSInteger code = [respObj respondsToSelector:@selector(statusCode)] ? [(NSHTTPURLResponse *)respObj statusCode] : 0;
        NSDictionary *rh = [respObj respondsToSelector:@selector(allHeaderFields)] ? [(NSHTTPURLResponse *)respObj allHeaderFields] : @{};
        NSMutableArray *rhl = [NSMutableArray array];
        for (NSString *k in rh) {
            NSString *lk = k.lowercaseString;
            if ([lk hasPrefix:@"x-apple"] || [lk isEqualToString:@"content-type"] || [lk isEqualToString:@"set-cookie"]) {
                NSString *v = [NSString stringWithFormat:@"%@", rh[k]];
                if ([lk isEqualToString:@"set-cookie"]) v = [NSString stringWithFormat:@"<%luB>", (unsigned long)v.length];
                [rhl addObject:[NSString stringWithFormat:@"%@=%@", k, v]];
            }
        }
        NSString *body = data ? [[NSString alloc] initWithData:data encoding:NSUTF8StringEncoding] : @"";
        if (!body && data.length > 0) {
            NSUInteger clip = data.length < 32 ? data.length : 32;
            body = [NSString stringWithFormat:@"<bin %luB hex=%@>", (unsigned long)data.length,
                    [[data subdataWithRange:NSMakeRange(0, clip)] description]];
        }
        if (body.length > 1500) body = [body substringToIndex:1500];
        fuxi_sapd_log([NSString stringWithFormat:@"RESP[%s/%s] HTTP %ld %@ len=%lu obj=%@ err=%@ rh={%@} body=%@",
                       getprogname() ?: "?", tag, (long)code, url, (unsigned long)data.length,
                       decodedObj ? NSStringFromClass([decodedObj class]) : @"(null)",
                       err ? [NSString stringWithFormat:@"%@(%ld)", err.domain, (long)err.code] : @"nil",
                       [rhl componentsJoinedByString:@"; "], body ?: @""]);
    } @catch (NSException *ex) {
        (void)ex;
    }
}

static id fuxi_ams_url_result_obj(id self, SEL _cmd) {
    id obj = ((id (*)(id, SEL))gOrigAmsUrlResultObj)(self, _cmd);
    @try {
        id resp = [self respondsToSelector:@selector(response)] ? [self valueForKey:@"response"] : nil;
        NSData *data = [self respondsToSelector:@selector(data)] ? [self valueForKey:@"data"] : nil;
        fuxi_dump_url_result("URLResult", resp, data, obj, nil);
    } @catch (NSException *ex) {
        (void)ex;
    }
    return obj;
}

static id fuxi_ams_resp_decode(id self, SEL _cmd, id result, NSError **err) {
    id out = ((id (*)(id, SEL, id, NSError **))gOrigAmsRespDecode)(self, _cmd, result, err);
    @try {
        id resp = [result respondsToSelector:@selector(response)] ? [result valueForKey:@"response"] : nil;
        NSData *data = [result respondsToSelector:@selector(data)] ? [result valueForKey:@"data"] : nil;
        id obj = [out respondsToSelector:@selector(object)] ? [out valueForKey:@"object"] : out;
        fuxi_dump_url_result("Decoder", resp, data, obj, err ? *err : nil);
    } @catch (NSException *ex) {
        (void)ex;
    }
    return out;
}

static BOOL fuxi_ams_promise_finish_err(id self, SEL _cmd, NSError *err) {
    if (err) {
        NSString *dom = err.domain ?: @"?";
        if ([dom containsString:@"AMS"] || [dom containsString:@"AK"] || [dom containsString:@"AppleAccount"] ||
            [dom containsString:@"URL"] || [dom containsString:@"ASD"] || [dom containsString:@"Store"]) {
            if (!([dom isEqualToString:@"AMSErrorDomain"] && (err.code == 7 || err.code == 107))) {
                fuxi_sapd_log([NSString stringWithFormat:@"ERR[%s] %@(%ld) %@ info=%@",
                               getprogname() ?: "?", dom, (long)err.code,
                               err.localizedDescription ?: @"", err.userInfo ?: @{}]);
            }
        }
    }
    return ((BOOL (*)(id, SEL, NSError *))gOrigAmsPromiseFinishErr)(self, _cmd, err);
}

static NSData *fuxi_sapd_sign(NSData *payload) {
    if (!payload) return nil;
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return nil;
    struct timeval tv = {20, 0};
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    struct sockaddr_in addr = {};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(8099);
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (connect(fd, (struct sockaddr *)&addr, sizeof(addr)) != 0) {
        os_log(gLog, "FuxiMescal: sapd connect(127.0.0.1:8099) failed errno=%d", errno);
        close(fd);
        return nil;
    }
    char hdr[256];
    int hl = snprintf(hdr, sizeof(hdr),
                      "POST /sign HTTP/1.1\r\nHost: 127.0.0.1:8099\r\nContent-Type: application/octet-stream\r\nContent-Length: %lu\r\nConnection: close\r\n\r\n",
                      (unsigned long)payload.length);
    (void)send(fd, hdr, (size_t)hl, 0);
    if (payload.length > 0) (void)send(fd, payload.bytes, payload.length, 0);
    NSMutableData *resp = [NSMutableData data];
    char buf[2048];
    ssize_t n;
    while ((n = recv(fd, buf, sizeof(buf), 0)) > 0) {
        [resp appendBytes:buf length:(NSUInteger)n];
    }
    close(fd);
    NSData *sep = [@"\r\n\r\n" dataUsingEncoding:NSUTF8StringEncoding];
    NSRange r = [resp rangeOfData:sep options:0 range:NSMakeRange(0, resp.length)];
    if (r.location == NSNotFound) return nil;
    NSUInteger statusLen = r.location < 32 ? r.location : 32;
    NSString *statusLine = [[NSString alloc] initWithBytes:resp.bytes length:statusLen encoding:NSUTF8StringEncoding];
    if (![statusLine containsString:@"200"]) return nil;
    NSData *sig = [resp subdataWithRange:NSMakeRange(NSMaxRange(r), resp.length - NSMaxRange(r))];
    return sig.length > 0 ? sig : nil;
}

static id fuxi_mescal_promise(id self, SEL _cmd, id data, NSInteger type, id bag) {
    NSData *sig = [data isKindOfClass:NSData.class] ? fuxi_sapd_sign((NSData *)data) : nil;
    Class promiseCls = objc_getClass("AMSPromise");
    if (sig.length > 0 && promiseCls) {
        id promise = ((id (*)(id, SEL, id))objc_msgSend)((id)promiseCls, sel_registerName("promiseWithResult:"), sig);
        os_log(gLog, "FuxiAppleID: AMSMescal signaturePromiseFromData(%lu, type=%ld) -> sapd %lu bytes",
               (unsigned long)[(NSData *)data length], (long)type, (unsigned long)sig.length);
        if (promise) return promise;
    }
    os_log(gLog, "FuxiAppleID: AMSMescal signaturePromiseFromData fallback (sapd nil)");
    return ((id (*)(id, SEL, id, NSInteger, id))gOrigMescalPromise)(self, _cmd, data, type, bag);
}

static id fuxi_mescal_sess_sign(id self, SEL _cmd, id data, id bag, NSError **err) {
    NSData *sig = [data isKindOfClass:NSData.class] ? fuxi_sapd_sign((NSData *)data) : nil;
    if (sig.length > 0) {
        if (err) *err = nil;
        os_log(gLog, "FuxiAppleID: AMSMescalSession signData(%lu) -> sapd %lu bytes",
               (unsigned long)[(NSData *)data length], (unsigned long)sig.length);
        return sig;
    }
    return ((id (*)(id, SEL, id, id, NSError **))gOrigMescalSessSign)(self, _cmd, data, bag, err);
}

static id fuxi_mescal_fp_init(id self, SEL _cmd, id type, id logKey, NSError **err) {
    NSError *e = nil;
    id res = ((id (*)(id, SEL, id, id, NSError **))gOrigMescalFpInit)(self, _cmd, type, logKey, &e);
    if (res) {
        if (err) *err = e;
        return res;
    }
    if (err) *err = nil;
    os_log(gLog, "FuxiAppleID: AMSMescalFairPlay init failed -> bare signer for sapd");
    Class cls = objc_getClass("AMSMescalFairPlay");
    return cls ? ((id (*)(id, SEL))objc_msgSend)((id)cls, sel_registerName("alloc")) : nil;
}

static BOOL fuxi_mescal_fp_complete(id self, SEL _cmd) {
    (void)self;
    (void)_cmd;
    return YES;
}

static id fuxi_mescal_fp_sign(id self, SEL _cmd, id data, NSError **err) {
    NSData *sig = [data isKindOfClass:NSData.class] ? fuxi_sapd_sign((NSData *)data) : nil;
    if (sig.length > 0) {
        if (err) *err = nil;
        os_log(gLog, "FuxiAppleID: AMSMescalFairPlay signData(%lu) -> sapd %lu bytes",
               (unsigned long)[(NSData *)data length], (unsigned long)sig.length);
        return sig;
    }
    return ((id (*)(id, SEL, id, NSError **))gOrigMescalFpSign)(self, _cmd, data, err);
}

static id fuxi_mescal_sess_sign_bag(id self, SEL _cmd, id data, id bag) {
    NSData *sig = [data isKindOfClass:NSData.class] ? fuxi_sapd_sign((NSData *)data) : nil;
    Class promiseCls = objc_getClass("AMSPromise");
    if (sig.length > 0 && promiseCls) {
        id promise = ((id (*)(id, SEL, id))objc_msgSend)((id)promiseCls, sel_registerName("promiseWithResult:"), sig);
        os_log(gLog, "FuxiAppleID: AMSMescalSession signData:bag:(%lu) -> sapd %lu bytes",
               (unsigned long)[(NSData *)data length], (unsigned long)sig.length);
        if (promise) return promise;
    }
    return ((id (*)(id, SEL, id, id))gOrigMescalSessSignBag)(self, _cmd, data, bag);
}

struct FuxiBlockDescriptor {
    unsigned long reserved;
    unsigned long size;
    void *rest[3];
};

struct FuxiBlockLayout {
    void *isa;
    int flags;
    int reserved;
    void *invoke;
    struct FuxiBlockDescriptor *descriptor;
};

static void fuxi_pat_fetch(id self, SEL _cmd, dispatch_queue_t queue, id handler) {
    if (!handler) {
        ((void (*)(id, SEL, dispatch_queue_t, id))gOrigPatFetch)(self, _cmd, queue, handler);
        return;
    }
    struct FuxiBlockLayout *b = (__bridge struct FuxiBlockLayout *)handler;
    const char *sig = (b && (b->flags & (1 << 30))) ? (const char *)b->descriptor->rest[(b->flags & (1 << 25)) ? 2 : 0] : NULL;
    if (!sig || strcmp(sig, "v24@?0@\"NSData\"8@\"NSError\"16") != 0) {
        ((void (*)(id, SEL, dispatch_queue_t, id))gOrigPatFetch)(self, _cmd, queue, handler);
        return;
    }
    void (^done)(NSData *, NSError *) = (void (^)(NSData *, NSError *))handler;
    NSError *err = [NSError errorWithDomain:@"NSPErrorDomain" code:1 userInfo:@{
        NSLocalizedDescriptionKey: @"Private Access Tokens are not available on this device"
    }];
    dispatch_async(queue ?: dispatch_get_global_queue(QOS_CLASS_DEFAULT, 0), ^{
        done(nil, err);
    });
}

// ============================================================================
// Helper + Hook installer
// ============================================================================
static void fuxi_swizzle(Class cls, const char *selName, IMP replacement, IMP *origOut, BOOL *flag, const char *label) {
    if (!cls || *flag) return;
    SEL sel = sel_registerName(selName);
    Method m = class_getInstanceMethod(cls, sel);
    if (!m) return;
    Class sup = class_getSuperclass(cls);
    if (sup && m == class_getInstanceMethod(sup, sel)) return;
    if (origOut) *origOut = method_getImplementation(m);
    class_replaceMethod(cls, sel, replacement, method_getTypeEncoding(m));
    *flag = YES;
    os_log(gLog, "FuxiAppleID: hooked %{public}s", label);
}

static BOOL gHookedHactivate;

static void fuxi_install_hooks(void) {
    os_unfair_lock_lock(&gLock);

    if (gRoles & kRoleActivation) {
        Class devType = objc_getClass("DeviceType");
        fuxi_swizzle(devType, "should_hactivate", (IMP)fuxi_should_hactivate, NULL, &gHookedHactivate, "-[DeviceType should_hactivate]");
    }

    if (gRoles & kRoleKeychain) {
        Class acd = objc_getClass("ACDKeychain");
        if (acd) {
            Class meta = object_getClass(acd);
            fuxi_swizzle(meta, "addItemWithServiceName:username:accessGroup:passwordData:options:error:", (IMP)fuxi_acd_add, &gOrigAcdAdd, &gHookedAcdAdd, "+[ACDKeychain addItem]");
            fuxi_swizzle(meta, "updateItemForServiceName:username:accessGroup:newValues:options:error:", (IMP)fuxi_acd_update, &gOrigAcdUpdate, &gHookedAcdUpdate, "+[ACDKeychain updateItem]");
        }
        Class mgr = objc_getClass("ACDKeychainManager");
        if (mgr) {
            Class meta = object_getClass(mgr);
            fuxi_swizzle(meta, "_keychainLock_addItem:forServiceName:username:accessGroup:accessibility:syncable:requiresTouchID:error:", (IMP)fuxi_acd_mgr_add, &gOrigAcdMgrAdd, &gHookedAcdMgrAdd, "+[ACDKeychainManager addItem]");
            fuxi_swizzle(meta, "_keychainLock_setItem:forServiceName:username:accessGroup:accessibility:syncable:requiresTouchID:options:error:", (IMP)fuxi_acd_mgr_set, &gOrigAcdMgrSet, &gHookedAcdMgrSet, "+[ACDKeychainManager setItem]");
        }
    }

    if (gRoles & kRoleBagShim) {
        Class shim = objc_getClass("ISAMSBagShim");
        Class bv = objc_getClass("AMSBagValue");
        Class fbv = objc_getClass("AMSBagFailingDataSource");
        if (bv && !gBagValueClass) {
            Method fm = class_getClassMethod(bv, sel_registerName("frozenBagValueWithKey:value:valueType:"));
            if (fm) {
                gBagValueClass = bv;
                gFrozenBagImp = method_getImplementation(fm);
            }
        }
        if (fbv) gFailingBagValueClass = fbv;
        if (shim) {
            fuxi_swizzle(shim, "arrayForKey:", (IMP)fuxi_bag_array_for_key, &gOrigBagArray, &gHookedBagArray, "-[ISAMSBagShim arrayForKey:]");
            fuxi_swizzle(shim, "bagValueForKey:valueType:", (IMP)fuxi_bag_value_for_key, &gOrigBagValue, &gHookedBagValue, "-[ISAMSBagShim bagValueForKey:valueType:]");
        }
    }

    if (gRoles & kRoleFairPlayUA) {
        Class ua = objc_getClass("AMSUserAgent");
        fuxi_swizzle(ua, "_iOSComponentFairPlayDeviceType", (IMP)fuxi_fp_device_type, NULL, &gHookedFpUA, "-[AMSUserAgent _iOSComponentFairPlayDeviceType]");
    }

    if (gRoles & kRoleAbsinthe) {
        Class signer = objc_getClass("AAAbsintheSigner");
        fuxi_swizzle(signer, "signatureForData:completion:", (IMP)fuxi_aa_signer_sig_for_data, &gOrigAaSigner, &gHookedAaSigner, "-[AAAbsintheSigner signatureForData:completion:]");
        Class devInfo = objc_getClass("AADeviceInfo");
        fuxi_swizzle(devInfo, "serialNumber", (IMP)fuxi_aa_serial_number, &gOrigAaSerial, &gHookedAaSerial, "-[AADeviceInfo serialNumber]");
        Class aaResp = objc_getClass("AAResponse");
        fuxi_swizzle(aaResp, "initWithHTTPResponse:data:bodyIsPlist:", (IMP)fuxi_aa_response_init, &gOrigAaResponseInit, &gHookedAaResponse, "-[AAResponse initWithHTTPResponse:data:bodyIsPlist:]");
        Class aaReq = objc_getClass("AARequest");
        fuxi_swizzle(aaReq, "urlRequest", (IMP)fuxi_aa_url_request, &gOrigAaUrlRequest, &gHookedAaUrlRequest, "-[AARequest urlRequest]");
    }

    if (gRoles & (kRoleAbsinthe | kRoleAnisette)) {
        Class nsSess = objc_getClass("NSURLSession");
        fuxi_swizzle(nsSess, "dataTaskWithRequest:", (IMP)fuxi_ns_data_task, &gOrigNsDataTask, &gHookedNsDataTask, "-[NSURLSession dataTaskWithRequest:]");
        fuxi_swizzle(nsSess, "dataTaskWithRequest:completionHandler:", (IMP)fuxi_ns_data_task_comp, &gOrigNsDataTaskComp, &gHookedNsDataTaskComp, "-[NSURLSession dataTaskWithRequest:completionHandler:]");
        Class nsLocal = objc_getClass("__NSURLSessionLocal");
        fuxi_swizzle(nsLocal, "dataTaskWithRequest:", (IMP)fuxi_ns_local_data_task, &gOrigNsLocalDataTask, &gHookedNsLocalDataTask, "-[__NSURLSessionLocal dataTaskWithRequest:]");
        fuxi_swizzle(nsLocal, "dataTaskWithRequest:completionHandler:", (IMP)fuxi_ns_local_data_task_comp, &gOrigNsLocalDataTaskComp, &gHookedNsLocalDataTaskComp, "-[__NSURLSessionLocal dataTaskWithRequest:completionHandler:]");
    }

    if (gRoles & kRoleAnisette) {
        Class akSess = objc_getClass("AKAppleIDSession");
        fuxi_swizzle(akSess, "URLSession:task:getAppleIDHeadersForResponse:completionHandler:", (IMP)fuxi_ak_urlsess_hdrs, &gOrigAkUrlSessHdrs, &gHookedAkUrlSessHdrs, "-[AKAppleIDSession URLSession:task:getAppleIDHeadersForResponse:completionHandler:]");
        fuxi_swizzle(akSess, "URLSession:task:getAppleIDRequestOrHeadersForResponse:completionHandler:", (IMP)fuxi_ak_urlsess_req_or_hdrs, &gOrigAkUrlSessReqOrHdrs, &gHookedAkUrlSessReqOrHdrs, "-[AKAppleIDSession URLSession:task:getAppleIDRequestOrHeadersForResponse:completionHandler:]");
        fuxi_swizzle(akSess, "URLSession:task:getAppleIDRequestOrHeadersForResponse:completion:", (IMP)fuxi_ak_urlsess_req_or_hdrs_comp, &gOrigAkUrlSessReqOrHdrsComp, &gHookedAkUrlSessReqOrHdrsComp, "-[AKAppleIDSession URLSession:task:getAppleIDRequestOrHeadersForResponse:completion:]");

        /* Inside akd, every system-wide Anisette request (akd's own GSA SRP + XPC clients via
         * com.apple.ak.anisette.xpc) converges on AKNativeAnisetteService on akd's background
         * trafficQueue. Without SEP, _tq_anisetteDataWithRoutingInfoForLastKnownDSIDWithError:
         * fails in ADIGetIDMSRouting (-45017 / AKAnisetteError -8025). Serve the real CoreADI
         * ticket from on-device fuxi-fpengine (127.0.0.1:6969/anisette) instead and disable
         * SEP-backed BAA V1 attestation headers cleanly. */
        Class nativeAni = objc_getClass("AKNativeAnisetteService");
        if (nativeAni) {
            fuxi_swizzle(nativeAni, "_tq_anisetteDataWithRoutingInfoForLastKnownDSIDWithError:", (IMP)fuxi_ak_native_rinfo, &gOrigAkNativeRinfo, &gHookedAkNativeRinfo, "-[AKNativeAnisetteService _tq_anisetteDataWithRoutingInfoForLastKnownDSIDWithError:]");
            fuxi_swizzle(nativeAni, "_tq_anisetteDataForDSID:withError:", (IMP)fuxi_ak_native_dsid, &gOrigAkNativeDsid, &gHookedAkNativeDsid, "-[AKNativeAnisetteService _tq_anisetteDataForDSID:withError:]");
            fuxi_swizzle(nativeAni, "_shouldAddBAAV1HeadersWithCompletion:", (IMP)fuxi_ak_native_should_baa, &gOrigAkNativeBaa, &gHookedAkNativeBaa, "-[AKNativeAnisetteService _shouldAddBAAV1HeadersWithCompletion:]");
        }

        /* Also hook client-side AKAnisetteProvisioningController selectors (including iOS 27's
         * withCompletion:/completion: names) as a fallback for direct callers. */
        Class ani = objc_getClass("AKAnisetteProvisioningController");
        if (ani) {
            struct { const char *sel; IMP imp; IMP *orig; BOOL *flag; } kAni[] = {
                { "anisetteDataWithError:", (IMP)fuxi_ak_ani_err, &gOrigAkAniErr, &gHookedAkAniErr },
                { "anisetteDataWithCompletion:", (IMP)fuxi_ak_ani_comp, &gOrigAkAniComp, &gHookedAkAniComp },
                { "anisetteDataForURLRequest:error:", (IMP)fuxi_ak_ani_req_err, &gOrigAkAniReqErr, &gHookedAkAniReqErr },
                { "anisetteDataForURLRequest:completion:", (IMP)fuxi_ak_ani_req_comp, &gOrigAkAniReqComp, &gHookedAkAniReqComp },
                { "fetchAnisetteDataAndProvisionIfNecessary:error:", (IMP)fuxi_ak_fetch_err, &gOrigAkFetchErr, &gHookedAkFetchErr },
                { "fetchAnisetteDataAndProvisionIfNecessary:withCompletion:", (IMP)fuxi_ak_fetch_comp, &gOrigAkFetchComp, &gHookedAkFetchComp },
                { "_fetchAnisetteDataAndProvision:error:", (IMP)fuxi_ak_priv_fetch_err, &gOrigAkPrivFetchErr, &gHookedAkPrivFetchErr },
                { "_fetchAnisetteDataAndProvision:withCompletion:", (IMP)fuxi_ak_priv_fetch_comp, &gOrigAkPrivFetchComp, &gHookedAkPrivFetchComp },
            };
            for (size_t i = 0; i < sizeof(kAni) / sizeof(kAni[0]); ++i) {
                fuxi_swizzle(ani, kAni[i].sel, kAni[i].imp, kAni[i].orig, kAni[i].flag, kAni[i].sel);
            }
        }

        /* Sign-in also ships the ADI ticket inside the request body; the relay signs that payload. */
        Class devProv = objc_getClass("AADeviceProvisioningSession");
        if (devProv) {
            fuxi_swizzle(devProv, "addDeviceProvisioningData:sendEmpty:", (IMP)fuxi_aa_dev_prov_add, &gOrigAaDevProvAdd, &gHookedAaDevProvAdd, "-[AADeviceProvisioningSession addDeviceProvisioningData:sendEmpty:]");
        }

        const char *prog = getprogname();
        if (prog && !strcmp(prog, "akd")) {
            Class apsCls = objc_getClass("APSConnection");
            fuxi_swizzle(apsCls, "publicToken", (IMP)fuxi_aps_public_token, &gOrigApsPublicToken, &gHookedApsPublicToken, "-[APSConnection publicToken] (bypass 118s APSTokenPopulate stall)");
        }
    }

    if (gRoles & kRoleMescal) {
        Class mescal = objc_getClass("AMSMescal");
        if (mescal) {
            Class meta = object_getClass(mescal);
            fuxi_swizzle(meta, "signaturePromiseFromData:type:bag:", (IMP)fuxi_mescal_promise, &gOrigMescalPromise, &gHookedMescalPromise, "+[AMSMescal signaturePromiseFromData:type:bag:]");
        }
        Class msess = objc_getClass("AMSMescalSession");
        fuxi_swizzle(msess, "signData:bag:error:", (IMP)fuxi_mescal_sess_sign, &gOrigMescalSessSign, &gHookedMescalSessSign, "-[AMSMescalSession signData:bag:error:]");
        fuxi_swizzle(msess, "signData:bag:", (IMP)fuxi_mescal_sess_sign_bag, &gOrigMescalSessSignBag, &gHookedMescalSessSignBag, "-[AMSMescalSession signData:bag:]");
        Class mfp = objc_getClass("AMSMescalFairPlay");
        fuxi_swizzle(mfp, "initWithMescalType:logKey:error:", (IMP)fuxi_mescal_fp_init, &gOrigMescalFpInit, &gHookedMescalFpInit, "-[AMSMescalFairPlay initWithMescalType:logKey:error:]");
        fuxi_swizzle(mfp, "isComplete", (IMP)fuxi_mescal_fp_complete, &gOrigMescalFpComplete, &gHookedMescalFpComplete, "-[AMSMescalFairPlay isComplete]");
        fuxi_swizzle(mfp, "signData:error:", (IMP)fuxi_mescal_fp_sign, &gOrigMescalFpSign, &gHookedMescalFpSign, "-[AMSMescalFairPlay signData:error:]");
        Class pat = objc_getClass("NSPPrivateAccessTokenFetcher");
        fuxi_swizzle(pat, "fetchTokenWithQueue:completionHandler:", (IMP)fuxi_pat_fetch, &gOrigPatFetch, &gHookedPatFetch, "-[NSPPrivateAccessTokenFetcher fetchTokenWithQueue:completionHandler:]");
        Class mp = objc_getClass("AMSMutablePromise");
        fuxi_swizzle(mp, "finishWithError:", (IMP)fuxi_ams_promise_finish_err, &gOrigAmsPromiseFinishErr, &gHookedAmsPromiseFinishErr, "-[AMSMutablePromise finishWithError:]");
        Class dec = objc_getClass("AMSURLResponseDecoder");
        fuxi_swizzle(dec, "resultFromResult:error:", (IMP)fuxi_ams_resp_decode, &gOrigAmsRespDecode, &gHookedAmsRespDecode, "-[AMSURLResponseDecoder resultFromResult:error:]");
        Class ures = objc_getClass("AMSURLResult");
        fuxi_swizzle(ures, "object", (IMP)fuxi_ams_url_result_obj, &gOrigAmsUrlResultObj, &gHookedAmsUrlResultObj, "-[AMSURLResult object]");
        Class usess = objc_getClass("AMSURLSession");
        fuxi_swizzle(usess, "dataTaskPromiseWithRequest:", (IMP)fuxi_ams_sess_data_task, &gOrigAmsSessDataTask, &gHookedAmsSessDataTask, "-[AMSURLSession dataTaskPromiseWithRequest:]");
        Class amsAni = objc_getClass("AMSAnisette");
        if (amsAni) {
            Class meta = object_getClass(amsAni);
            fuxi_swizzle(meta, "_headersForRequest:account:type:", (IMP)fuxi_ams_anisette_ihdrs, &gOrigAmsAnisetteHdrs, &gHookedAmsAnisetteHdrs, "+[AMSAnisette _headersForRequest:account:type:]");
        }
        Class amsKb = objc_getClass("AMSKeybag");
        if (amsKb) {
            fuxi_swizzle(amsKb, "keybagSyncDataWithAccountID:transactionType:error:", (IMP)fuxi_kb_sync_acct, &gOrigKbSyncAcct, &gHookedKbSyncAcct, "-[AMSKeybag keybagSyncDataWithAccountID:transactionType:error:]");
            fuxi_swizzle(amsKb, "keybagSyncData:transactionType:outError:", (IMP)fuxi_kb_sync_legacy, &gOrigKbSyncLegacy, &gHookedKbSyncLegacy, "-[AMSKeybag keybagSyncData:transactionType:outError:]");
            fuxi_swizzle(amsKb, "keybagSyncDataWithAccountID:transactionType:errorForSwift:", (IMP)fuxi_kb_sync_swift, &gOrigKbSyncSwift, &gHookedKbSyncSwift, "-[AMSKeybag keybagSyncDataWithAccountID:transactionType:errorForSwift:]");
        }
    }

    os_unfair_lock_unlock(&gLock);
}

static void fuxi_image_added(const struct mach_header *mh, intptr_t slide) {
    (void)mh;
    (void)slide;
    fuxi_install_hooks();
}

__attribute__((constructor)) static void fuxi_appleid_init(void) {
    const char *prog = getprogname();
    gLog = os_log_create("org.unixnu.fuxi.appleid", "compat");
    if (!prog) return;
    if (!strcmp(prog, "mobileactivationd")) {
        gRoles = kRoleActivation;
    } else if (!strcmp(prog, "akd")) {
        gRoles = kRoleKeychain | kRoleAnisette;
    } else if (!strcmp(prog, "accountsd") || !strcmp(prog, "appstored") ||
               !strcmp(prog, "itunesstored") || !strcmp(prog, "amsaccountsd") ||
               !strcmp(prog, "AppStore")) {
        if (access("/usr/lib/libRedwoodStore.dylib", R_OK) == 0) {
            void *h = dlopen("/usr/lib/libRedwoodStore.dylib", RTLD_NOW);
            os_log(gLog, "FuxiAppleID: %{public}s dlopen(libRedwoodStore.dylib) -> %p err=%{public}s",
                   prog, h, h ? "ok" : (dlerror() ?: "?"));
            if (h) return;
        }
        gRoles = kRoleKeychain | kRoleBagShim | kRoleFairPlayUA | kRoleAnisette | kRoleMescal;
    } else if (!strcmp(prog, "appleaccountd")) {
        gRoles = kRoleKeychain | kRoleAbsinthe | kRoleAnisette;
    } else if (!strcmp(prog, "Preferences")) {
        gRoles = kRoleKeychain | kRoleAbsinthe | kRoleFairPlayUA | kRoleAnisette | kRoleMescal;
    }
    if (gRoles != kRoleNone) {
        os_log(gLog, "FuxiAppleID: loaded in %{public}s roles=0x%x", prog, gRoles);
        fuxi_install_hooks();
        _dyld_register_func_for_add_image(fuxi_image_added);
    }
}
