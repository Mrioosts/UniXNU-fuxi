// SPDX-License-Identifier: MIT
// fuxi r404+: native virtual SPU HID sensor services (IOHIDVirtualServiceClientCreateWithCallbacks) from user space.
//
// Kernel ADSP/SSC streams raw samples through FuxiSpuClient selector 7 (fuxi_compass_ring) while keeping orientation
// (0x0020/0x8a + AppleSPULib 'ashd'), proximity (0xff00/8), and Raise-to-Wake in-kernel. This daemon publishes:
//   0xff00/4        ambient light events, for CoreBrightness in backboardd (auto-brightness)
//   0xff00/3        built-in accelerometer (-g), for CoreMotion / CLIoHidInterface / Measure / locationd
//   0xff00/9        built-in gyroscope (rad/s), for CoreMotion / CLIoHidInterface / Measure / locationd
//   0xff00/0x0a     built-in magnetometer (uT), for locationd (CLMagnetometer)
//   0xff0c/8 and /4 CMDeviceMotionReport::Compass (108 B), for locationd's CLCompass7 (heading)
//   0xff0c/5        CLSensorFusionServiceSPU 6-DoF DeviceMotion (60 B type-3), for Measure Level / CoreMotion
#import <Foundation/Foundation.h>
#import <IOKit/IOKitLib.h>
#include <objc/message.h>
#include <os/log.h>
#include <dlfcn.h>
#include <mach/mach_time.h>
#include <math.h>
#include <notify.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <time.h>
#include <unistd.h>
#include "SensorsCompass.h"

typedef CFTypeRef Ref;
typedef struct {   // IOKit's callback table, version 2 (__IOHIDServiceClientCreateVirtual copies 0x38 bytes)
    int64_t version;
    void (*notify)(void *target, void *context, Ref service, uint32_t type, CFDictionaryRef property);
    bool (*setProperty)(void *target, void *context, Ref service, CFStringRef key, CFTypeRef value);
    CFTypeRef (*copyProperty)(void *target, void *context, Ref service, CFStringRef key);
    Ref (*copyEvent)(void *target, void *context, Ref service, uint32_t type, Ref matching, uint32_t options);
    int (*setOutputEvent)(void *target, void *context, Ref service, Ref event);
    Ref (*copyMatchingEvent)(void *target, void *context, Ref service, CFDictionaryRef matching);
} Callbacks;
static Ref (*clientCreate)(CFAllocatorRef, int type, CFDictionaryRef);
static void (*clientQueue)(Ref, dispatch_queue_t);
static void (*clientActivate)(Ref);
static void (*clientReset)(Ref, void (*)(void *, void *, Ref), void *, void *);
static Ref (*serviceCreate)(Ref, CFDictionaryRef, const Callbacks *, void *, void *);
static bool (*dispatchEvent)(Ref, Ref);
static Ref (*lightEvent)(CFAllocatorRef, uint64_t ts, uint32_t level, uint32_t options);
static Ref (*accelEvent)(CFAllocatorRef, uint64_t ts, double x, double y, double z, uint32_t options);
static Ref (*gyroEvent)(CFAllocatorRef, uint64_t ts, double x, double y, double z, uint32_t options);
static Ref (*compassEvent)(CFAllocatorRef, uint64_t ts, double x, double y, double z, uint32_t options);
static Ref (*vendorEvent)(CFAllocatorRef, uint64_t ts, uint32_t page, uint32_t usage, uint32_t version, const uint8_t *, CFIndex, uint32_t options);
static void (*eventSetInt)(Ref, uint32_t field, CFIndex value);

typedef struct {uint64_t ts; int32_t v[4]; int32_t acc; uint32_t type;} Sample;
typedef struct {uint32_t cursor, count, light, lightCount; Sample s[64];} Poll;
typedef struct __attribute__((packed)) {
    uint8_t  type;          /* 3: 6-DoF SPU DeviceMotion (60 B on iOS 27.0.1 24A446 CoreMotion) */
    uint16_t status;        /* 0x0304: Init | Gravity | GyroCal */
    uint8_t  pad0;
    uint64_t client_id;     /* monotonic sample sequence */
    float    qx, qy, qz, qw;/* unit quaternion, scalar w LAST */
    float    rx, ry, rz;    /* rotationRate (rad/s) */
    float    ax, ay, az;    /* userAcceleration (g) */
    double   extra;         /* 8 B trailing field copied to sample+0x64 (0.0) */
} FuxiSpuFusionV3;
_Static_assert(sizeof(FuxiSpuFusionV3) == 60u, "SPU 6-DoF fusion type-3 report must be 60 B");

typedef struct {
    float qx, qy, qz, qw;
    float last_ax, last_ay, last_az;
    uint64_t last_gyro_ts;
    uint64_t seq;
    bool initialized;
    bool has_accel;
} FuxiFusion6;

enum {kLight, kAccel, kGyro, kMag, kMotion, kMotion9, kFusion, kServices, kReportBytes = 108};
static const uint16_t kPage[kServices]  = {0xff00, 0xff00, 0xff00, 0xff00, 0xff0c, 0xff0c, 0xff0c};
static const uint16_t kUsage[kServices] = {     4,      3,      9,   0x0a,      8,      4,      5};
static const char *const kName[kServices] = {"light", "accel", "gyro", "mag", "motion", "motion9", "fusion"};

static dispatch_queue_t gQueue;
static dispatch_source_t gTimer;
static io_connect_t gConnect;
static Ref gClient, gService[kServices];
static NSMutableDictionary *gProps[kServices];
static uint32_t gInterval[kServices];
static bool gReporting[kServices], gPower[kServices];
static uint32_t gDemand, gAccelDemand, gGyroDemand, gMagDemand, gFusionDemand;
static uint32_t gCursor, gLight, gLightSeen, gReports, gAccelSent, gGyroSent, gMagSent, gFusionSent;
static uint64_t gLightAt, gPeriodMs, gSavedAt, gLastTs[kServices];
static double gLastAccel[3], gLastGyro[3], gLastMag[3];
static bool gHaveAccel, gHaveGyro, gHaveMag, gHaveReport, gHaveFusion;
static SnsCompass gCompass;
static uint8_t gReport[kReportBytes];
static FuxiFusion6 gFusion6;
static FuxiSpuFusionV3 gLastFusion;
static int32_t gSavedBias[3];
static const char kBiasPath[] = "/private/var/db/fuxi-mag-bias.bin";
static os_log_t gSensordLog;
#define sdlog(fmt, ...) do { \
    char _sdbuf[256]; \
    snprintf(_sdbuf, sizeof _sdbuf, fmt, ##__VA_ARGS__); \
    printf("%s\n", _sdbuf); \
    if (gSensordLog) os_log_error(gSensordLog, "%{public}s", _sdbuf); \
} while (0)

static uint64_t monoTs(int k)
{
    uint64_t ts = mach_absolute_time();
    if (gLastTs[k] && ts <= gLastTs[k]) ts = gLastTs[k] + 1;
    gLastTs[k] = ts;
    return ts;
}
static uint32_t normalizeIntervalUs(int64_t v)
{
    if (v <= 0 || v >= 60000000LL) return 0;   /* catches INT32_MAX / UINT32_MAX disable sentinels */
    return v > 10000000LL ? 10000000u : (uint32_t)v;
}
static uint32_t minNonZero(uint32_t a, uint32_t b)
{
    if (!a) return b;
    if (!b) return a;
    return a < b ? a : b;
}
static void fusion6Reset(FuxiFusion6 *st)
{
    memset(st, 0, sizeof *st);
    st->qw = 1.0f;
    st->last_az = -1.0f;
}
static void fusion6Gravity(float qx, float qy, float qz, float qw, float *gx, float *gy, float *gz)
{
    *gx = 2.0f * (qy * qw - qx * qz);
    *gy = -2.0f * (qx * qw + qy * qz);
    *gz = 2.0f * (qx * qx + qy * qy) - 1.0f;
}
static void fusion6FeedAccel(FuxiFusion6 *st, float ax, float ay, float az)
{
    float n2 = ax * ax + ay * ay + az * az;
    if (!(n2 == n2) || n2 < 0.09f || n2 > 9.0f) return;
    st->last_ax = ax; st->last_ay = ay; st->last_az = az;
    st->has_accel = true;
    if (!st->initialized) {
        float inv = 1.0f / sqrtf(n2);
        float ux = ax * inv, uy = ay * inv, uz = az * inv;
        float w = 1.0f - uz;
        if (w < 1e-4f) {
            st->qx = 1.0f; st->qy = 0.0f; st->qz = 0.0f; st->qw = 0.0f;
        } else {
            float qx = -uy, qy = ux, qn = sqrtf(qx * qx + qy * qy + w * w);
            st->qx = qx / qn; st->qy = qy / qn; st->qz = 0.0f; st->qw = w / qn;
        }
        st->initialized = true;
    }
}
static void fusion6StepGyro(FuxiFusion6 *st, float rx, float ry, float rz, uint64_t sampleTs, FuxiSpuFusionV3 *out)
{
    float dt_s = 0.01f;
    if (st->last_gyro_ts && sampleTs > st->last_gyro_ts) {
        uint64_t dt_ticks = sampleTs - st->last_gyro_ts;
        if (dt_ticks > 0 && dt_ticks < 19200000ULL) dt_s = (float)dt_ticks / 19200000.0f;
    }
    st->last_gyro_ts = sampleTs;
    if (!(dt_s == dt_s) || dt_s < 0.0005f) dt_s = 0.0005f;
    else if (dt_s > 0.05f) dt_s = 0.05f;
    float wx = rx, wy = ry, wz = rz;
    float gx, gy, gz;
    if (st->has_accel) {
        float a2 = st->last_ax * st->last_ax + st->last_ay * st->last_ay + st->last_az * st->last_az;
        if (a2 >= 0.36f && a2 <= 1.96f) {
            float inv = 1.0f / sqrtf(a2);
            float mx = st->last_ax * inv, my = st->last_ay * inv, mz = st->last_az * inv;
            fusion6Gravity(st->qx, st->qy, st->qz, st->qw, &gx, &gy, &gz);
            wx += 1.5f * (my * gz - mz * gy);
            wy += 1.5f * (mz * gx - mx * gz);
            wz += 1.5f * (mx * gy - my * gx);
        }
    }
    float qx = st->qx + 0.5f * dt_s * ( st->qw * wx + st->qy * wz - st->qz * wy);
    float qy = st->qy + 0.5f * dt_s * ( st->qw * wy + st->qz * wx - st->qx * wz);
    float qz = st->qz + 0.5f * dt_s * ( st->qw * wz + st->qx * wy - st->qy * wx);
    float qw = st->qw + 0.5f * dt_s * (-st->qx * wx - st->qy * wy - st->qz * wz);
    float qn = sqrtf(qx * qx + qy * qy + qz * qz + qw * qw);
    if (!(qn == qn) || qn < 1e-6f) {
        st->qx = 0.0f; st->qy = 0.0f; st->qz = 0.0f; st->qw = 1.0f;
    } else {
        st->qx = qx / qn; st->qy = qy / qn; st->qz = qz / qn; st->qw = qw / qn;
    }
    fusion6Gravity(st->qx, st->qy, st->qz, st->qw, &gx, &gy, &gz);
    memset(out, 0, sizeof *out);
    out->type = 3u;
    out->status = 0x0304u;  /* Init (0x100) | Gravity (0x4) | GyroCal (0x200) */
    out->client_id = ++st->seq;
    out->qx = st->qx; out->qy = st->qy; out->qz = st->qz; out->qw = st->qw;
    out->rx = rx; out->ry = ry; out->rz = rz;
    if (st->has_accel) {
        out->ax = st->last_ax - gx;
        out->ay = st->last_ay - gy;
        out->az = st->last_az - gz;
    }
    out->extra = 0.0;
}

static void setPeriod(uint64_t ms)
{
    if (ms == gPeriodMs) return;
    gPeriodMs = ms;
    dispatch_source_set_timer(gTimer, dispatch_time(DISPATCH_TIME_NOW, 0), ms * NSEC_PER_MSEC, ms * NSEC_PER_MSEC / 10);
}
static Ref makeEvent(int k)
{
    uint64_t ts = monoTs(k);
    if (k == kLight) return lightEvent(NULL, ts, gLight, 0);
    if (k == kAccel) return (gHaveAccel && accelEvent) ? accelEvent(NULL, ts, gLastAccel[0], gLastAccel[1], gLastAccel[2], 0) : NULL;
    if (k == kGyro)  return (gHaveGyro  && gyroEvent)  ? gyroEvent(NULL, ts, gLastGyro[0], gLastGyro[1], gLastGyro[2], 0) : NULL;
    if (k == kMag)   return (gHaveMag   && compassEvent) ? compassEvent(NULL, ts, gLastMag[0], gLastMag[1], gLastMag[2], 0) : NULL;
    if (k == kFusion) return gHaveFusion ? vendorEvent(NULL, ts, kPage[k], kUsage[k], 0, (const uint8_t *)&gLastFusion, sizeof gLastFusion, 0) : NULL;
    return gHaveReport ? vendorEvent(NULL, ts, kPage[k], kUsage[k], 0, gReport, sizeof gReport, 0) : NULL;
}
static void dispatchOne(int k, Ref e)
{
    if (!e) return;
    if (gService[k]) {
        if (eventSetInt) eventSetInt(e, 4u /* kIOHIDEventFieldIsBuiltIn */, 1);
        dispatchEvent(gService[k], e);
    }
    CFRelease(e);
}
static void send(int k)
{
    if (!gService[k]) return;
    dispatchOne(k, makeEvent(k));
}
static uint32_t activeInterval(int k)
{
    return (gReporting[k] && gPower[k]) ? gInterval[k] : 0;
}
static void updateDemand(void)
{
    const uint32_t wantCompass = minNonZero(activeInterval(kMotion), activeInterval(kMotion9));
    const uint32_t wantFusion = activeInterval(kFusion);
    const uint32_t wantAccel = minNonZero(activeInterval(kAccel), wantFusion);
    const uint32_t wantGyro = minNonZero(activeInterval(kGyro), wantFusion);
    const uint32_t wantMag = activeInterval(kMag);

    if (!gDemand && wantCompass) {
        FILE *f = fopen(kBiasPath, "rb");
        uint8_t b[SNS_COMPASS_PERSIST_BYTES];
        sns_compass_init(&gCompass);
        sns_compass_set_mode(&gCompass, SNS_COMPASS_MODE_FUSION);
        const bool ok = f && fread(b, 1, sizeof b, f) == sizeof b && !sns_compass_decode_persisted_bias(b, gSavedBias);
        if (ok) sns_compass_load_persisted_mag_bias(&gCompass, gSavedBias);
        if (f) fclose(f);
        gHaveReport = false;
        sdlog("[fuxi-sensord] compass on, %u us, saved bias %d", wantCompass, ok);
    } else if (gDemand && !wantCompass) {
        sdlog("[fuxi-sensord] compass off after %u reports", gReports);
    }
    if (wantFusion != gFusionDemand) {
        if (!wantFusion) {
            fusion6Reset(&gFusion6);
            gHaveFusion = false;
            sdlog("[fuxi-sensord] fusion6 off after %u reports", gFusionSent);
        } else {
            if (!gFusionDemand) fusion6Reset(&gFusion6);
            sdlog("[fuxi-sensord] fusion6 on, %u us", wantFusion);
        }
    }
    if (wantAccel != gAccelDemand || wantGyro != gGyroDemand || wantMag != gMagDemand) {
        sdlog("[fuxi-sensord] imu demand accel=%u gyro=%u mag=%u fusion=%u us", wantAccel, wantGyro, wantMag, wantFusion);
    }
    gDemand = wantCompass;
    gFusionDemand = wantFusion;
    gAccelDemand = wantAccel;
    gGyroDemand = wantGyro;
    gMagDemand = wantMag;
    setPeriod((gDemand || gAccelDemand || gGyroDemand || gMagDemand) ? 10 : 250);
}
static void onNotify(void *t, void *c, Ref s, uint32_t type, CFDictionaryRef p) {(void)t; (void)c; (void)s; (void)type; (void)p;}
static bool onSet(void *t, void *c, Ref s, CFStringRef key, CFTypeRef value)
{
    (void)c; (void)s;
    const int k = (int)(intptr_t)t;
    NSString *nsKey = (__bridge NSString *)key;
    static unsigned logged;
    if (logged++ < 60) {
        sdlog("[fuxi-sensord] %s set %s = %.60s", kName[k], nsKey.UTF8String,
              value ? [(__bridge id)value description].UTF8String : "(null)");
    }
    if (value) gProps[k][nsKey] = (__bridge id)value;
    else [gProps[k] removeObjectForKey:nsKey];

    const bool isInterval = CFEqual(key, CFSTR("ReportInterval")) ||
                            CFEqual(key, CFSTR("ReportIntervalUS")) ||
                            CFEqual(key, CFSTR("SensorPropertyReportInterval"));
    if (isInterval) {
        uint32_t us = 0;
        if (value && [(__bridge id)value isKindOfClass:NSNumber.class]) {
            us = normalizeIntervalUs([(__bridge NSNumber *)value longLongValue]);
        }
        gInterval[k] = us;
        if (k == kLight) {if (gLightSeen) send(kLight);} else updateDemand();
    } else if (CFEqual(key, CFSTR("BatchInterval")) && value && [(__bridge id)value isKindOfClass:NSNumber.class]) {
        uint32_t b = normalizeIntervalUs([(__bridge NSNumber *)value longLongValue]);
        if ((k == kMotion || k == kMotion9) && b && !gInterval[k]) {gInterval[k] = b; updateDemand();}
    } else if (CFEqual(key, CFSTR("SensorPropertyReportingState")) && value && [(__bridge id)value isKindOfClass:NSNumber.class]) {
        gReporting[k] = [(__bridge NSNumber *)value longLongValue] != 0;
        if (k != kLight) updateDemand();
    } else if (CFEqual(key, CFSTR("SensorPropertyPowerState")) && value && [(__bridge id)value isKindOfClass:NSNumber.class]) {
        gPower[k] = [(__bridge NSNumber *)value longLongValue] != 0;
        if (k != kLight) updateDemand();
    }
    return true;
}
static CFTypeRef onCopy(void *t, void *c, Ref s, CFStringRef key)
{
    (void)c; (void)s;
    const int k = (int)(intptr_t)t;
    id v = gProps[k][(__bridge NSString *)key];
    static NSMutableSet *asked;
    if (!asked) asked = [NSMutableSet set];
    NSString *line = [NSString stringWithFormat:@"%s asks %@", kName[k], (__bridge NSString *)key];
    if (!v && asked.count < 60 && ![asked containsObject:line]) {[asked addObject:line]; sdlog("[fuxi-sensord] %s: none", line.UTF8String);}
    return v ? CFBridgingRetain(v) : NULL;
}
static Ref onEvent(void *t, void *c, Ref s, uint32_t type, Ref m, uint32_t o)
{
    (void)c; (void)s; (void)m; (void)o;
    const int k = (int)(intptr_t)t;
    uint32_t want = 1u;
    if (k == kLight) want = 12u;
    else if (k == kAccel) want = 13u;
    else if (k == kGyro) want = 20u;
    else if (k == kMag) want = 21u;
    return type == want ? makeEvent(k) : NULL;
}
static int onOutput(void *t, void *c, Ref s, Ref e) {(void)t; (void)c; (void)s; (void)e; return kIOReturnUnsupported;}
static Ref onMatching(void *t, void *c, Ref s, CFDictionaryRef m) {(void)c; (void)s; (void)m; return makeEvent((int)(intptr_t)t);}
static const Callbacks kCallbacks = {2, onNotify, onSet, onCopy, onEvent, onOutput, onMatching};

static bool openKernel(void)
{
    NSDictionary *match = @{@"IOPropertyMatch": @{@"Product": @"Pagani Orientation"}, @"IOProviderClass": @"IOHIDDevice"};
    static time_t next;
    if (time(NULL) < next) return false;
    next = time(NULL) + 10;
    io_service_t s = IOServiceGetMatchingService(0, (CFDictionaryRef)CFBridgingRetain(match));
    if (!s) return false;
    const kern_return_t r = IOServiceOpen(s, mach_task_self(), 0x61736864 /* 'ashd' */, &gConnect);
    IOObjectRelease(s);
    static unsigned logged;
    if (logged++ < 5) sdlog("[fuxi-sensord] kernel link %#x", r);
    return r == 0;
}
static void saveBias(void)
{
    int32_t b[3];
    uint8_t out[SNS_COMPASS_PERSIST_BYTES];
    const uint64_t t = clock_gettime_nsec_np(CLOCK_MONOTONIC) / NSEC_PER_SEC;
    if (t < gSavedAt + 10) return;
    gSavedAt = t;
    if (sns_compass_get_persistable_bias(&gCompass, b) || sns_compass_bias_drift_mut(b, gSavedBias) < 2000u || sns_compass_encode_persisted_bias(b, out)) return;
    FILE *f = fopen(kBiasPath, "wb");
    if (!f) return;
    if (fwrite(out, 1, sizeof out, f) == sizeof out) memcpy(gSavedBias, b, sizeof b);
    fclose(f);
}
static void poll(void)
{
    static Poll p;
    if (!gConnect && !openKernel()) return;
    const bool anyStream = gDemand || gAccelDemand || gGyroDemand || gMagDemand;
    const uint32_t wantAccelDirect = activeInterval(kAccel);
    const uint32_t wantGyroDirect = activeInterval(kGyro);
    const uint32_t wantMagDirect = activeInterval(kMag);
    bool compassFresh = false;

    for (int pass = 0; pass < 4; ++pass) {
        const uint32_t in[5] = {gDemand, gCursor, gAccelDemand, gGyroDemand, gMagDemand};
        size_t n = sizeof p;
        const kern_return_t r = IOConnectCallStructMethod(gConnect, 7, in, sizeof in, &p, &n);
        static unsigned failed;
        if (r || n < 16) {if (failed++ < 5) sdlog("[fuxi-sensord] poll %#x", r); return;}
        gCursor = p.cursor;
        if (pass == 0) {
            const uint64_t t = clock_gettime_nsec_np(CLOCK_MONOTONIC) / NSEC_PER_MSEC;
            if (p.lightCount && (p.lightCount != gLightSeen || t - gLightAt >= 1000)) {   // the sensor reports changes; CoreBrightness's filter wants a rate
                static unsigned logged;
                if (p.light != gLight && logged++ < 20) printf("[fuxi-sensord] light %u\n", p.light);
                gLight = p.light; gLightSeen = p.lightCount; gLightAt = t;
                send(kLight);
            }
        }
        if (!anyStream) break;
        for (uint32_t i = 0; i < p.count && 16 + (i + 1) * sizeof(Sample) <= n; ++i) {
            const Sample *s = &p.s[i];
            int32_t heading = 0;
            switch (s->type) {
            case 1: {
                double ax = (double)s->v[0] / 65536.0;
                double ay = (double)s->v[1] / 65536.0;
                double az = (double)s->v[2] / 65536.0;
                gLastAccel[0] = ax; gLastAccel[1] = ay; gLastAccel[2] = az;
                gHaveAccel = true;
                if (gFusionDemand) fusion6FeedAccel(&gFusion6, (float)ax, (float)ay, (float)az);
                if (wantAccelDirect && gService[kAccel] && accelEvent) {
                    dispatchOne(kAccel, accelEvent(NULL, monoTs(kAccel), ax, ay, az, 0));
                    if (++gAccelSent == 1) sdlog("[fuxi-sensord] first accel dispatched (%.3f %.3f %.3f)", ax, ay, az);
                }
                if (gDemand) {
                    sns_compass_set_accel(&gCompass, s->v);
                    if (!sns_compass_build_report(&gCompass, gReport, &heading)) compassFresh = true;
                }
                break;
            }
            case 2: {
                double rx = (double)s->v[0] / 65536.0;
                double ry = (double)s->v[1] / 65536.0;
                double rz = (double)s->v[2] / 65536.0;
                gLastGyro[0] = rx; gLastGyro[1] = ry; gLastGyro[2] = rz;
                gHaveGyro = true;
                if (wantGyroDirect && gService[kGyro] && gyroEvent) {
                    dispatchOne(kGyro, gyroEvent(NULL, monoTs(kGyro), rx, ry, rz, 0));
                    if (++gGyroSent == 1) sdlog("[fuxi-sensord] first gyro dispatched (%.3f %.3f %.3f)", rx, ry, rz);
                }
                if (gFusionDemand && gService[kFusion] && vendorEvent) {
                    fusion6StepGyro(&gFusion6, (float)rx, (float)ry, (float)rz, s->ts, &gLastFusion);
                    gHaveFusion = true;
                    dispatchOne(kFusion, vendorEvent(NULL, monoTs(kFusion), kPage[kFusion], kUsage[kFusion], 0,
                                                     (const uint8_t *)&gLastFusion, sizeof gLastFusion, 0));
                    if (++gFusionSent == 1) {
                        sdlog("[fuxi-sensord] first fusion6 dispatched q=(%.3f %.3f %.3f %.3f)",
                              (double)gLastFusion.qx, (double)gLastFusion.qy, (double)gLastFusion.qz, (double)gLastFusion.qw);
                    }
                }
                if (gDemand) sns_compass_set_gyro_ts(&gCompass, s->v, s->ts);
                break;
            }
            case 3: {
                double mx = (double)s->v[0] / 65536.0;
                double my = (double)s->v[1] / 65536.0;
                double mz = (double)s->v[2] / 65536.0;
                gLastMag[0] = mx; gLastMag[1] = my; gLastMag[2] = mz;
                gHaveMag = true;
                if (wantMagDirect && gService[kMag] && compassEvent) {
                    dispatchOne(kMag, compassEvent(NULL, monoTs(kMag), mx, my, mz, 0));
                    if (++gMagSent == 1) sdlog("[fuxi-sensord] first mag dispatched (%.1f %.1f %.1f)", mx, my, mz);
                }
                if (gDemand) sns_compass_set_mag(&gCompass, s->v, s->acc);
                break;
            }
            case 4: if (gDemand) sns_compass_set_mag_cal(&gCompass, s->v, s->acc); break;
            case 5: if (gDemand) sns_compass_set_rotv(&gCompass, (const uint32_t *)s->v, s->acc); break;
            default: break;
            }
        }
        if (p.count < 64) break;
    }
    if (!compassFresh) return;
    gHaveReport = true;
    if (activeInterval(kMotion)) send(kMotion);
    if (activeInterval(kMotion9)) send(kMotion9);
    if (++gReports % 250 == 1)
        printf("[fuxi-sensord] heading %d.%d mag %d raw %d %d %d bias src %d (%d %d %d) cal %d disturbed %d\n", gCompass.last_heading_mdeg / 1000,
               gCompass.last_heading_mdeg / 100 % 10, gCompass.last_mag_heading_mdeg / 1000, gCompass.mag_raw[0] >> 16, gCompass.mag_raw[1] >> 16,
               gCompass.mag_raw[2] >> 16, gCompass.active_bias_src, gCompass.active_bias[0] >> 16, gCompass.active_bias[1] >> 16,
               gCompass.active_bias[2] >> 16, gCompass.mag_cal_acc, gCompass.mag_disturbed);
    saveBias();
}
static void onReset(void *t, void *c, Ref client)
{
    (void)t; (void)c; (void)client;
    printf("[fuxi-sensord] HID server restarted\n");
    exit(0);   // launchd starts the job again, and the services with it
}
static void publish(void)
{
    if (!gClient) {
        gClient = clientCreate(NULL, 1 /* monitor */, NULL);
        if (!gClient) return;
        clientReset(gClient, onReset, NULL, NULL);
        clientQueue(gClient, gQueue);
        if (clientActivate) clientActivate(gClient);
    }
    bool all = true;
    for (int k = 0; k < kServices; ++k) {
        if (gService[k]) continue;
        gReporting[k] = true;
        gPower[k] = true;
        gProps[k] = [@{@"PrimaryUsagePage": @(kPage[k]), @"PrimaryUsage": @(kUsage[k]),
                       @"DeviceUsagePage": @(kPage[k]), @"DeviceUsage": @(kUsage[k]),
                       @"Built-In": @YES, @"HIDDefaultBehavior": @YES,
                       @"DeviceUsagePairs": @[@{@"DeviceUsagePage": @(kPage[k]), @"DeviceUsage": @(kUsage[k])}],
                       @"Transport": @"SPU",
                       @"Product": [NSString stringWithFormat:@"Fuxi %s", kName[k]], @"VendorID": @0, @"ProductID": @(0x200 + k),
                       @"ReportInterval": @0, @"BatchInterval": @0} mutableCopy];
        if (k == kLight) {
            gProps[k][@"Orientation"] = @1;
            gProps[k][@"Placement"] = @1;
            gProps[k][@"SensorLocation"] = @1;
        }
        gService[k] = serviceCreate(gClient, (__bridge CFDictionaryRef)gProps[k], &kCallbacks, (void *)(intptr_t)k, NULL);
        static unsigned logged;
        if (gService[k] || logged++ < 14) sdlog("[fuxi-sensord] service %s (%#x/%#x) %s", kName[k], kPage[k], kUsage[k], gService[k] ? "up" : "refused");
        all = all && gService[k];
    }
    if (!all) return;
    dispatch_source_set_event_handler(gTimer, ^{@autoreleasepool {poll();}});
    setPeriod(250);
}
static void askBrightness(void)
{
    dlopen("/System/Library/PrivateFrameworks/CoreBrightness.framework/CoreBrightness", RTLD_NOW);
    id c = [NSClassFromString(@"BrightnessSystemClient") new];
    for (NSString *key in @[@"BLControlAlsSupported", @"DisplayBrightnessAuto"]) {
        SEL s = NSSelectorFromString(@"copyPropertyForKey:");
        if (![c respondsToSelector:s]) break;
        CFTypeRef (*copy)(id, SEL, id) = (CFTypeRef (*)(id, SEL, id))[c methodForSelector:s];
        id v = CFBridgingRelease(copy(c, s, key));
        printf("[fuxi-sensord] %s = %.60s\n", key.UTF8String, [v description].UTF8String ?: "none");
    }
}
typedef struct {
    uint32_t version, seq, valid, status, tech_mask;
    uint32_t sv_reported, sv_tracked, sv_used, max_snr_x10, has_alt;
    uint64_t utc_ms, lat_bits, lon_bits;
    uint32_t hacc_bits, alt_bits, vacc_bits, speed_bits, heading_bits, reserved;
} FuxiGnssFix;

typedef struct { double latitude; double longitude; } FuxiCoord2D;
static dispatch_source_t gGnssTimer;

static void gnssBridgeStart(void)
{
    dispatch_queue_t q = dispatch_queue_create("org.unixnu.fuxi.gnss", DISPATCH_QUEUE_SERIAL);
    gGnssTimer = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, q);
    __block io_service_t gnssSvc = 0;
    __block uint32_t lastSeq = 0;
    __block uint32_t fedCount = 0;
    __block bool svLogged = false;
    __block id simMgr = nil;
    __block bool simStarted = false;
    dispatch_source_set_timer(gGnssTimer, dispatch_time(DISPATCH_TIME_NOW, 15 * NSEC_PER_SEC), 1 * NSEC_PER_SEC, 200 * NSEC_PER_MSEC);
    dispatch_source_set_event_handler(gGnssTimer, ^{@autoreleasepool {
        if (!gnssSvc) {
            gnssSvc = IOServiceGetMatchingService(0, IOServiceNameMatching("FuxiGnss"));
            if (!gnssSvc) return;
            sdlog("[fuxi-sensord] gnss: connected to FuxiGnss IOService");
            dlopen("/System/Library/Frameworks/CoreLocation.framework/CoreLocation", RTLD_NOW);
            Class simCls = NSClassFromString(@"CLSimulationManager");
            if (simCls) simMgr = [simCls new];
            if (simMgr) {
                SEL setDeliv = NSSelectorFromString(@"setLocationDeliveryBehavior:");
                if ([simMgr respondsToSelector:setDeliv]) ((void (*)(id, SEL, uint8_t))objc_msgSend)(simMgr, setDeliv, 2);
                SEL setRep = NSSelectorFromString(@"setLocationRepeatBehavior:");
                if ([simMgr respondsToSelector:setRep]) ((void (*)(id, SEL, uint8_t))objc_msgSend)(simMgr, setRep, 0);
                sdlog("[fuxi-sensord] gnss: CLSimulationManager ready");
            }
        }
        CFTypeRef prop = IORegistryEntryCreateCFProperty(gnssSvc, CFSTR("fuxi-gnss-fix"), kCFAllocatorDefault, 0);
        if (!prop) return;
        if (CFGetTypeID(prop) != CFDataGetTypeID() || CFDataGetLength((CFDataRef)prop) != (CFIndex)sizeof(FuxiGnssFix)) {
            CFRelease(prop);
            return;
        }
        FuxiGnssFix fix;
        CFDataGetBytes((CFDataRef)prop, CFRangeMake(0, sizeof fix), (UInt8 *)&fix);
        CFRelease(prop);
        if (fix.seq == lastSeq) return;
        lastSeq = fix.seq;
        if (!svLogged && fix.sv_reported > 0) {
            svLogged = true;
            sdlog("[fuxi-sensord] gnss: SV stream active (trk=%u/%u max_snr=%u.%u)",
                  fix.sv_tracked, fix.sv_reported, fix.max_snr_x10 / 10u, fix.max_snr_x10 % 10u);
        }
        if (!fix.valid) return;
        if (!simMgr) {
            dlopen("/System/Library/Frameworks/CoreLocation.framework/CoreLocation", RTLD_NOW);
            Class simCls = NSClassFromString(@"CLSimulationManager");
            if (simCls) simMgr = [simCls new];
            if (!simMgr) {
                static bool warned = false;
                if (!warned) { warned = true; sdlog("[fuxi-sensord] gnss: CLSimulationManager unavailable"); }
                return;
            }
            SEL setDeliv = NSSelectorFromString(@"setLocationDeliveryBehavior:");
            if ([simMgr respondsToSelector:setDeliv]) ((void (*)(id, SEL, uint8_t))objc_msgSend)(simMgr, setDeliv, 2);
            SEL setRep = NSSelectorFromString(@"setLocationRepeatBehavior:");
            if ([simMgr respondsToSelector:setRep]) ((void (*)(id, SEL, uint8_t))objc_msgSend)(simMgr, setRep, 0);
        }
        Class locCls = NSClassFromString(@"CLLocation");
        if (!locCls) return;
        double lat = 0, lon = 0;
        float hacc = 10.0f, alt = 0.0f, vacc = -1.0f, speed = -1.0f, heading = -1.0f;
        memcpy(&lat, &fix.lat_bits, sizeof lat);
        memcpy(&lon, &fix.lon_bits, sizeof lon);
        if (fix.hacc_bits) memcpy(&hacc, &fix.hacc_bits, sizeof hacc);
        if (fix.has_alt) {
            memcpy(&alt, &fix.alt_bits, sizeof alt);
            if (fix.vacc_bits) memcpy(&vacc, &fix.vacc_bits, sizeof vacc);
            else vacc = 10.0f;
        }
        if (fix.speed_bits) memcpy(&speed, &fix.speed_bits, sizeof speed);
        if (fix.heading_bits) memcpy(&heading, &fix.heading_bits, sizeof heading);
        FuxiCoord2D coord = {lat, lon};
        NSDate *ts = fix.utc_ms ? [NSDate dateWithTimeIntervalSince1970:(double)fix.utc_ms / 1000.0] : [NSDate date];
        SEL initSel = NSSelectorFromString(@"initWithCoordinate:altitude:horizontalAccuracy:verticalAccuracy:course:speed:timestamp:");
        id loc = ((id (*)(id, SEL, FuxiCoord2D, double, double, double, double, double, id))objc_msgSend)(
            [locCls alloc], initSel, coord, (double)alt, (double)hacc, (double)vacc, (double)heading, (double)speed, ts);
        if (!loc) return;
        SEL clrSel = NSSelectorFromString(@"clearSimulatedLocations");
        SEL appSel = NSSelectorFromString(@"appendSimulatedLocation:");
        SEL startSel = NSSelectorFromString(@"startLocationSimulation");
        SEL flushSel = NSSelectorFromString(@"flush");
        if ([simMgr respondsToSelector:clrSel]) ((void (*)(id, SEL))objc_msgSend)(simMgr, clrSel);
        if ([simMgr respondsToSelector:appSel]) ((void (*)(id, SEL, id))objc_msgSend)(simMgr, appSel, loc);
        if (!simStarted && [simMgr respondsToSelector:startSel]) {
            ((void (*)(id, SEL))objc_msgSend)(simMgr, startSel);
            simStarted = true;
        }
        if ([simMgr respondsToSelector:flushSel]) ((void (*)(id, SEL))objc_msgSend)(simMgr, flushSel);
        if (++fedCount <= 5 || fedCount % 30 == 0) {
            /* NEVER print raw lat/lon coordinates! */
            sdlog("[fuxi-sensord] gnss->CoreLocation fix #%u seq=%u sv_used=%u hacc=%.1fm",
                  fedCount, fix.seq, fix.sv_used, (double)hacc);
        }
    }});
    dispatch_activate(gGnssTimer);
}

void fxSensorsStart(void)
{
    if (!gSensordLog) gSensordLog = os_log_create("org.unixnu.fuxi.sensord", "sensors");
    gnssBridgeStart();
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 40 * NSEC_PER_SEC), dispatch_get_global_queue(0, 0), ^{@autoreleasepool {askBrightness();}});
    void *h = dlopen("/System/Library/Frameworks/IOKit.framework/IOKit", RTLD_NOW);
#define SYM(v, n) *(void **)&v = h ? dlsym(h, n) : NULL
    SYM(clientCreate, "IOHIDEventSystemClientCreateWithType");
    SYM(clientQueue, "IOHIDEventSystemClientSetDispatchQueue");
    SYM(clientActivate, "IOHIDEventSystemClientActivate");
    SYM(clientReset, "IOHIDEventSystemClientRegisterResetCallback");
    SYM(serviceCreate, "IOHIDVirtualServiceClientCreateWithCallbacks");
    SYM(dispatchEvent, "IOHIDVirtualServiceClientDispatchEvent");
    SYM(lightEvent, "IOHIDEventCreateAmbientLightSensorEvent");
    SYM(accelEvent, "IOHIDEventCreateAccelerometerEvent");
    SYM(gyroEvent, "IOHIDEventCreateGyroEvent");
    SYM(compassEvent, "IOHIDEventCreateCompassEvent");
    SYM(vendorEvent, "IOHIDEventCreateVendorDefinedEvent");
    SYM(eventSetInt, "IOHIDEventSetIntegerValue");
#undef SYM
    fusion6Reset(&gFusion6);
    const bool ok = clientCreate && clientQueue && clientReset && serviceCreate && dispatchEvent && lightEvent && vendorEvent;
    sdlog("[fuxi-sensord] start, HID=%d accel=%d gyro=%d mag=%d setInt=%d",
          ok, accelEvent != NULL, gyroEvent != NULL, compassEvent != NULL, eventSetInt != NULL);
    if (!ok) return;
    gQueue = dispatch_queue_create("org.unixnu.fuxi.sensord", DISPATCH_QUEUE_SERIAL);
    gTimer = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, gQueue);
    dispatch_source_set_event_handler(gTimer, ^{@autoreleasepool {publish();}});
    setPeriod(1000);
    dispatch_activate(gTimer);
}

#ifdef FUXI_SENSORD_STANDALONE
/* Ensure bluetoothd / audioaccessoryd / sharingd do not stay stuck in
 * BYSetupAssistantNeedsToRun()==true / buddyHasNotCompleted==true on persistent
 * Data volumes seeded without ForceNoBuddy / SetupLastExit. */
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

static bool bootArgWantsSetup(void)
{
    char bootargs[1024] = {0};
    size_t len = sizeof(bootargs) - 1;
    if (sysctlbyname("kern.bootargs", bootargs, &len, NULL, 0) != 0) return false;
    return strstr(bootargs, "setup=1") != NULL || strstr(bootargs, "data-reset=2") != NULL;
}

static void syncPurpleBuddyPrefs(NSDate *exitDate)
{
    const CFStringRef domain = CFSTR("com.apple.purplebuddy");
    const CFStringRef users[2] = {CFSTR("mobile"), kCFPreferencesCurrentUser};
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

static void ensurePurpleBuddyComplete(void)
{
    if (bootArgWantsSetup()) {
        sdlog("[fuxi-buddy] skipped (setup=1 boot-arg)");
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
    sdlog("[fuxi-buddy] ensure updated=%d needsToRun before=%d after=%d",
          needsUpdate || before == 1, before, after);
    /* Re-post once after cfprefsd and bluetoothd have registered their setupdone listeners. */
    const int delays[2] = {15, 50};
    for (int i = 0; i < 2; i++) {
        int sec = delays[i];
        dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)sec * NSEC_PER_SEC),
                       dispatch_get_global_queue(0, 0), ^{@autoreleasepool {
            syncPurpleBuddyPrefs(exitDate);
            notify_post("com.apple.purplebuddy.setupdone");
            sdlog("[fuxi-buddy] recheck t=%ds needsToRun=%d", sec, queryBuddyNeedsToRun());
        }});
    }
}

int main(void)
{
    @autoreleasepool {
        setvbuf(stdout, NULL, _IOLBF, 0);
        gSensordLog = os_log_create("org.unixnu.fuxi.sensord", "sensors");
        ensurePurpleBuddyComplete();
        fxSensorsStart();
        dispatch_main();
    }
    return 0;
}
#endif
