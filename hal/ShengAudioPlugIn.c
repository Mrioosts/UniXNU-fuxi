/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Standard CoreAudio AudioServerPlugIn driver (ShengAudio.driver) for fuxi iOS 27 (arm64e).
 *
 * Connects to the kernel's ShengAudio IOService (package/ShengAudioService.cpp / AudioProbe.cpp)
 * over the shared-memory contract in package/ShengAudioAbi.h:
 * - Maps control page (memory type 0), 65536-frame stereo int16 playback ring (type 1), and
 *   65536-frame mono int16 capture ring (type 2).
 * - Patches CoreAudio's hardcoded 24 MHz host clock constant to Qualcomm's 19.2 MHz timer via
 *   ShengAudioSetHostClock (stripping PAC on arm64e before decoding instructions).
 * - Locks its own Mach-O segments in RAM (mlock) to prevent real-time IO thread page faults.
 * - Exposes a standard Thunderbolt-transport HAL device with Raw clock algorithm, 65536-frame
 *   zero-timestamp period, dynamic safety offset from ctl->lead_frames, stereo 48 kHz Float32
 *   output stream + master volume & mute controls, and mono 48 kHz Float32 input stream. */

#include <CoreFoundation/CoreFoundation.h>
#include <CoreFoundation/CFPlugInCOM.h>
#include <dispatch/dispatch.h>
#include <dlfcn.h>
#include <mach-o/loader.h>
#include <mach/mach.h>
#include <mach/mach_time.h>
#include <mach/thread_info.h>
#include <mach/thread_policy.h>
#include <math.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <unistd.h>

#if defined(__has_include)
#if __has_include(<ptrauth.h>)
#include <ptrauth.h>
#endif
#endif

#include "../package/ShengAudioAbi.h"
#include "ShengAudioHalMath.h"

/* ---- Standard Apple CoreAudio AudioServerPlugIn ABI definitions (self-contained for iphoneos SDK) ---- */

typedef uint32_t AudioObjectID;
typedef uint32_t AudioClassID;
typedef uint32_t AudioObjectPropertySelector;
typedef uint32_t AudioObjectPropertyScope;
typedef uint32_t AudioObjectPropertyElement;

typedef struct AudioObjectPropertyAddress {
    AudioObjectPropertySelector mSelector;
    AudioObjectPropertyScope mScope;
    AudioObjectPropertyElement mElement;
} AudioObjectPropertyAddress;

typedef struct AudioValueRange {
    Float64 mMinimum;
    Float64 mMaximum;
} AudioValueRange;

typedef struct AudioStreamBasicDescription {
    Float64 mSampleRate;
    UInt32 mFormatID;
    UInt32 mFormatFlags;
    UInt32 mBytesPerPacket;
    UInt32 mFramesPerPacket;
    UInt32 mBytesPerFrame;
    UInt32 mChannelsPerFrame;
    UInt32 mBitsPerChannel;
    UInt32 mReserved;
} AudioStreamBasicDescription;

typedef struct AudioStreamRangedDescription {
    AudioStreamBasicDescription mFormat;
    AudioValueRange mSampleRateRange;
} AudioStreamRangedDescription;

typedef struct AudioChannelDescription {
    UInt32 mChannelLabel;
    UInt32 mChannelFlags;
    Float32 mCoordinates[3];
} AudioChannelDescription;

typedef struct AudioChannelLayout {
    UInt32 mChannelLayoutTag;
    UInt32 mChannelBitmap;
    UInt32 mNumberChannelDescriptions;
    AudioChannelDescription mChannelDescriptions[1];
} AudioChannelLayout;

typedef struct SMPTETime {
    SInt16 mSubframes;
    SInt16 mSubframeDivisor;
    UInt32 mCounter;
    UInt32 mType;
    UInt32 mFlags;
    SInt16 mHours;
    SInt16 mMinutes;
    SInt16 mSeconds;
    SInt16 mFrames;
} SMPTETime;

typedef struct AudioTimeStamp {
    Float64 mSampleTime;
    UInt64 mHostTime;
    Float64 mRateScalar;
    UInt64 mWordClockTime;
    SMPTETime mSMPTETime;
    UInt32 mFlags;
    UInt32 mReserved;
} AudioTimeStamp;

typedef struct AudioServerPlugInClientInfo {
    UInt32 mClientID;
    pid_t mProcessID;
    Boolean mIsNativeEndian;
    CFStringRef mBundleID;
} AudioServerPlugInClientInfo;

typedef struct AudioServerPlugInIOCycleInfo {
    UInt64 mIOCycleCounter;
    UInt32 mNominalIOBufferFrameSize;
    AudioTimeStamp mCurrentTime;
    AudioTimeStamp mInputTime;
    AudioTimeStamp mOutputTime;
    Float64 mMainHostTicksPerFrame;
    Float64 mPlaybackLatency;
    Float64 mInputLatency;
} AudioServerPlugInIOCycleInfo;

typedef struct AudioServerPlugInHostInterface AudioServerPlugInHostInterface;
typedef const AudioServerPlugInHostInterface *AudioServerPlugInHostRef;

struct AudioServerPlugInHostInterface {
    OSStatus (*PropertiesChanged)(AudioServerPlugInHostRef inHost, AudioObjectID inObjectID,
                                  UInt32 inNumberAddresses, const AudioObjectPropertyAddress *inAddresses);
    OSStatus (*CopyFromStorage)(AudioServerPlugInHostRef inHost, CFStringRef inKey, CFPropertyListRef *outData);
    OSStatus (*WriteToStorage)(AudioServerPlugInHostRef inHost, CFStringRef inKey, CFPropertyListRef inData);
    OSStatus (*DeleteFromStorage)(AudioServerPlugInHostRef inHost, CFStringRef inKey);
    OSStatus (*RequestDeviceConfigurationChange)(AudioServerPlugInHostRef inHost, AudioObjectID inDeviceObjectID,
                                                 UInt64 inChangeAction, void *inChangeInfo);
};

typedef struct AudioServerPlugInDriverInterface AudioServerPlugInDriverInterface;
typedef AudioServerPlugInDriverInterface **AudioServerPlugInDriverRef;

struct AudioServerPlugInDriverInterface {
    IUNKNOWN_C_GUTS;
    OSStatus (*Initialize)(AudioServerPlugInDriverRef inDriver, AudioServerPlugInHostRef inHost);
    OSStatus (*CreateDevice)(AudioServerPlugInDriverRef inDriver, CFDictionaryRef inDescription,
                             const AudioServerPlugInClientInfo *inClientInfo, AudioObjectID *outDeviceObjectID);
    OSStatus (*DestroyDevice)(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID);
    OSStatus (*AddDeviceClient)(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID,
                                const AudioServerPlugInClientInfo *inClientInfo);
    OSStatus (*RemoveDeviceClient)(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID,
                                   const AudioServerPlugInClientInfo *inClientInfo);
    OSStatus (*PerformDeviceConfigurationChange)(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID,
                                                 UInt64 inChangeAction, void *inChangeInfo);
    OSStatus (*AbortDeviceConfigurationChange)(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID,
                                               UInt64 inChangeAction, void *inChangeInfo);
    Boolean (*HasProperty)(AudioServerPlugInDriverRef inDriver, AudioObjectID inObjectID, pid_t inClientProcessID,
                           const AudioObjectPropertyAddress *inAddress);
    OSStatus (*IsPropertySettable)(AudioServerPlugInDriverRef inDriver, AudioObjectID inObjectID, pid_t inClientProcessID,
                                   const AudioObjectPropertyAddress *inAddress, Boolean *outIsSettable);
    OSStatus (*GetPropertyDataSize)(AudioServerPlugInDriverRef inDriver, AudioObjectID inObjectID, pid_t inClientProcessID,
                                    const AudioObjectPropertyAddress *inAddress, UInt32 inQualifierDataSize,
                                    const void *inQualifierData, UInt32 *outDataSize);
    OSStatus (*GetPropertyData)(AudioServerPlugInDriverRef inDriver, AudioObjectID inObjectID, pid_t inClientProcessID,
                                const AudioObjectPropertyAddress *inAddress, UInt32 inQualifierDataSize,
                                const void *inQualifierData, UInt32 inDataSize, UInt32 *outDataSize, void *outData);
    OSStatus (*SetPropertyData)(AudioServerPlugInDriverRef inDriver, AudioObjectID inObjectID, pid_t inClientProcessID,
                                const AudioObjectPropertyAddress *inAddress, UInt32 inQualifierDataSize,
                                const void *inQualifierData, UInt32 inDataSize, const void *inData);
    OSStatus (*StartIO)(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID, UInt32 inClientID);
    OSStatus (*StopIO)(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID, UInt32 inClientID);
    OSStatus (*GetZeroTimeStamp)(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID, UInt32 inClientID,
                                 Float64 *outSampleTime, UInt64 *outHostTime, UInt64 *outSeed);
    OSStatus (*WillDoIOOperation)(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID, UInt32 inClientID,
                                  UInt32 inOperationID, Boolean *outWillDo, Boolean *outWillDoInPlace);
    OSStatus (*BeginIOOperation)(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID, UInt32 inClientID,
                                 UInt32 inOperationID, UInt32 inIOBufferFrameSize,
                                 const AudioServerPlugInIOCycleInfo *inIOCycleInfo);
    OSStatus (*DoIOOperation)(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID,
                              AudioObjectID inStreamObjectID, UInt32 inClientID, UInt32 inOperationID,
                              UInt32 inIOBufferFrameSize, const AudioServerPlugInIOCycleInfo *inIOCycleInfo,
                              void *ioMainBuffer, void *ioSecondaryBuffer);
    OSStatus (*EndIOOperation)(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID, UInt32 inClientID,
                               UInt32 inOperationID, UInt32 inIOBufferFrameSize,
                               const AudioServerPlugInIOCycleInfo *inIOCycleInfo);
};

/* CoreAudio status codes & FourCC constants */
enum {
    kAudioHardwareNoError = 0,
    kAudioHardwareUnspecifiedError = 0x77686174,       /* 'what' */
    kAudioHardwareUnknownPropertyError = 0x77686f3f,   /* 'who?' */
    kAudioHardwareBadPropertySizeError = 0x2173697a,   /* '!siz' */
    kAudioHardwareIllegalOperationError = 0x6e6f7065,  /* 'nope' */
    kAudioHardwareBadObjectError = 0x216f626a,         /* '!obj' */
    kAudioHardwareBadDeviceError = 0x21646576,         /* '!dev' */
    kAudioHardwareUnsupportedOperationError = 0x756e6f70, /* 'unop' */
    kAudioDeviceUnsupportedFormatError = 0x21646174,   /* '!dat' */

    /* Object IDs */
    kAudioObjectUnknown = 0,
    kAudioObjectPlugInObject = 1,
    kObjDevice = 2,
    kObjStreamOutput = 3,
    kObjVolumeOutput = 4,
    kObjMuteOutput = 5,
    kObjStreamInput = 6,

    /* Class IDs */
    kAudioObjectClassID = 0x616f626a,                  /* 'aobj' */
    kAudioPlugInClassID = 0x61706c67,                  /* 'aplg' */
    kAudioDeviceClassID = 0x61646576,                  /* 'adev' */
    kAudioStreamClassID = 0x61737472,                  /* 'astr' */
    kAudioControlClassID = 0x6163746c,                 /* 'actl' */
    kAudioLevelControlClassID = 0x6c65766c,            /* 'levl' */
    kAudioVolumeControlClassID = 0x766c6d65,           /* 'vlme' */
    kAudioBooleanControlClassID = 0x746f676c,          /* 'togl' */
    kAudioMuteControlClassID = 0x6d757465,             /* 'mute' */

    /* Scopes & Elements */
    kAudioObjectPropertyScopeGlobal = 0x676c6f62,      /* 'glob' */
    kAudioObjectPropertyScopeInput = 0x696e7074,       /* 'inpt' */
    kAudioObjectPropertyScopeOutput = 0x6f757470,      /* 'outp' */
    kAudioObjectPropertyScopeWildcard = 0x2a2a2a2a,    /* '****' */
    kAudioObjectPropertyElementMain = 0,
    kAudioObjectPropertyElementWildcard = 0xffffffffu,

    /* Common AudioObject properties */
    kAudioObjectPropertyBaseClass = 0x62636c73,        /* 'bcls' */
    kAudioObjectPropertyClass = 0x636c6173,            /* 'clas' */
    kAudioObjectPropertyOwner = 0x73746476,            /* 'stdv' */
    kAudioObjectPropertyName = 0x6c6e616d,             /* 'lnam' */
    kAudioObjectPropertyManufacturer = 0x6c6d616b,     /* 'lmak' */
    kAudioObjectPropertyOwnedObjects = 0x6f776e64,     /* 'ownd' */
    kAudioObjectPropertyIdentify = 0x6964656e,         /* 'iden' */
    kAudioObjectPropertyControlList = 0x6374726c,      /* 'ctrl' */

    /* PlugIn properties */
    kAudioPlugInPropertyDeviceList = 0x64657623,       /* 'dev#' */
    kAudioPlugInPropertyTranslateUIDToDevice = 0x75696464, /* 'uidd' */
    kAudioPlugInPropertyBoxList = 0x626f7823,          /* 'box#' */
    kAudioPlugInPropertyClockDeviceList = 0x636c6b23,  /* 'clk#' */
    kAudioPlugInPropertyResourceBundle = 0x72737263,   /* 'rsrc' */

    /* Device properties */
    kAudioDevicePropertyDeviceUID = 0x75696420,        /* 'uid ' */
    kAudioDevicePropertyModelUID = 0x6d756964,         /* 'muid' */
    kAudioDevicePropertyTransportType = 0x7472616e,    /* 'tran' */
    kAudioDevicePropertyRelatedDevices = 0x616b696e,   /* 'akin' */
    kAudioDevicePropertyClockDomain = 0x636c6b64,      /* 'clkd' */
    kAudioDevicePropertyDeviceIsAlive = 0x6c69766e,    /* 'livn' */
    kAudioDevicePropertyDeviceIsRunning = 0x676f696e,  /* 'goin' */
    kAudioDevicePropertyDeviceCanBeDefaultDevice = 0x64666c74,       /* 'dflt' */
    kAudioDevicePropertyDeviceCanBeDefaultSystemDevice = 0x73666c74, /* 'sflt' */
    kAudioDevicePropertyLatency = 0x6c746e63,          /* 'ltnc' */
    kAudioDevicePropertyStreams = 0x73746d23,          /* 'stm#' */
    kAudioDevicePropertySafetyOffset = 0x73616674,     /* 'saft' */
    kAudioDevicePropertyNominalSampleRate = 0x6e737274,/* 'nsrt' */
    kAudioDevicePropertyAvailableNominalSampleRates = 0x6e737223, /* 'nsr#' */
    kAudioDevicePropertyIsHidden = 0x68696464,         /* 'hidd' */
    kAudioDevicePropertyPreferredChannelsForStereo = 0x64636832,  /* 'dch2' */
    kAudioDevicePropertyPreferredChannelLayout = 0x73726e64,      /* 'srnd' */
    kAudioDevicePropertyZeroTimeStampPeriod = 0x72696e67,         /* 'ring' */
    kAudioDevicePropertyClockAlgorithm = 0x636c6b61,   /* 'clka' */
    kAudioDevicePropertyClockIsStable = 0x63737462,    /* 'cstb' */
    kAudioDevicePropertyBufferFrameSize = 0x6673697a,  /* 'fsiz' */
    kAudioDevicePropertyBufferFrameSizeRange = 0x66737a23, /* 'fsz#' */
    kAudioDevicePropertyIcon = 0x69636f6e,             /* 'icon' */

    /* Transport & clock constants */
    kAudioDeviceTransportTypeThunderbolt = 0x7468756e, /* 'thun' */
    kAudioDeviceClockAlgorithmRaw = 0x72617769,        /* 'rawi' */

    /* Stream properties */
    kAudioStreamPropertyIsActive = 0x73616374,         /* 'sact' */
    kAudioStreamPropertyDirection = 0x73646972,        /* 'sdir' */
    kAudioStreamPropertyTerminalType = 0x7465726d,     /* 'term' */
    kAudioStreamPropertyStartingChannel = 0x7363686e,  /* 'schn' */
    kAudioStreamPropertyLatency = 0x6c746e63,          /* 'ltnc' */
    kAudioStreamPropertyVirtualFormat = 0x73666d74,    /* 'sfmt' */
    kAudioStreamPropertyAvailableVirtualFormats = 0x73666d61,  /* 'sfma' */
    kAudioStreamPropertyPhysicalFormat = 0x70667420,   /* 'pft ' */
    kAudioStreamPropertyAvailablePhysicalFormats = 0x70667461, /* 'pfta' */
    kAudioStreamTerminalTypeSpeaker = 0x73706b72,      /* 'spkr' */
    kAudioStreamTerminalTypeMicrophone = 0x6d696372,   /* 'micr' */

    /* Control properties */
    kAudioControlPropertyScope = 0x63736370,           /* 'cscp' */
    kAudioControlPropertyElement = 0x63656c6d,         /* 'celm' */
    kAudioLevelControlPropertyScalarValue = 0x6c637376,/* 'lcsv' */
    kAudioLevelControlPropertyDecibelValue = 0x6c636476, /* 'lcdv' */
    kAudioLevelControlPropertyDecibelRange = 0x6c636472, /* 'lcdr' */
    kAudioLevelControlPropertyConvertScalarToDecibels = 0x6c637364, /* 'lcsd' */
    kAudioLevelControlPropertyConvertDecibelsToScalar = 0x6c636473, /* 'lcds' */
    kAudioBooleanControlPropertyValue = 0x6263766c,    /* 'bcvl' */

    /* Format & layout constants */
    kAudioFormatLinearPCM = 0x6c70636d,                /* 'lpcm' */
    kAudioFormatFlagIsFloat = 1u << 0,
    kAudioFormatFlagIsPacked = 1u << 3,
    kAudioChannelLayoutTag_Stereo = (101u << 16) | 2u,
    kAudioChannelLayoutTag_Mono = (100u << 16) | 1u,

    /* IO operation IDs */
    kAudioServerPlugInIOOperationReadInput = 0x7264696e, /* 'rdin' */
    kAudioServerPlugInIOOperationWriteMix = 0x6d697820,  /* 'mix ' */
};

/* Standard CoreAudio AudioServerPlugIn UUIDs */
static const CFUUIDBytes kPlugInTypeUUIDBytes = {
    0x44, 0x3A, 0xBA, 0xB8, 0xE7, 0xB3, 0x49, 0x1A,
    0xB9, 0x85, 0xBE, 0xB9, 0x18, 0x70, 0x30, 0xDB
};
static const CFUUIDBytes kDriverInterfaceUUIDBytes = {
    0xEE, 0xA5, 0x77, 0x3D, 0xCC, 0x43, 0x49, 0xF1,
    0x8E, 0x00, 0x8F, 0x96, 0xE7, 0xD2, 0x3B, 0x17
};

/* ---- Dynamic IOKit bindings (IOKit.framework has no public TBD in iphoneos SDK) ---- */

typedef mach_port_t io_object_t;
typedef io_object_t io_service_t;
typedef io_object_t io_connect_t;

typedef struct {
    bool loaded;
    CFMutableDictionaryRef (*IOServiceMatching)(const char *name);
    io_service_t (*IOServiceGetMatchingService)(mach_port_t mainPort, CFDictionaryRef matching);
    kern_return_t (*IOServiceOpen)(io_service_t service, task_port_t owningTask, uint32_t type, io_connect_t *connect);
    kern_return_t (*IOServiceClose)(io_connect_t connect);
    kern_return_t (*IOObjectRelease)(io_object_t object);
    kern_return_t (*IOConnectMapMemory64)(io_connect_t connect, uint32_t memoryType, task_port_t intoTask,
                                          mach_vm_address_t *atAddress, mach_vm_size_t *ofSize, uint32_t options);
    kern_return_t (*IOConnectUnmapMemory64)(io_connect_t connect, uint32_t memoryType, task_port_t fromTask,
                                            mach_vm_address_t atAddress);
    kern_return_t (*IOConnectCallScalarMethod)(io_connect_t connection, uint32_t selector,
                                               const uint64_t *input, uint32_t inputCnt,
                                               uint64_t *output, uint32_t *outputCnt);
} IoKitApi;

static IoKitApi gIo;

static bool load_iokit(void) {
    if (gIo.loaded) return gIo.IOServiceOpen != NULL;
    gIo.loaded = true;
    void *h = dlopen("/System/Library/Frameworks/IOKit.framework/IOKit", RTLD_NOW | RTLD_LOCAL);
    if (!h) return false;
    gIo.IOServiceMatching = dlsym(h, "IOServiceMatching");
    gIo.IOServiceGetMatchingService = dlsym(h, "IOServiceGetMatchingService");
    gIo.IOServiceOpen = dlsym(h, "IOServiceOpen");
    gIo.IOServiceClose = dlsym(h, "IOServiceClose");
    gIo.IOObjectRelease = dlsym(h, "IOObjectRelease");
    gIo.IOConnectMapMemory64 = dlsym(h, "IOConnectMapMemory64");
    gIo.IOConnectUnmapMemory64 = dlsym(h, "IOConnectUnmapMemory64");
    gIo.IOConnectCallScalarMethod = dlsym(h, "IOConnectCallScalarMethod");
    return gIo.IOServiceMatching && gIo.IOServiceGetMatchingService && gIo.IOServiceOpen &&
           gIo.IOServiceClose && gIo.IOObjectRelease && gIo.IOConnectMapMemory64 &&
           gIo.IOConnectCallScalarMethod;
}

/* ---- Plugin state ---- */

typedef struct {
    pthread_mutex_t lock;
    AudioServerPlugInHostRef host;
    io_connect_t conn;
    bool connected;
    bool input_started;
    bool mlocked;

    ShengAudioControl *ctl;
    ShengAudioDiag *diag;
    ShengAudioTrace *trace;
    int16_t *out_ring;
    int16_t *in_ring;
    mach_vm_address_t ctl_addr;
    mach_vm_address_t out_addr;
    mach_vm_address_t in_addr;

    uint32_t io_clients;
    uint32_t buffer_frames;
    uint64_t io_start_frame;
    uint64_t io_seed;

    _Atomic uint32_t volume_bits; /* Float32 bits for lock-free RT reads */
    _Atomic uint32_t muted;
    _Atomic uint32_t io_running;
    _Atomic uint32_t wait_thread_started;

    mach_timebase_info_data_t tb;
} ShengHalState;

static ShengHalState gHal = {
    .lock = PTHREAD_MUTEX_INITIALIZER,
    .buffer_frames = 1024u,
    .io_seed = 1u,
};

static inline float hal_get_volume_scalar(void) {
    uint32_t bits = atomic_load_explicit(&gHal.volume_bits, memory_order_acquire);
    float v = 0.75f;
    memcpy(&v, &bits, sizeof(v));
    return v;
}

static inline void hal_set_volume_scalar(float v) {
    v = sheng_hal_clamp_f(v, 0.0f, 1.0f);
    uint32_t bits = 0;
    memcpy(&bits, &v, sizeof(bits));
    atomic_store_explicit(&gHal.volume_bits, bits, memory_order_release);
}

static void lock_own_segments(void) {
    if (gHal.mlocked) return;
    Dl_info info;
    memset(&info, 0, sizeof(info));
    if (!dladdr((const void *)&lock_own_segments, &info) || !info.dli_fbase) return;
    const struct mach_header_64 *mh = (const struct mach_header_64 *)info.dli_fbase;
    if (mh->magic != MH_MAGIC_64) return;
    const uint8_t *cmd = (const uint8_t *)(mh + 1);
    intptr_t slide = 0;
    bool have_slide = false;
    for (uint32_t i = 0; i < mh->ncmds; ++i) {
        const struct load_command *lc = (const struct load_command *)cmd;
        if (lc->cmd == LC_SEGMENT_64) {
            const struct segment_command_64 *seg = (const struct segment_command_64 *)lc;
            if (!have_slide && strcmp(seg->segname, "__TEXT") == 0) {
                slide = (intptr_t)mh - (intptr_t)seg->vmaddr;
                have_slide = true;
            }
            if (have_slide && seg->vmsize > 0 && strcmp(seg->segname, "__LINKEDIT") != 0) {
                uintptr_t addr = (uintptr_t)((intptr_t)seg->vmaddr + slide);
                (void)mlock((const void *)addr, (size_t)seg->vmsize);
            }
        }
        cmd += lc->cmdsize;
    }
    gHal.mlocked = true;
}

static void diag_record_unknown(AudioObjectID obj, const AudioObjectPropertyAddress *addr) {
    ShengAudioDiag *dg = gHal.diag;
    if (!dg || !addr) return;
    const uint32_t sel = addr->mSelector;
    const uint32_t where = ((obj & 0xffu) << 24) | ((addr->mScope >> 24) & 0xffu);
    uint32_t n = dg->count;
    const uint32_t limit = n < SHENG_AUDIO_DIAG_SLOTS ? n : SHENG_AUDIO_DIAG_SLOTS;
    for (uint32_t i = 0; i < limit; ++i) {
        if (dg->selector[i] == sel && dg->where[i] == where) return;
    }
    if (n < SHENG_AUDIO_DIAG_SLOTS) {
        dg->selector[n] = sel;
        dg->where[n] = where;
        __atomic_store_n(&dg->count, n + 1u, __ATOMIC_RELEASE);
    }
}

static void diag_record_trace(AudioObjectID obj, const AudioObjectPropertyAddress *addr, bool is_set, bool failed) {
    ShengAudioTrace *tr = gHal.trace;
    if (!tr || !addr) return;
    const uint32_t sel = addr->mSelector;
    const uint32_t where = ((obj & 0xffu) << 24) | (((addr->mScope >> 24) & 0xffu) << 16) |
                           (is_set ? 1u : 0u) | (failed ? 2u : 0u);
    uint32_t n = tr->count;
    const uint32_t limit = n < SHENG_AUDIO_TRACE_SLOTS ? n : SHENG_AUDIO_TRACE_SLOTS;
    for (uint32_t i = 0; i < limit; ++i) {
        if (tr->entry[i][0] == sel && tr->entry[i][1] == where) return;
    }
    if (n < SHENG_AUDIO_TRACE_SLOTS) {
        tr->entry[n][0] = sel;
        tr->entry[n][1] = where;
        __atomic_store_n(&tr->count, n + 1u, __ATOMIC_RELEASE);
    }
}

/* Patch CoreAudio's 24 MHz host-clock constant in the dyld shared cache to the board's 19.2 MHz timer. */
static void fix_host_clock(void) {
    if (!gHal.connected || !gHal.diag) return;
    typedef Float64 (*HostClockFn)(void);
    void *sym = dlsym(RTLD_DEFAULT, "AudioGetHostClockFrequency");
    if (!sym) {
        void *ca = dlopen("/System/Library/Frameworks/CoreAudio.framework/CoreAudio", RTLD_NOW | RTLD_LOCAL);
        if (ca) sym = dlsym(ca, "AudioGetHostClockFrequency");
    }
    if (!sym) {
        gHal.diag->host_clock_result = -1;
        return;
    }
    HostClockFn signed_fn = (HostClockFn)sym;
#ifdef __has_feature
#if __has_feature(ptrauth_calls)
    const void *raw_fn = ptrauth_strip(sym, ptrauth_key_function_pointer);
#else
    const void *raw_fn = sym;
#endif
#else
    const void *raw_fn = sym;
#endif
    uintptr_t pc = (uintptr_t)raw_fn;
    const uint32_t *insns = (const uint32_t *)pc;
    uint64_t target_branch = sheng_hal_decode_arm64_branch(insns[0], (uint64_t)pc);
    if (target_branch) {
        pc = (uintptr_t)target_branch;
        insns = (const uint32_t *)pc;
    }
    uint64_t const_addr = sheng_hal_decode_arm64_f64_load(insns, (uint64_t)pc, 16u);
    if (!const_addr || (const_addr & 7u)) {
        gHal.diag->host_clock_result = -1;
        gHal.diag->host_clock = (uint32_t)signed_fn();
        return;
    }
    kern_return_t kr = gIo.IOConnectCallScalarMethod(gHal.conn, ShengAudioSetHostClock, &const_addr, 1u, NULL, NULL);
    gHal.diag->host_clock_result = (int32_t)kr;
    gHal.diag->host_clock = (uint32_t)signed_fn();
}

static bool connect_service_locked(void) {
    if (gHal.connected) return true;
    if (!load_iokit()) return false;

    CFMutableDictionaryRef matching = gIo.IOServiceMatching(SHENG_AUDIO_CLASS);
    if (!matching) return false;
    io_service_t svc = gIo.IOServiceGetMatchingService(0, matching);
    if (!svc) return false;

    io_connect_t conn = 0;
    kern_return_t kr = gIo.IOServiceOpen(svc, mach_task_self(), 0u, &conn);
    gIo.IOObjectRelease(svc);
    if (kr != KERN_SUCCESS || !conn) return false;

    mach_vm_address_t ctl_a = 0, out_a = 0, in_a = 0;
    mach_vm_size_t ctl_s = 0, out_s = 0, in_s = 0;
    if (gIo.IOConnectMapMemory64(conn, ShengAudioMemoryControl, mach_task_self(), &ctl_a, &ctl_s, 1u) != KERN_SUCCESS ||
        ctl_s < 4096u) {
        gIo.IOServiceClose(conn);
        return false;
    }
    ShengAudioControl *ctl = (ShengAudioControl *)(uintptr_t)ctl_a;
    if (__atomic_load_n(&ctl->magic, __ATOMIC_ACQUIRE) != SHENG_AUDIO_MAGIC || ctl->version != SHENG_AUDIO_VERSION) {
        if (gIo.IOConnectUnmapMemory64) gIo.IOConnectUnmapMemory64(conn, ShengAudioMemoryControl, mach_task_self(), ctl_a);
        gIo.IOServiceClose(conn);
        return false;
    }
    if (gIo.IOConnectMapMemory64(conn, ShengAudioMemoryOutput, mach_task_self(), &out_a, &out_s, 1u) != KERN_SUCCESS ||
        out_s < (mach_vm_size_t)ctl->ring_frames * ctl->out_channels * 2u) {
        if (gIo.IOConnectUnmapMemory64) gIo.IOConnectUnmapMemory64(conn, ShengAudioMemoryControl, mach_task_self(), ctl_a);
        gIo.IOServiceClose(conn);
        return false;
    }
    /* Capture ring is optional if microphone path is inactive. */
    if (gIo.IOConnectMapMemory64(conn, ShengAudioMemoryInput, mach_task_self(), &in_a, &in_s, 1u) == KERN_SUCCESS &&
        in_s >= (mach_vm_size_t)ctl->ring_frames * ctl->in_channels * 2u) {
        gHal.in_addr = in_a;
        gHal.in_ring = (int16_t *)(uintptr_t)in_a;
    } else {
        gHal.in_addr = 0;
        gHal.in_ring = NULL;
    }

    gHal.conn = conn;
    gHal.ctl_addr = ctl_a;
    gHal.out_addr = out_a;
    gHal.ctl = ctl;
    gHal.diag = (ShengAudioDiag *)((uint8_t *)ctl + SHENG_AUDIO_DIAG_OFFSET);
    gHal.trace = (ShengAudioTrace *)((uint8_t *)ctl + SHENG_AUDIO_TRACE_OFFSET);
    gHal.out_ring = (int16_t *)(uintptr_t)out_a;
    gHal.connected = true;

    gHal.diag->ahead_min = 0x7fffffff;
    gHal.diag->ahead_max = -0x7fffffff;
    gHal.diag->behind_min = 0x7fffffff;
    gHal.diag->behind_max = -0x7fffffff;
    gHal.diag->skew_min = 0x7fffffff;
    gHal.diag->skew_max = -0x7fffffff;
    gHal.diag->io_pri_min = 0x7fffffff;
    gHal.diag->volume_milli = (uint32_t)(hal_get_volume_scalar() * 1000.0f + 0.5f);
    __atomic_fetch_add(&gHal.diag->loads, 1u, __ATOMIC_ACQ_REL);

    fix_host_clock();
    return true;
}

static void *wait_for_service_thread(void *unused) {
    (void)unused;
    for (unsigned attempt = 0; attempt < 120u; ++attempt) {
        usleep(500000);
        pthread_mutex_lock(&gHal.lock);
        bool ok = connect_service_locked();
        AudioServerPlugInHostRef host = gHal.host;
        pthread_mutex_unlock(&gHal.lock);
        if (ok) {
            if (host && host->PropertiesChanged) {
                const AudioObjectPropertyAddress addrs[2] = {
                    { kAudioPlugInPropertyDeviceList, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain },
                    { kAudioObjectPropertyOwnedObjects, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain },
                };
                host->PropertiesChanged(host, kAudioObjectPlugInObject, 2u, addrs);
            }
            return NULL;
        }
    }
    return NULL;
}

typedef struct {
    AudioObjectID obj;
    AudioObjectPropertyAddress addr;
} AsyncNotifyCtx;

static void notify_property_work(void *ctx_ptr) {
    AsyncNotifyCtx *ctx = (AsyncNotifyCtx *)ctx_ptr;
    AudioServerPlugInHostRef host = gHal.host;
    if (host && host->PropertiesChanged && ctx) {
        host->PropertiesChanged(host, ctx->obj, 1u, &ctx->addr);
    }
    free(ctx);
}

static void notify_property_async(AudioObjectID obj, AudioObjectPropertySelector sel, AudioObjectPropertyScope scope) {
    AudioServerPlugInHostRef host = gHal.host;
    if (!host || !host->PropertiesChanged) return;
    AsyncNotifyCtx *ctx = (AsyncNotifyCtx *)malloc(sizeof(*ctx));
    if (!ctx) return;
    ctx->obj = obj;
    ctx->addr.mSelector = sel;
    ctx->addr.mScope = scope;
    ctx->addr.mElement = kAudioObjectPropertyElementMain;
    dispatch_async_f(dispatch_get_global_queue(DISPATCH_QUEUE_PRIORITY_DEFAULT, 0), ctx, notify_property_work);
}

/* ---- Helpers for formats & properties ---- */

static void fill_stream_asbd(AudioStreamBasicDescription *asbd, uint32_t channels) {
    memset(asbd, 0, sizeof(*asbd));
    asbd->mSampleRate = (Float64)SHENG_AUDIO_RATE;
    asbd->mFormatID = kAudioFormatLinearPCM;
    asbd->mFormatFlags = kAudioFormatFlagIsFloat | kAudioFormatFlagIsPacked;
    asbd->mBytesPerPacket = channels * 4u;
    asbd->mFramesPerPacket = 1u;
    asbd->mBytesPerFrame = channels * 4u;
    asbd->mChannelsPerFrame = channels;
    asbd->mBitsPerChannel = 32u;
}

static bool has_device(void) {
    pthread_mutex_lock(&gHal.lock);
    bool ok = gHal.connected || connect_service_locked();
    pthread_mutex_unlock(&gHal.lock);
    return ok;
}

static uint32_t current_lead_frames(void) {
    if (gHal.ctl && gHal.ctl->lead_frames >= SHENG_AUDIO_PERIOD_FRAMES) return gHal.ctl->lead_frames;
    return 30u * SHENG_AUDIO_PERIOD_FRAMES;
}

static uint32_t current_ring_frames(void) {
    if (gHal.ctl && gHal.ctl->ring_frames) return gHal.ctl->ring_frames;
    return SHENG_AUDIO_RING_FRAMES;
}

/* ---- IUnknown ---- */

static AudioServerPlugInDriverInterface gDriverInterface;
static AudioServerPlugInDriverInterface *gDriverInterfacePtr = &gDriverInterface;

static HRESULT hal_QueryInterface(void *inDriver, REFIID inUUID, LPVOID *outInterface) {
    if (!outInterface) return E_INVALIDARG;
    *outInterface = NULL;
    CFUUIDRef req = CFUUIDCreateFromUUIDBytes(NULL, inUUID);
    if (!req) return E_NOINTERFACE;
    CFUUIDRef iunk = IUnknownUUID;
    CFUUIDRef drv = CFUUIDCreateFromUUIDBytes(NULL, kDriverInterfaceUUIDBytes);
    bool match = CFEqual(req, iunk) || (drv && CFEqual(req, drv));
    if (drv) CFRelease(drv);
    CFRelease(req);
    if (!match) return E_NOINTERFACE;
    *outInterface = inDriver;
    return S_OK;
}

static ULONG hal_AddRef(void *inDriver) { (void)inDriver; return 1u; }
static ULONG hal_Release(void *inDriver) { (void)inDriver; return 1u; }

/* ---- Lifecycle ---- */

static OSStatus hal_Initialize(AudioServerPlugInDriverRef inDriver, AudioServerPlugInHostRef inHost) {
    (void)inDriver;
    mach_timebase_info(&gHal.tb);
    hal_set_volume_scalar(0.75f);
    atomic_store_explicit(&gHal.muted, 0u, memory_order_release);
    lock_own_segments();

    pthread_mutex_lock(&gHal.lock);
    gHal.host = inHost;
    bool ok = connect_service_locked();
    pthread_mutex_unlock(&gHal.lock);

    if (!ok && atomic_exchange(&gHal.wait_thread_started, 1u) == 0u) {
        pthread_t th;
        if (pthread_create(&th, NULL, wait_for_service_thread, NULL) == 0) pthread_detach(th);
    }
    return kAudioHardwareNoError;
}

static OSStatus hal_CreateDevice(AudioServerPlugInDriverRef d, CFDictionaryRef desc,
                                 const AudioServerPlugInClientInfo *ci, AudioObjectID *outID) {
    (void)d; (void)desc; (void)ci; (void)outID;
    return kAudioHardwareUnsupportedOperationError;
}
static OSStatus hal_DestroyDevice(AudioServerPlugInDriverRef d, AudioObjectID id) {
    (void)d; (void)id;
    return kAudioHardwareUnsupportedOperationError;
}
static OSStatus hal_AddDeviceClient(AudioServerPlugInDriverRef d, AudioObjectID id,
                                    const AudioServerPlugInClientInfo *ci) {
    (void)d; (void)id; (void)ci;
    return kAudioHardwareNoError;
}
static OSStatus hal_RemoveDeviceClient(AudioServerPlugInDriverRef d, AudioObjectID id,
                                       const AudioServerPlugInClientInfo *ci) {
    (void)d; (void)id; (void)ci;
    return kAudioHardwareNoError;
}
static OSStatus hal_PerformDeviceConfigurationChange(AudioServerPlugInDriverRef d, AudioObjectID id,
                                                     UInt64 action, void *info) {
    (void)d; (void)id; (void)action; (void)info;
    return kAudioHardwareNoError;
}
static OSStatus hal_AbortDeviceConfigurationChange(AudioServerPlugInDriverRef d, AudioObjectID id,
                                                   UInt64 action, void *info) {
    (void)d; (void)id; (void)action; (void)info;
    return kAudioHardwareNoError;
}

/* ---- Property queries ---- */

static Boolean hal_HasProperty(AudioServerPlugInDriverRef inDriver, AudioObjectID inObjectID,
                               pid_t inClientProcessID, const AudioObjectPropertyAddress *inAddress) {
    (void)inDriver; (void)inClientProcessID;
    if (!inAddress) return false;
    const AudioObjectPropertySelector sel = inAddress->mSelector;
    const AudioObjectPropertyScope scope = inAddress->mScope;

    if (inObjectID == kAudioObjectPlugInObject) {
        switch (sel) {
        case kAudioObjectPropertyBaseClass:
        case kAudioObjectPropertyClass:
        case kAudioObjectPropertyOwner:
        case kAudioObjectPropertyName:
        case kAudioObjectPropertyManufacturer:
        case kAudioObjectPropertyOwnedObjects:
        case kAudioPlugInPropertyDeviceList:
        case kAudioPlugInPropertyTranslateUIDToDevice:
        case kAudioPlugInPropertyBoxList:
        case kAudioPlugInPropertyClockDeviceList:
        case kAudioPlugInPropertyResourceBundle:
            return true;
        default:
            diag_record_unknown(inObjectID, inAddress);
            return false;
        }
    }

    if (inObjectID == kObjDevice) {
        switch (sel) {
        case kAudioObjectPropertyBaseClass:
        case kAudioObjectPropertyClass:
        case kAudioObjectPropertyOwner:
        case kAudioObjectPropertyName:
        case kAudioObjectPropertyManufacturer:
        case kAudioObjectPropertyOwnedObjects:
        case kAudioObjectPropertyControlList:
        case kAudioDevicePropertyDeviceUID:
        case kAudioDevicePropertyModelUID:
        case kAudioDevicePropertyTransportType:
        case kAudioDevicePropertyRelatedDevices:
        case kAudioDevicePropertyClockDomain:
        case kAudioDevicePropertyDeviceIsAlive:
        case kAudioDevicePropertyDeviceIsRunning:
        case kAudioDevicePropertyDeviceCanBeDefaultDevice:
        case kAudioDevicePropertyDeviceCanBeDefaultSystemDevice:
        case kAudioDevicePropertyLatency:
        case kAudioDevicePropertyStreams:
        case kAudioDevicePropertySafetyOffset:
        case kAudioDevicePropertyNominalSampleRate:
        case kAudioDevicePropertyAvailableNominalSampleRates:
        case kAudioDevicePropertyIsHidden:
        case kAudioDevicePropertyZeroTimeStampPeriod:
        case kAudioDevicePropertyClockAlgorithm:
        case kAudioDevicePropertyClockIsStable:
        case kAudioDevicePropertyBufferFrameSize:
        case kAudioDevicePropertyBufferFrameSizeRange:
            return true;
        case kAudioDevicePropertyPreferredChannelsForStereo:
            return scope == kAudioObjectPropertyScopeOutput || scope == kAudioObjectPropertyScopeGlobal;
        case kAudioDevicePropertyPreferredChannelLayout:
            return scope == kAudioObjectPropertyScopeOutput || scope == kAudioObjectPropertyScopeInput ||
                   scope == kAudioObjectPropertyScopeGlobal;
        default:
            diag_record_unknown(inObjectID, inAddress);
            return false;
        }
    }

    if (inObjectID == kObjStreamOutput || inObjectID == kObjStreamInput) {
        switch (sel) {
        case kAudioObjectPropertyBaseClass:
        case kAudioObjectPropertyClass:
        case kAudioObjectPropertyOwner:
        case kAudioObjectPropertyName:
        case kAudioStreamPropertyIsActive:
        case kAudioStreamPropertyDirection:
        case kAudioStreamPropertyTerminalType:
        case kAudioStreamPropertyStartingChannel:
        case kAudioStreamPropertyLatency:
        case kAudioStreamPropertyVirtualFormat:
        case kAudioStreamPropertyAvailableVirtualFormats:
        case kAudioStreamPropertyPhysicalFormat:
        case kAudioStreamPropertyAvailablePhysicalFormats:
            return true;
        default:
            diag_record_unknown(inObjectID, inAddress);
            return false;
        }
    }

    if (inObjectID == kObjVolumeOutput) {
        switch (sel) {
        case kAudioObjectPropertyBaseClass:
        case kAudioObjectPropertyClass:
        case kAudioObjectPropertyOwner:
        case kAudioControlPropertyScope:
        case kAudioControlPropertyElement:
        case kAudioLevelControlPropertyScalarValue:
        case kAudioLevelControlPropertyDecibelValue:
        case kAudioLevelControlPropertyDecibelRange:
        case kAudioLevelControlPropertyConvertScalarToDecibels:
        case kAudioLevelControlPropertyConvertDecibelsToScalar:
            return true;
        default:
            diag_record_unknown(inObjectID, inAddress);
            return false;
        }
    }

    if (inObjectID == kObjMuteOutput) {
        switch (sel) {
        case kAudioObjectPropertyBaseClass:
        case kAudioObjectPropertyClass:
        case kAudioObjectPropertyOwner:
        case kAudioControlPropertyScope:
        case kAudioControlPropertyElement:
        case kAudioBooleanControlPropertyValue:
            return true;
        default:
            diag_record_unknown(inObjectID, inAddress);
            return false;
        }
    }

    return false;
}

static OSStatus hal_IsPropertySettable(AudioServerPlugInDriverRef inDriver, AudioObjectID inObjectID,
                                       pid_t inClientProcessID, const AudioObjectPropertyAddress *inAddress,
                                       Boolean *outIsSettable) {
    (void)inDriver; (void)inClientProcessID;
    if (!inAddress || !outIsSettable) return kAudioHardwareIllegalOperationError;
    *outIsSettable = false;
    const AudioObjectPropertySelector sel = inAddress->mSelector;

    if (inObjectID == kObjDevice) {
        if (sel == kAudioDevicePropertyNominalSampleRate || sel == kAudioDevicePropertyBufferFrameSize) {
            *outIsSettable = true;
            return kAudioHardwareNoError;
        }
    } else if (inObjectID == kObjStreamOutput || inObjectID == kObjStreamInput) {
        if (sel == kAudioStreamPropertyVirtualFormat || sel == kAudioStreamPropertyPhysicalFormat) {
            *outIsSettable = true;
            return kAudioHardwareNoError;
        }
    } else if (inObjectID == kObjVolumeOutput) {
        if (sel == kAudioLevelControlPropertyScalarValue || sel == kAudioLevelControlPropertyDecibelValue) {
            *outIsSettable = true;
            return kAudioHardwareNoError;
        }
    } else if (inObjectID == kObjMuteOutput) {
        if (sel == kAudioBooleanControlPropertyValue) {
            *outIsSettable = true;
            return kAudioHardwareNoError;
        }
    }
    return hal_HasProperty(inDriver, inObjectID, inClientProcessID, inAddress)
               ? kAudioHardwareNoError
               : kAudioHardwareUnknownPropertyError;
}

static OSStatus hal_GetPropertyDataSize(AudioServerPlugInDriverRef inDriver, AudioObjectID inObjectID,
                                        pid_t inClientProcessID, const AudioObjectPropertyAddress *inAddress,
                                        UInt32 inQualifierDataSize, const void *inQualifierData,
                                        UInt32 *outDataSize) {
    (void)inDriver; (void)inClientProcessID; (void)inQualifierDataSize; (void)inQualifierData;
    if (!inAddress || !outDataSize) return kAudioHardwareIllegalOperationError;
    const AudioObjectPropertySelector sel = inAddress->mSelector;
    const AudioObjectPropertyScope scope = inAddress->mScope;

    if (inObjectID == kAudioObjectPlugInObject) {
        switch (sel) {
        case kAudioObjectPropertyBaseClass:
        case kAudioObjectPropertyClass:
        case kAudioObjectPropertyOwner:
            *outDataSize = sizeof(UInt32);
            return kAudioHardwareNoError;
        case kAudioObjectPropertyName:
        case kAudioObjectPropertyManufacturer:
        case kAudioPlugInPropertyResourceBundle:
            *outDataSize = sizeof(CFStringRef);
            return kAudioHardwareNoError;
        case kAudioObjectPropertyOwnedObjects:
        case kAudioPlugInPropertyDeviceList:
            *outDataSize = has_device() ? (UInt32)sizeof(AudioObjectID) : 0u;
            return kAudioHardwareNoError;
        case kAudioPlugInPropertyTranslateUIDToDevice:
            *outDataSize = sizeof(AudioObjectID);
            return kAudioHardwareNoError;
        case kAudioPlugInPropertyBoxList:
        case kAudioPlugInPropertyClockDeviceList:
            *outDataSize = 0u;
            return kAudioHardwareNoError;
        default:
            return kAudioHardwareUnknownPropertyError;
        }
    }

    if (inObjectID == kObjDevice) {
        switch (sel) {
        case kAudioObjectPropertyBaseClass:
        case kAudioObjectPropertyClass:
        case kAudioObjectPropertyOwner:
        case kAudioDevicePropertyTransportType:
        case kAudioDevicePropertyRelatedDevices:
        case kAudioDevicePropertyClockDomain:
        case kAudioDevicePropertyDeviceIsAlive:
        case kAudioDevicePropertyDeviceIsRunning:
        case kAudioDevicePropertyDeviceCanBeDefaultDevice:
        case kAudioDevicePropertyDeviceCanBeDefaultSystemDevice:
        case kAudioDevicePropertyLatency:
        case kAudioDevicePropertySafetyOffset:
        case kAudioDevicePropertyIsHidden:
        case kAudioDevicePropertyZeroTimeStampPeriod:
        case kAudioDevicePropertyClockAlgorithm:
        case kAudioDevicePropertyClockIsStable:
        case kAudioDevicePropertyBufferFrameSize:
            *outDataSize = sizeof(UInt32);
            return kAudioHardwareNoError;
        case kAudioObjectPropertyName:
        case kAudioObjectPropertyManufacturer:
        case kAudioDevicePropertyDeviceUID:
        case kAudioDevicePropertyModelUID:
            *outDataSize = sizeof(CFStringRef);
            return kAudioHardwareNoError;
        case kAudioDevicePropertyNominalSampleRate:
            *outDataSize = sizeof(Float64);
            return kAudioHardwareNoError;
        case kAudioDevicePropertyAvailableNominalSampleRates:
        case kAudioDevicePropertyBufferFrameSizeRange:
            *outDataSize = sizeof(AudioValueRange);
            return kAudioHardwareNoError;
        case kAudioDevicePropertyPreferredChannelsForStereo:
            *outDataSize = 2u * sizeof(UInt32);
            return kAudioHardwareNoError;
        case kAudioDevicePropertyPreferredChannelLayout:
            *outDataSize = sizeof(AudioChannelLayout);
            return kAudioHardwareNoError;
        case kAudioDevicePropertyStreams:
            if (scope == kAudioObjectPropertyScopeOutput || scope == kAudioObjectPropertyScopeInput) {
                *outDataSize = sizeof(AudioObjectID);
            } else {
                *outDataSize = 2u * sizeof(AudioObjectID);
            }
            return kAudioHardwareNoError;
        case kAudioObjectPropertyControlList:
            if (scope == kAudioObjectPropertyScopeInput) *outDataSize = 0u;
            else *outDataSize = 2u * sizeof(AudioObjectID);
            return kAudioHardwareNoError;
        case kAudioObjectPropertyOwnedObjects:
            if (scope == kAudioObjectPropertyScopeInput) *outDataSize = sizeof(AudioObjectID);
            else if (scope == kAudioObjectPropertyScopeOutput) *outDataSize = 3u * sizeof(AudioObjectID);
            else *outDataSize = 4u * sizeof(AudioObjectID);
            return kAudioHardwareNoError;
        default:
            return kAudioHardwareUnknownPropertyError;
        }
    }

    if (inObjectID == kObjStreamOutput || inObjectID == kObjStreamInput) {
        switch (sel) {
        case kAudioObjectPropertyBaseClass:
        case kAudioObjectPropertyClass:
        case kAudioObjectPropertyOwner:
        case kAudioStreamPropertyIsActive:
        case kAudioStreamPropertyDirection:
        case kAudioStreamPropertyTerminalType:
        case kAudioStreamPropertyStartingChannel:
        case kAudioStreamPropertyLatency:
            *outDataSize = sizeof(UInt32);
            return kAudioHardwareNoError;
        case kAudioObjectPropertyName:
            *outDataSize = sizeof(CFStringRef);
            return kAudioHardwareNoError;
        case kAudioStreamPropertyVirtualFormat:
        case kAudioStreamPropertyPhysicalFormat:
            *outDataSize = sizeof(AudioStreamBasicDescription);
            return kAudioHardwareNoError;
        case kAudioStreamPropertyAvailableVirtualFormats:
        case kAudioStreamPropertyAvailablePhysicalFormats:
            *outDataSize = sizeof(AudioStreamRangedDescription);
            return kAudioHardwareNoError;
        default:
            return kAudioHardwareUnknownPropertyError;
        }
    }

    if (inObjectID == kObjVolumeOutput) {
        switch (sel) {
        case kAudioObjectPropertyBaseClass:
        case kAudioObjectPropertyClass:
        case kAudioObjectPropertyOwner:
        case kAudioControlPropertyScope:
        case kAudioControlPropertyElement:
            *outDataSize = sizeof(UInt32);
            return kAudioHardwareNoError;
        case kAudioLevelControlPropertyScalarValue:
        case kAudioLevelControlPropertyDecibelValue:
        case kAudioLevelControlPropertyConvertScalarToDecibels:
        case kAudioLevelControlPropertyConvertDecibelsToScalar:
            *outDataSize = sizeof(Float32);
            return kAudioHardwareNoError;
        case kAudioLevelControlPropertyDecibelRange:
            *outDataSize = sizeof(AudioValueRange);
            return kAudioHardwareNoError;
        default:
            return kAudioHardwareUnknownPropertyError;
        }
    }

    if (inObjectID == kObjMuteOutput) {
        switch (sel) {
        case kAudioObjectPropertyBaseClass:
        case kAudioObjectPropertyClass:
        case kAudioObjectPropertyOwner:
        case kAudioControlPropertyScope:
        case kAudioControlPropertyElement:
        case kAudioBooleanControlPropertyValue:
            *outDataSize = sizeof(UInt32);
            return kAudioHardwareNoError;
        default:
            return kAudioHardwareUnknownPropertyError;
        }
    }

    return kAudioHardwareBadObjectError;
}

static OSStatus hal_GetPropertyData(AudioServerPlugInDriverRef inDriver, AudioObjectID inObjectID,
                                    pid_t inClientProcessID, const AudioObjectPropertyAddress *inAddress,
                                    UInt32 inQualifierDataSize, const void *inQualifierData,
                                    UInt32 inDataSize, UInt32 *outDataSize, void *outData) {
    (void)inDriver; (void)inClientProcessID;
    if (!inAddress || !outDataSize) return kAudioHardwareIllegalOperationError;
    const AudioObjectPropertySelector sel = inAddress->mSelector;
    const AudioObjectPropertyScope scope = inAddress->mScope;
    OSStatus status = kAudioHardwareNoError;

    if (inObjectID == kAudioObjectPlugInObject) {
        switch (sel) {
        case kAudioObjectPropertyBaseClass:
            if (inDataSize < sizeof(AudioClassID)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(AudioClassID *)outData = kAudioObjectClassID;
            *outDataSize = sizeof(AudioClassID);
            break;
        case kAudioObjectPropertyClass:
            if (inDataSize < sizeof(AudioClassID)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(AudioClassID *)outData = kAudioPlugInClassID;
            *outDataSize = sizeof(AudioClassID);
            break;
        case kAudioObjectPropertyOwner:
            if (inDataSize < sizeof(AudioObjectID)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(AudioObjectID *)outData = kAudioObjectUnknown;
            *outDataSize = sizeof(AudioObjectID);
            break;
        case kAudioObjectPropertyName:
            if (inDataSize < sizeof(CFStringRef)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(CFStringRef *)outData = CFSTR("ShengAudio");
            *outDataSize = sizeof(CFStringRef);
            break;
        case kAudioObjectPropertyManufacturer:
            if (inDataSize < sizeof(CFStringRef)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(CFStringRef *)outData = CFSTR("UniXNU");
            *outDataSize = sizeof(CFStringRef);
            break;
        case kAudioPlugInPropertyResourceBundle:
            if (inDataSize < sizeof(CFStringRef)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(CFStringRef *)outData = CFSTR("");
            *outDataSize = sizeof(CFStringRef);
            break;
        case kAudioObjectPropertyOwnedObjects:
        case kAudioPlugInPropertyDeviceList:
            if (has_device() && inDataSize >= sizeof(AudioObjectID)) {
                *(AudioObjectID *)outData = kObjDevice;
                *outDataSize = sizeof(AudioObjectID);
            } else {
                *outDataSize = 0u;
            }
            break;
        case kAudioPlugInPropertyTranslateUIDToDevice: {
            if (inDataSize < sizeof(AudioObjectID)) { status = kAudioHardwareBadPropertySizeError; break; }
            AudioObjectID res = kAudioObjectUnknown;
            if (has_device() && inQualifierDataSize == sizeof(CFStringRef) && inQualifierData) {
                CFStringRef uid = *(const CFStringRef *)inQualifierData;
                if (uid && CFEqual(uid, CFSTR("org.unixnu.ShengAudio.device"))) res = kObjDevice;
            }
            *(AudioObjectID *)outData = res;
            *outDataSize = sizeof(AudioObjectID);
            break;
        }
        case kAudioPlugInPropertyBoxList:
        case kAudioPlugInPropertyClockDeviceList:
            *outDataSize = 0u;
            break;
        default:
            status = kAudioHardwareUnknownPropertyError;
            break;
        }
    } else if (inObjectID == kObjDevice) {
        switch (sel) {
        case kAudioObjectPropertyBaseClass:
            if (inDataSize < sizeof(AudioClassID)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(AudioClassID *)outData = kAudioObjectClassID;
            *outDataSize = sizeof(AudioClassID);
            break;
        case kAudioObjectPropertyClass:
            if (inDataSize < sizeof(AudioClassID)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(AudioClassID *)outData = kAudioDeviceClassID;
            *outDataSize = sizeof(AudioClassID);
            break;
        case kAudioObjectPropertyOwner:
            if (inDataSize < sizeof(AudioObjectID)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(AudioObjectID *)outData = kAudioObjectPlugInObject;
            *outDataSize = sizeof(AudioObjectID);
            break;
        case kAudioObjectPropertyName:
            if (inDataSize < sizeof(CFStringRef)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(CFStringRef *)outData = CFSTR("Speaker");
            *outDataSize = sizeof(CFStringRef);
            break;
        case kAudioObjectPropertyManufacturer:
            if (inDataSize < sizeof(CFStringRef)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(CFStringRef *)outData = CFSTR("UniXNU");
            *outDataSize = sizeof(CFStringRef);
            break;
        case kAudioDevicePropertyDeviceUID:
            if (inDataSize < sizeof(CFStringRef)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(CFStringRef *)outData = CFSTR("org.unixnu.ShengAudio.device");
            *outDataSize = sizeof(CFStringRef);
            break;
        case kAudioDevicePropertyModelUID:
            if (inDataSize < sizeof(CFStringRef)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(CFStringRef *)outData = CFSTR("org.unixnu.ShengAudio.model");
            *outDataSize = sizeof(CFStringRef);
            break;
        case kAudioDevicePropertyTransportType:
            if (inDataSize < sizeof(UInt32)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(UInt32 *)outData = kAudioDeviceTransportTypeThunderbolt;
            *outDataSize = sizeof(UInt32);
            break;
        case kAudioDevicePropertyRelatedDevices:
            if (inDataSize < sizeof(AudioObjectID)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(AudioObjectID *)outData = kObjDevice;
            *outDataSize = sizeof(AudioObjectID);
            break;
        case kAudioDevicePropertyClockDomain:
            if (inDataSize < sizeof(UInt32)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(UInt32 *)outData = 0u;
            *outDataSize = sizeof(UInt32);
            break;
        case kAudioDevicePropertyDeviceIsAlive:
            if (inDataSize < sizeof(UInt32)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(UInt32 *)outData = has_device() ? 1u : 0u;
            *outDataSize = sizeof(UInt32);
            break;
        case kAudioDevicePropertyDeviceIsRunning:
            if (inDataSize < sizeof(UInt32)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(UInt32 *)outData = atomic_load_explicit(&gHal.io_running, memory_order_acquire) ? 1u : 0u;
            *outDataSize = sizeof(UInt32);
            break;
        case kAudioDevicePropertyDeviceCanBeDefaultDevice:
        case kAudioDevicePropertyDeviceCanBeDefaultSystemDevice:
            if (inDataSize < sizeof(UInt32)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(UInt32 *)outData = 1u;
            *outDataSize = sizeof(UInt32);
            break;
        case kAudioDevicePropertyLatency:
            if (inDataSize < sizeof(UInt32)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(UInt32 *)outData = SHENG_AUDIO_PERIOD_FRAMES;
            *outDataSize = sizeof(UInt32);
            break;
        case kAudioDevicePropertySafetyOffset:
            if (inDataSize < sizeof(UInt32)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(UInt32 *)outData = current_lead_frames();
            *outDataSize = sizeof(UInt32);
            break;
        case kAudioDevicePropertyIsHidden:
            if (inDataSize < sizeof(UInt32)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(UInt32 *)outData = 0u;
            *outDataSize = sizeof(UInt32);
            break;
        case kAudioDevicePropertyZeroTimeStampPeriod:
            if (inDataSize < sizeof(UInt32)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(UInt32 *)outData = current_ring_frames();
            *outDataSize = sizeof(UInt32);
            break;
        case kAudioDevicePropertyClockAlgorithm:
            if (inDataSize < sizeof(UInt32)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(UInt32 *)outData = kAudioDeviceClockAlgorithmRaw;
            *outDataSize = sizeof(UInt32);
            break;
        case kAudioDevicePropertyClockIsStable:
            if (inDataSize < sizeof(UInt32)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(UInt32 *)outData = 1u;
            *outDataSize = sizeof(UInt32);
            break;
        case kAudioDevicePropertyNominalSampleRate:
            if (inDataSize < sizeof(Float64)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(Float64 *)outData = (Float64)SHENG_AUDIO_RATE;
            *outDataSize = sizeof(Float64);
            break;
        case kAudioDevicePropertyAvailableNominalSampleRates: {
            if (inDataSize < sizeof(AudioValueRange)) { status = kAudioHardwareBadPropertySizeError; break; }
            AudioValueRange *r = (AudioValueRange *)outData;
            r->mMinimum = (Float64)SHENG_AUDIO_RATE;
            r->mMaximum = (Float64)SHENG_AUDIO_RATE;
            *outDataSize = sizeof(AudioValueRange);
            break;
        }
        case kAudioDevicePropertyBufferFrameSize:
            if (inDataSize < sizeof(UInt32)) { status = kAudioHardwareBadPropertySizeError; break; }
            pthread_mutex_lock(&gHal.lock);
            *(UInt32 *)outData = gHal.buffer_frames;
            pthread_mutex_unlock(&gHal.lock);
            *outDataSize = sizeof(UInt32);
            break;
        case kAudioDevicePropertyBufferFrameSizeRange: {
            if (inDataSize < sizeof(AudioValueRange)) { status = kAudioHardwareBadPropertySizeError; break; }
            AudioValueRange *r = (AudioValueRange *)outData;
            r->mMinimum = 256.0;
            r->mMaximum = 4096.0;
            *outDataSize = sizeof(AudioValueRange);
            break;
        }
        case kAudioDevicePropertyPreferredChannelsForStereo: {
            if (inDataSize < 2u * sizeof(UInt32)) { status = kAudioHardwareBadPropertySizeError; break; }
            UInt32 *ch = (UInt32 *)outData;
            ch[0] = 1u;
            ch[1] = 2u;
            *outDataSize = 2u * sizeof(UInt32);
            break;
        }
        case kAudioDevicePropertyPreferredChannelLayout: {
            if (inDataSize < sizeof(AudioChannelLayout)) { status = kAudioHardwareBadPropertySizeError; break; }
            AudioChannelLayout *lay = (AudioChannelLayout *)outData;
            memset(lay, 0, sizeof(*lay));
            lay->mChannelLayoutTag = (scope == kAudioObjectPropertyScopeInput)
                                         ? kAudioChannelLayoutTag_Mono
                                         : kAudioChannelLayoutTag_Stereo;
            *outDataSize = sizeof(AudioChannelLayout);
            break;
        }
        case kAudioDevicePropertyStreams: {
            AudioObjectID ids[2];
            uint32_t count = 0;
            if (scope == kAudioObjectPropertyScopeOutput) {
                ids[count++] = kObjStreamOutput;
            } else if (scope == kAudioObjectPropertyScopeInput) {
                ids[count++] = kObjStreamInput;
            } else {
                ids[count++] = kObjStreamOutput;
                ids[count++] = kObjStreamInput;
            }
            const uint32_t take = inDataSize / (uint32_t)sizeof(AudioObjectID);
            const uint32_t n = take < count ? take : count;
            if (n) memcpy(outData, ids, n * sizeof(AudioObjectID));
            *outDataSize = n * (uint32_t)sizeof(AudioObjectID);
            break;
        }
        case kAudioObjectPropertyControlList: {
            if (scope == kAudioObjectPropertyScopeInput) {
                *outDataSize = 0u;
            } else {
                const AudioObjectID ids[2] = { kObjVolumeOutput, kObjMuteOutput };
                const uint32_t take = inDataSize / (uint32_t)sizeof(AudioObjectID);
                const uint32_t n = take < 2u ? take : 2u;
                if (n) memcpy(outData, ids, n * sizeof(AudioObjectID));
                *outDataSize = n * (uint32_t)sizeof(AudioObjectID);
            }
            break;
        }
        case kAudioObjectPropertyOwnedObjects: {
            AudioObjectID ids[4];
            uint32_t count = 0;
            if (scope == kAudioObjectPropertyScopeInput) {
                ids[count++] = kObjStreamInput;
            } else if (scope == kAudioObjectPropertyScopeOutput) {
                ids[count++] = kObjStreamOutput;
                ids[count++] = kObjVolumeOutput;
                ids[count++] = kObjMuteOutput;
            } else {
                ids[count++] = kObjStreamOutput;
                ids[count++] = kObjVolumeOutput;
                ids[count++] = kObjMuteOutput;
                ids[count++] = kObjStreamInput;
            }
            const uint32_t take = inDataSize / (uint32_t)sizeof(AudioObjectID);
            const uint32_t n = take < count ? take : count;
            if (n) memcpy(outData, ids, n * sizeof(AudioObjectID));
            *outDataSize = n * (uint32_t)sizeof(AudioObjectID);
            break;
        }
        default:
            status = kAudioHardwareUnknownPropertyError;
            break;
        }
    } else if (inObjectID == kObjStreamOutput || inObjectID == kObjStreamInput) {
        const bool is_in = (inObjectID == kObjStreamInput);
        const uint32_t channels = is_in ? SHENG_AUDIO_IN_CHANNELS : SHENG_AUDIO_OUT_CHANNELS;
        switch (sel) {
        case kAudioObjectPropertyBaseClass:
            if (inDataSize < sizeof(AudioClassID)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(AudioClassID *)outData = kAudioObjectClassID;
            *outDataSize = sizeof(AudioClassID);
            break;
        case kAudioObjectPropertyClass:
            if (inDataSize < sizeof(AudioClassID)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(AudioClassID *)outData = kAudioStreamClassID;
            *outDataSize = sizeof(AudioClassID);
            break;
        case kAudioObjectPropertyOwner:
            if (inDataSize < sizeof(AudioObjectID)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(AudioObjectID *)outData = kObjDevice;
            *outDataSize = sizeof(AudioObjectID);
            break;
        case kAudioObjectPropertyName:
            if (inDataSize < sizeof(CFStringRef)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(CFStringRef *)outData = is_in ? CFSTR("Microphone") : CFSTR("Speaker");
            *outDataSize = sizeof(CFStringRef);
            break;
        case kAudioStreamPropertyIsActive:
            if (inDataSize < sizeof(UInt32)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(UInt32 *)outData = 1u;
            *outDataSize = sizeof(UInt32);
            break;
        case kAudioStreamPropertyDirection:
            if (inDataSize < sizeof(UInt32)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(UInt32 *)outData = is_in ? 1u : 0u; /* 0 = output, 1 = input */
            *outDataSize = sizeof(UInt32);
            break;
        case kAudioStreamPropertyTerminalType:
            if (inDataSize < sizeof(UInt32)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(UInt32 *)outData = is_in ? kAudioStreamTerminalTypeMicrophone : kAudioStreamTerminalTypeSpeaker;
            *outDataSize = sizeof(UInt32);
            break;
        case kAudioStreamPropertyStartingChannel:
            if (inDataSize < sizeof(UInt32)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(UInt32 *)outData = 1u;
            *outDataSize = sizeof(UInt32);
            break;
        case kAudioStreamPropertyLatency:
            if (inDataSize < sizeof(UInt32)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(UInt32 *)outData = 0u;
            *outDataSize = sizeof(UInt32);
            break;
        case kAudioStreamPropertyVirtualFormat:
        case kAudioStreamPropertyPhysicalFormat:
            if (inDataSize < sizeof(AudioStreamBasicDescription)) { status = kAudioHardwareBadPropertySizeError; break; }
            fill_stream_asbd((AudioStreamBasicDescription *)outData, channels);
            *outDataSize = sizeof(AudioStreamBasicDescription);
            break;
        case kAudioStreamPropertyAvailableVirtualFormats:
        case kAudioStreamPropertyAvailablePhysicalFormats: {
            if (inDataSize < sizeof(AudioStreamRangedDescription)) { status = kAudioHardwareBadPropertySizeError; break; }
            AudioStreamRangedDescription *rd = (AudioStreamRangedDescription *)outData;
            fill_stream_asbd(&rd->mFormat, channels);
            rd->mSampleRateRange.mMinimum = (Float64)SHENG_AUDIO_RATE;
            rd->mSampleRateRange.mMaximum = (Float64)SHENG_AUDIO_RATE;
            *outDataSize = sizeof(AudioStreamRangedDescription);
            break;
        }
        default:
            status = kAudioHardwareUnknownPropertyError;
            break;
        }
    } else if (inObjectID == kObjVolumeOutput) {
        switch (sel) {
        case kAudioObjectPropertyBaseClass:
            if (inDataSize < sizeof(AudioClassID)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(AudioClassID *)outData = kAudioLevelControlClassID;
            *outDataSize = sizeof(AudioClassID);
            break;
        case kAudioObjectPropertyClass:
            if (inDataSize < sizeof(AudioClassID)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(AudioClassID *)outData = kAudioVolumeControlClassID;
            *outDataSize = sizeof(AudioClassID);
            break;
        case kAudioObjectPropertyOwner:
            if (inDataSize < sizeof(AudioObjectID)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(AudioObjectID *)outData = kObjDevice;
            *outDataSize = sizeof(AudioObjectID);
            break;
        case kAudioControlPropertyScope:
            if (inDataSize < sizeof(AudioObjectPropertyScope)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(AudioObjectPropertyScope *)outData = kAudioObjectPropertyScopeOutput;
            *outDataSize = sizeof(AudioObjectPropertyScope);
            break;
        case kAudioControlPropertyElement:
            if (inDataSize < sizeof(AudioObjectPropertyElement)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(AudioObjectPropertyElement *)outData = kAudioObjectPropertyElementMain;
            *outDataSize = sizeof(AudioObjectPropertyElement);
            break;
        case kAudioLevelControlPropertyScalarValue:
            if (inDataSize < sizeof(Float32)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(Float32 *)outData = hal_get_volume_scalar();
            *outDataSize = sizeof(Float32);
            break;
        case kAudioLevelControlPropertyDecibelValue:
            if (inDataSize < sizeof(Float32)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(Float32 *)outData = sheng_hal_scalar_to_db(hal_get_volume_scalar());
            *outDataSize = sizeof(Float32);
            break;
        case kAudioLevelControlPropertyDecibelRange: {
            if (inDataSize < sizeof(AudioValueRange)) { status = kAudioHardwareBadPropertySizeError; break; }
            AudioValueRange *r = (AudioValueRange *)outData;
            r->mMinimum = (Float64)SHENG_HAL_MIN_DB;
            r->mMaximum = (Float64)SHENG_HAL_MAX_DB;
            *outDataSize = sizeof(AudioValueRange);
            break;
        }
        case kAudioLevelControlPropertyConvertScalarToDecibels:
            if (inDataSize < sizeof(Float32)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(Float32 *)outData = sheng_hal_scalar_to_db(*(const Float32 *)outData);
            *outDataSize = sizeof(Float32);
            break;
        case kAudioLevelControlPropertyConvertDecibelsToScalar:
            if (inDataSize < sizeof(Float32)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(Float32 *)outData = sheng_hal_db_to_scalar(*(const Float32 *)outData);
            *outDataSize = sizeof(Float32);
            break;
        default:
            status = kAudioHardwareUnknownPropertyError;
            break;
        }
    } else if (inObjectID == kObjMuteOutput) {
        switch (sel) {
        case kAudioObjectPropertyBaseClass:
            if (inDataSize < sizeof(AudioClassID)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(AudioClassID *)outData = kAudioBooleanControlClassID;
            *outDataSize = sizeof(AudioClassID);
            break;
        case kAudioObjectPropertyClass:
            if (inDataSize < sizeof(AudioClassID)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(AudioClassID *)outData = kAudioMuteControlClassID;
            *outDataSize = sizeof(AudioClassID);
            break;
        case kAudioObjectPropertyOwner:
            if (inDataSize < sizeof(AudioObjectID)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(AudioObjectID *)outData = kObjDevice;
            *outDataSize = sizeof(AudioObjectID);
            break;
        case kAudioControlPropertyScope:
            if (inDataSize < sizeof(AudioObjectPropertyScope)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(AudioObjectPropertyScope *)outData = kAudioObjectPropertyScopeOutput;
            *outDataSize = sizeof(AudioObjectPropertyScope);
            break;
        case kAudioControlPropertyElement:
            if (inDataSize < sizeof(AudioObjectPropertyElement)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(AudioObjectPropertyElement *)outData = kAudioObjectPropertyElementMain;
            *outDataSize = sizeof(AudioObjectPropertyElement);
            break;
        case kAudioBooleanControlPropertyValue:
            if (inDataSize < sizeof(UInt32)) { status = kAudioHardwareBadPropertySizeError; break; }
            *(UInt32 *)outData = atomic_load_explicit(&gHal.muted, memory_order_acquire) ? 1u : 0u;
            *outDataSize = sizeof(UInt32);
            break;
        default:
            status = kAudioHardwareUnknownPropertyError;
            break;
        }
    } else {
        status = kAudioHardwareBadObjectError;
    }

    diag_record_trace(inObjectID, inAddress, false, status != kAudioHardwareNoError);
    if (status == kAudioHardwareUnknownPropertyError) diag_record_unknown(inObjectID, inAddress);
    return status;
}

static OSStatus hal_SetPropertyData(AudioServerPlugInDriverRef inDriver, AudioObjectID inObjectID,
                                    pid_t inClientProcessID, const AudioObjectPropertyAddress *inAddress,
                                    UInt32 inQualifierDataSize, const void *inQualifierData,
                                    UInt32 inDataSize, const void *inData) {
    (void)inDriver; (void)inClientProcessID; (void)inQualifierDataSize; (void)inQualifierData;
    if (!inAddress || !inData) return kAudioHardwareIllegalOperationError;
    const AudioObjectPropertySelector sel = inAddress->mSelector;
    OSStatus status = kAudioHardwareUnknownPropertyError;

    if (inObjectID == kObjDevice) {
        if (sel == kAudioDevicePropertyNominalSampleRate) {
            if (inDataSize != sizeof(Float64)) status = kAudioHardwareBadPropertySizeError;
            else if (*(const Float64 *)inData == (Float64)SHENG_AUDIO_RATE) status = kAudioHardwareNoError;
            else status = kAudioDeviceUnsupportedFormatError;
        } else if (sel == kAudioDevicePropertyBufferFrameSize) {
            if (inDataSize != sizeof(UInt32)) {
                status = kAudioHardwareBadPropertySizeError;
            } else {
                UInt32 frames = *(const UInt32 *)inData;
                if (frames < 256u) frames = 256u;
                if (frames > 4096u) frames = 4096u;
                pthread_mutex_lock(&gHal.lock);
                gHal.buffer_frames = frames;
                pthread_mutex_unlock(&gHal.lock);
                status = kAudioHardwareNoError;
            }
        }
    } else if (inObjectID == kObjStreamOutput || inObjectID == kObjStreamInput) {
        if (sel == kAudioStreamPropertyVirtualFormat || sel == kAudioStreamPropertyPhysicalFormat) {
            if (inDataSize != sizeof(AudioStreamBasicDescription)) {
                status = kAudioHardwareBadPropertySizeError;
            } else {
                const AudioStreamBasicDescription *asbd = (const AudioStreamBasicDescription *)inData;
                const uint32_t want_ch = (inObjectID == kObjStreamInput) ? SHENG_AUDIO_IN_CHANNELS : SHENG_AUDIO_OUT_CHANNELS;
                if (asbd->mSampleRate == (Float64)SHENG_AUDIO_RATE && asbd->mFormatID == kAudioFormatLinearPCM &&
                    asbd->mChannelsPerFrame == want_ch && asbd->mBitsPerChannel == 32u) {
                    status = kAudioHardwareNoError;
                } else {
                    status = kAudioDeviceUnsupportedFormatError;
                }
            }
        }
    } else if (inObjectID == kObjVolumeOutput) {
        if (sel == kAudioLevelControlPropertyScalarValue || sel == kAudioLevelControlPropertyDecibelValue) {
            if (inDataSize != sizeof(Float32)) {
                status = kAudioHardwareBadPropertySizeError;
            } else {
                float val = *(const Float32 *)inData;
                float scalar = (sel == kAudioLevelControlPropertyDecibelValue)
                                   ? sheng_hal_db_to_scalar(val)
                                   : sheng_hal_clamp_f(val, 0.0f, 1.0f);
                hal_set_volume_scalar(scalar);
                if (gHal.diag) {
                    gHal.diag->volume_milli = (uint32_t)(scalar * 1000.0f + 0.5f);
                    __atomic_fetch_add(&gHal.diag->volume_sets, 1u, __ATOMIC_ACQ_REL);
                }
                notify_property_async(kObjVolumeOutput, kAudioLevelControlPropertyScalarValue, kAudioObjectPropertyScopeGlobal);
                notify_property_async(kObjVolumeOutput, kAudioLevelControlPropertyDecibelValue, kAudioObjectPropertyScopeGlobal);
                status = kAudioHardwareNoError;
            }
        }
    } else if (inObjectID == kObjMuteOutput) {
        if (sel == kAudioBooleanControlPropertyValue) {
            if (inDataSize != sizeof(UInt32)) {
                status = kAudioHardwareBadPropertySizeError;
            } else {
                uint32_t m = (*(const UInt32 *)inData) ? 1u : 0u;
                atomic_store_explicit(&gHal.muted, m, memory_order_release);
                notify_property_async(kObjMuteOutput, kAudioBooleanControlPropertyValue, kAudioObjectPropertyScopeGlobal);
                status = kAudioHardwareNoError;
            }
        }
    } else {
        status = kAudioHardwareBadObjectError;
    }

    diag_record_trace(inObjectID, inAddress, true, status != kAudioHardwareNoError);
    return status;
}

/* ---- IO Operations ---- */

static OSStatus hal_StartIO(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID, UInt32 inClientID) {
    (void)inDriver; (void)inClientID;
    if (inDeviceObjectID != kObjDevice) return kAudioHardwareBadDeviceError;

    pthread_mutex_lock(&gHal.lock);
    if (!connect_service_locked()) {
        pthread_mutex_unlock(&gHal.lock);
        return kAudioHardwareUnspecifiedError;
    }
    if (gHal.io_clients == 0u) {
        const uint64_t now = mach_absolute_time();
        gHal.io_start_frame = sheng_hal_frames_now(gHal.ctl->out_anchor_host, now, gHal.ctl->ticks_per_frame_q32);
        gHal.io_seed++;
        if (gHal.diag) {
            gHal.diag->last_end = 0u;
            gHal.diag->last_host = 0u;
        }
        kern_return_t kr = gIo.IOConnectCallScalarMethod(gHal.conn, ShengAudioStartOutput, NULL, 0u, NULL, NULL);
        if (kr != KERN_SUCCESS) {
            pthread_mutex_unlock(&gHal.lock);
            return kAudioHardwareUnspecifiedError;
        }
        gHal.input_started = false;
        if ((__atomic_load_n(&gHal.ctl->state, __ATOMIC_ACQUIRE) & ShengAudioInputReady) && gHal.in_ring) {
            if (gIo.IOConnectCallScalarMethod(gHal.conn, ShengAudioStartInput, NULL, 0u, NULL, NULL) == KERN_SUCCESS) {
                gHal.input_started = true;
            }
        }
        atomic_store_explicit(&gHal.io_running, 1u, memory_order_release);
    }
    gHal.io_clients++;
    pthread_mutex_unlock(&gHal.lock);
    return kAudioHardwareNoError;
}

static OSStatus hal_StopIO(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID, UInt32 inClientID) {
    (void)inDriver; (void)inClientID;
    if (inDeviceObjectID != kObjDevice) return kAudioHardwareBadDeviceError;

    pthread_mutex_lock(&gHal.lock);
    if (gHal.io_clients > 0u) {
        gHal.io_clients--;
        if (gHal.io_clients == 0u) {
            atomic_store_explicit(&gHal.io_running, 0u, memory_order_release);
            if (gHal.connected) {
                (void)gIo.IOConnectCallScalarMethod(gHal.conn, ShengAudioStopOutput, NULL, 0u, NULL, NULL);
                if (gHal.input_started) {
                    (void)gIo.IOConnectCallScalarMethod(gHal.conn, ShengAudioStopInput, NULL, 0u, NULL, NULL);
                    gHal.input_started = false;
                }
            }
        }
    }
    pthread_mutex_unlock(&gHal.lock);
    return kAudioHardwareNoError;
}

static OSStatus hal_GetZeroTimeStamp(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID,
                                     UInt32 inClientID, Float64 *outSampleTime, UInt64 *outHostTime,
                                     UInt64 *outSeed) {
    (void)inDriver; (void)inClientID;
    if (inDeviceObjectID != kObjDevice || !gHal.ctl) return kAudioHardwareBadDeviceError;
    const uint64_t now = mach_absolute_time();
    sheng_hal_zero_timestamp(gHal.ctl->out_anchor_host, gHal.ctl->ticks_per_frame_q32,
                             gHal.io_start_frame, current_ring_frames(), now, outSampleTime, outHostTime);
    if (outSeed) *outSeed = gHal.io_seed;
    return kAudioHardwareNoError;
}

static OSStatus hal_WillDoIOOperation(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID,
                                      UInt32 inClientID, UInt32 inOperationID, Boolean *outWillDo,
                                      Boolean *outWillDoInPlace) {
    (void)inDriver; (void)inDeviceObjectID; (void)inClientID;
    if (!outWillDo || !outWillDoInPlace) return kAudioHardwareIllegalOperationError;
    if (inOperationID == kAudioServerPlugInIOOperationWriteMix ||
        inOperationID == kAudioServerPlugInIOOperationReadInput) {
        *outWillDo = true;
        *outWillDoInPlace = true;
    } else {
        *outWillDo = false;
        *outWillDoInPlace = true;
    }
    return kAudioHardwareNoError;
}

static OSStatus hal_BeginIOOperation(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID,
                                     UInt32 inClientID, UInt32 inOperationID, UInt32 inIOBufferFrameSize,
                                     const AudioServerPlugInIOCycleInfo *inIOCycleInfo) {
    (void)inDriver; (void)inDeviceObjectID; (void)inClientID; (void)inOperationID;
    (void)inIOBufferFrameSize; (void)inIOCycleInfo;
    return kAudioHardwareNoError;
}

static void sample_io_thread_info(ShengAudioDiag *dg) {
    mach_port_t self = mach_thread_self();
    thread_extended_info_data_t ext;
    mach_msg_type_number_t cnt = THREAD_EXTENDED_INFO_COUNT;
    if (thread_info(self, THREAD_EXTENDED_INFO, (thread_info_t)&ext, &cnt) == KERN_SUCCESS) {
        dg->io_pri = ext.pth_curpri;
        dg->io_base = ext.pth_priority;
        dg->io_policy = ext.pth_policy;
        if (ext.pth_curpri < dg->io_pri_min) dg->io_pri_min = ext.pth_curpri;
    }
    thread_time_constraint_policy_data_t tc;
    cnt = THREAD_TIME_CONSTRAINT_POLICY_COUNT;
    boolean_t get_default = FALSE;
    if (thread_policy_get(self, THREAD_TIME_CONSTRAINT_POLICY, (thread_policy_t)&tc, &cnt, &get_default) == KERN_SUCCESS &&
        !get_default) {
        dg->io_tc = 1;
        dg->io_period = tc.period;
        dg->io_computation = tc.computation;
        dg->io_constraint = tc.constraint;
    }
    mach_port_deallocate(mach_task_self(), self);
}

static OSStatus hal_DoIOOperation(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID,
                                  AudioObjectID inStreamObjectID, UInt32 inClientID, UInt32 inOperationID,
                                  UInt32 inIOBufferFrameSize, const AudioServerPlugInIOCycleInfo *inIOCycleInfo,
                                  void *ioMainBuffer, void *ioSecondaryBuffer) {
    (void)inDriver; (void)inClientID; (void)ioSecondaryBuffer;
    if (inDeviceObjectID != kObjDevice || !inIOCycleInfo || !ioMainBuffer || !gHal.ctl) {
        return kAudioHardwareBadObjectError;
    }

    ShengAudioControl *ctl = gHal.ctl;
    ShengAudioDiag *dg = gHal.diag;
    const uint32_t ring_frames = current_ring_frames();
    const uint64_t now_host = mach_absolute_time();
    const uint64_t now_frame = sheng_hal_frames_now(ctl->out_anchor_host, now_host, ctl->ticks_per_frame_q32);

    if (inOperationID == kAudioServerPlugInIOOperationWriteMix && inStreamObjectID == kObjStreamOutput) {
        const uint64_t rel_out = inIOCycleInfo->mOutputTime.mSampleTime >= 0.0
                                     ? (uint64_t)inIOCycleInfo->mOutputTime.mSampleTime
                                     : 0u;
        const uint64_t start_frame = gHal.io_start_frame + rel_out;
        const uint64_t end_frame = start_frame + (uint64_t)inIOBufferFrameSize;

        const float gain = sheng_hal_gain_from_scalar(hal_get_volume_scalar(),
                                                      atomic_load_explicit(&gHal.muted, memory_order_acquire) != 0u);
        const uint32_t peak = sheng_hal_mix_write_stereo(gHal.out_ring, ring_frames, start_frame,
                                                         (const float *)ioMainBuffer, inIOBufferFrameSize, gain);
        atomic_thread_fence(memory_order_release);

        if (end_frame > ctl->out_written) ctl->out_written = end_frame;
        ctl->out_written_host = now_host;

        if (dg) {
            const uint32_t w = dg->writes;
            dg->io_frames = inIOBufferFrameSize;
            dg->frames_total += inIOBufferFrameSize;
            if (peak > dg->mix_peak) dg->mix_peak = peak;

            const int64_t ahead64 = (int64_t)start_frame - (int64_t)now_frame;
            const int32_t ahead = ahead64 > 0x7fffffff ? 0x7fffffff : (ahead64 < -0x7fffffff ? -0x7fffffff : (int32_t)ahead64);
            if (ahead < dg->ahead_min) dg->ahead_min = ahead;
            if (ahead > dg->ahead_max) dg->ahead_max = ahead;

            const uint64_t cur_rel = inIOCycleInfo->mCurrentTime.mSampleTime >= 0.0
                                         ? (uint64_t)inIOCycleInfo->mCurrentTime.mSampleTime
                                         : 0u;
            const int64_t skew64 = (int64_t)(gHal.io_start_frame + cur_rel) - (int64_t)now_frame;
            const int32_t skew = skew64 > 0x7fffffff ? 0x7fffffff : (skew64 < -0x7fffffff ? -0x7fffffff : (int32_t)skew64);
            if (skew < dg->skew_min) dg->skew_min = skew;
            if (skew > dg->skew_max) dg->skew_max = skew;

            if (dg->last_end) {
                if (start_frame < dg->last_end) {
                    const uint32_t back = (uint32_t)(dg->last_end - start_frame);
                    dg->overlaps++;
                    if (back > dg->overlap_max) dg->overlap_max = back;
                } else if (start_frame > dg->last_end) {
                    dg->gaps++;
                    dg->gap_frames += (uint32_t)(start_frame - dg->last_end);
                }
            }
            if (dg->last_host && now_host > dg->last_host && gHal.tb.denom) {
                const uint64_t dt_ns = ((now_host - dg->last_host) * gHal.tb.numer) / gHal.tb.denom;
                dg->interval[sheng_hal_interval_bucket(dt_ns / 1000000u)]++;
            }
            if (end_frame > dg->last_end) dg->last_end = end_frame;
            dg->last_host = now_host;
            if ((w & 127u) == 0u) sample_io_thread_info(dg);
            __atomic_store_n(&dg->writes, w + 1u, __ATOMIC_RELEASE);
        }
        return kAudioHardwareNoError;
    }

    if (inOperationID == kAudioServerPlugInIOOperationReadInput && inStreamObjectID == kObjStreamInput) {
        if (!(__atomic_load_n(&ctl->state, __ATOMIC_ACQUIRE) & ShengAudioInputReady) || !gHal.in_ring) {
            memset(ioMainBuffer, 0, (size_t)inIOBufferFrameSize * sizeof(float));
            return kAudioHardwareNoError;
        }
        const uint64_t rel_in = inIOCycleInfo->mInputTime.mSampleTime >= 0.0
                                    ? (uint64_t)inIOCycleInfo->mInputTime.mSampleTime
                                    : 0u;
        const uint64_t start_frame = gHal.io_start_frame + rel_in;
        const uint64_t end_frame = start_frame + (uint64_t)inIOBufferFrameSize;
        if (end_frame > ctl->in_written && dg) dg->in_misses++;
        if (dg) {
            const int64_t behind64 = (int64_t)now_frame - (int64_t)start_frame;
            const int32_t behind = behind64 > 0x7fffffff ? 0x7fffffff : (behind64 < -0x7fffffff ? -0x7fffffff : (int32_t)behind64);
            if (behind < dg->behind_min) dg->behind_min = behind;
            if (behind > dg->behind_max) dg->behind_max = behind;
        }
        sheng_hal_read_capture_mono(gHal.in_ring, ring_frames, start_frame, (float *)ioMainBuffer, inIOBufferFrameSize);
        return kAudioHardwareNoError;
    }

    return kAudioHardwareNoError;
}

static OSStatus hal_EndIOOperation(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID,
                                   UInt32 inClientID, UInt32 inOperationID, UInt32 inIOBufferFrameSize,
                                   const AudioServerPlugInIOCycleInfo *inIOCycleInfo) {
    (void)inDriver; (void)inDeviceObjectID; (void)inClientID; (void)inOperationID;
    (void)inIOBufferFrameSize; (void)inIOCycleInfo;
    return kAudioHardwareNoError;
}

/* ---- Interface Table & Factory Entry Point ---- */

static AudioServerPlugInDriverInterface gDriverInterface = {
    ._reserved = NULL,
    .QueryInterface = hal_QueryInterface,
    .AddRef = hal_AddRef,
    .Release = hal_Release,
    .Initialize = hal_Initialize,
    .CreateDevice = hal_CreateDevice,
    .DestroyDevice = hal_DestroyDevice,
    .AddDeviceClient = hal_AddDeviceClient,
    .RemoveDeviceClient = hal_RemoveDeviceClient,
    .PerformDeviceConfigurationChange = hal_PerformDeviceConfigurationChange,
    .AbortDeviceConfigurationChange = hal_AbortDeviceConfigurationChange,
    .HasProperty = hal_HasProperty,
    .IsPropertySettable = hal_IsPropertySettable,
    .GetPropertyDataSize = hal_GetPropertyDataSize,
    .GetPropertyData = hal_GetPropertyData,
    .SetPropertyData = hal_SetPropertyData,
    .StartIO = hal_StartIO,
    .StopIO = hal_StopIO,
    .GetZeroTimeStamp = hal_GetZeroTimeStamp,
    .WillDoIOOperation = hal_WillDoIOOperation,
    .BeginIOOperation = hal_BeginIOOperation,
    .DoIOOperation = hal_DoIOOperation,
    .EndIOOperation = hal_EndIOOperation,
};

__attribute__((visibility("default")))
void *ShengAudioPlugIn_Create(CFAllocatorRef inAllocator, CFUUIDRef inRequestedTypeUUID) {
    (void)inAllocator;
    if (!inRequestedTypeUUID) return NULL;
    CFUUIDRef expected = CFUUIDCreateFromUUIDBytes(NULL, kPlugInTypeUUIDBytes);
    if (!expected) return NULL;
    bool ok = CFEqual(inRequestedTypeUUID, expected);
    CFRelease(expected);
    return ok ? (void *)&gDriverInterfacePtr : NULL;
}
