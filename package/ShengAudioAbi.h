/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The interface between the sheng audio service (AudioProbe.cpp, IOKit class ShengAudio) and the audio server plug-in that iOS loads
 * (hal/ShengAudioPlugIn.c). The plug-in opens the service, maps three memory types and starts and stops each direction.
 *
 * Memory type 0 is the control page; 1 the playback ring; 2 the capture ring. Rings hold 16-bit little-endian interleaved samples,
 * ring_frames frames each. Sample time t lives at frame t % ring_frames. Sample time 0 of a direction is the frame the DSP plays (or
 * captures) at host time anchor_host of that direction; one frame lasts ticks_per_frame_q32 / 2^32 host ticks. The anchors are set
 * once, when the service starts, so one timeline holds for the whole boot; the service clears each playback period once it has taken it. The service consumes
 * playback frames lead_frames ahead of the play position and fills capture frames lead_frames behind it, so the plug-in writes at least
 * lead_frames ahead and reads at least lead_frames behind. */
#ifndef SHENG_AUDIO_ABI_H
#define SHENG_AUDIO_ABI_H
#include <stdint.h>

#define SHENG_AUDIO_CLASS "ShengAudio"
#define SHENG_AUDIO_MAGIC 0x53484155u        /* 'SHAU' */
#define SHENG_AUDIO_VERSION 1u
#define SHENG_AUDIO_RATE 48000u
#define SHENG_AUDIO_OUT_CHANNELS 2u
#define SHENG_AUDIO_IN_CHANNELS 1u
#define SHENG_AUDIO_PERIOD_FRAMES 480u        /* 10 ms */
#define SHENG_AUDIO_RING_FRAMES 65536u        /* 1.37 s: room for the 300 ms lead and the audio server's late IO cycles */

enum {ShengAudioMemoryControl = 0, ShengAudioMemoryOutput = 1, ShengAudioMemoryInput = 2};
enum {ShengAudioStartOutput = 0, ShengAudioStopOutput = 1, ShengAudioStartInput = 2, ShengAudioStopInput = 3};
/* Selector 4 rewrites a 24 MHz (or 1/24 MHz) double host-clock constant to this board's timer frequency (19.2 MHz).
 * Selector 5 triggers PM8550B haptics: (amp 0..255, duration_ms).
 * Selector 6 rewrites a whitelisted inlined 24 MHz 125/3 or 3/125 ARM64 instruction to exact 19.2 MHz (625/12 or 12/625):
 * scalarInput = (user_va, expected_insn, replacement_insn). */
enum {ShengAudioSetHostClock = 4, ShengAudioSetHaptic = 5, ShengAudioPatchInsn = 6};
enum {ShengAudioOutputRunning = 1u << 0, ShengAudioInputRunning = 1u << 1, ShengAudioOutputReady = 1u << 2, ShengAudioInputReady = 1u << 3};

typedef struct {
    uint32_t magic, version;
    uint32_t rate, out_channels, in_channels, period_frames, ring_frames, lead_frames;
    volatile uint32_t state;                 /* ShengAudio*Running / *Ready bits */
    uint32_t reserved0;
    uint64_t ticks_per_frame_q32;            /* host ticks per frame, 32.32 fixed point */
    volatile uint64_t out_anchor_host, in_anchor_host;
    volatile uint64_t out_frames, in_frames; /* frames the service consumed / produced so far */
    volatile uint32_t out_late, in_late;     /* periods the service had to send or deliver without fresh data */
    volatile uint32_t out_seq, in_seq;       /* incremented around anchor updates (odd while writing) */
    volatile uint64_t out_written;           /* the plug-in: the sample time after the last frame it wrote */
    volatile uint64_t in_written;            /* the service: the sample time after the last captured frame in the ring */
    volatile uint64_t out_written_host;      /* the plug-in: host time of its last write */
    volatile uint32_t out_holes;             /* the service: written periods that held a run of 64 or more silent frames */
} ShengAudioControl;

/* Second half of the control page: the plug-in records what the audio server asked for and it does not answer (selector, object id
 * << 24 | scope fourcc's first byte), so the kernel log names them without the unified log. */
#define SHENG_AUDIO_DIAG_OFFSET 2048u
#define SHENG_AUDIO_DIAG_SLOTS 32u
typedef struct {
    volatile uint32_t count, loads;
    volatile uint32_t selector[SHENG_AUDIO_DIAG_SLOTS], where[SHENG_AUDIO_DIAG_SLOTS];
    volatile uint32_t volume_milli, volume_sets;  /* the output volume (scalar x 1000) and how often the audio server set it */
    volatile uint32_t mix_peak;                   /* the largest output sample before the volume, x 32767 */
    volatile uint32_t in_misses;                  /* input reads that asked for frames the service had not captured yet */
    /* How far ahead of the play position the audio server writes (output time minus now, frames) and how far behind it reads, the
     * least and most of each, and the frames of the last write. */
    volatile int32_t ahead_min, ahead_max, behind_min, behind_max;
    volatile uint32_t io_frames, writes;
    /* Writes that began inside frames already written (another IO context of the audio server mixing into the same ring), and the most
     * frames such a write went back. */
    volatile uint32_t overlaps, overlap_max;
    /* Every frame written; writes that began past the end of the one before (a skipped stretch) and the frames skipped; the time from
     * one write to the next in buckets below 15, 25, 40, 80 and 160 ms and above (one IO cycle of 1024 frames is 21.3 ms). */
    volatile uint32_t frames_total, gaps, gap_frames;
    volatile uint32_t interval[6];
    volatile uint64_t last_end, last_host;
    volatile int32_t skew_min, skew_max;          /* the audio server's current sample time minus the timeline's, least and most */
    /* The audio server's IO thread as the plug-in sees it: current and base priority, scheduling policy, whether it has a time constraint
     * and that constraint's period, computation and constraint (host ticks); the lowest current priority seen. */
    volatile int32_t io_pri, io_base, io_policy, io_tc, io_pri_min;
    volatile uint32_t io_period, io_computation, io_constraint;
    /* CoreAudio's host clock frequency (Hz) after the plug-in asked the service to set it, and that request's result (0 done, -1 the
     * constant was not found, else the kernel's return). */
    volatile uint32_t host_clock;
    volatile int32_t host_clock_result;
    /* fuxi: live VirtualAudio.plugin state sampled in-process by ShengAudioPlugIn (UUID-guarded for V57AP 24A446). */
    volatile uint32_t va_state;                   /* 0=not found, 1=uuid/layout mismatch, 2=V57AP 24A446 matched */
    volatile uint32_t va_flags;                   /* b0=virt b1=virt_g b2=pid_g b3=hdm_g b4=pm b5=definit b6=rtr b7=srzl b8=pm_lst b9=usb_sup */
    volatile uint32_t va_pid;                     /* gProductType (+0x7544d0) */
    volatile uint32_t va_aid;                     /* gAcousticID (+0x7545e0) */
    volatile uint32_t va_hdm_filter;              /* HALDeviceManager.mDeviceFilter (+0x752d28) */
    volatile uint32_t va_hdm_devs;                /* HALDeviceManager.mCachedDevices.size() (+0x752d20) */
    volatile uint32_t va_pm_ports;                /* sPortManager->mPorts.size() ([pm+0x120..0x128]) */
    volatile uint32_t va_pm_p0;                   /* first non-pnull (or first) port 4CC in sPortManager->mPorts */
    volatile uint32_t va_pm_p1;                   /* second non-pnull (or second) port 4CC in sPortManager->mPorts */
    volatile uint32_t va_pm_avail;                /* [15:0]=port avail mask, [23:16]=dev0 mPorts, [31:24]=dev1 mPorts */
    volatile uint32_t va_pm_lists;                /* packed sPortManager list/map sizes: +168 | +208<<8 | +220<<16 | +258<<24 */
    volatile uint32_t va_ca_info;                 /* [7:0]=vaPlugInID [15:8]=sysDevs [23:16]=custN [24]=hasSrzl [25]=setSrzl [26]=hasVain [27]=hasCust */
    volatile uint32_t va_ca_srzl;                 /* 'srzl' size (16) or exact CoreAudio OSStatus error */
    volatile uint32_t va_ca_vain;                 /* 'vain' value (0=Initialized, 1=NotInit) or exact CoreAudio OSStatus error */
    volatile uint32_t va_ca_dev;                  /* [15:0]=defaultVADID ('duid') [31:16]=vaPlugIn 'dev#' count */
    volatile uint32_t cur_peak;                   /* fuxi: per-log-window output mix peak (reset by kernel halDiagRows) */
} ShengAudioDiag;
#if defined(__cplusplus)
static_assert(sizeof(ShengAudioDiag) <= 512u, "ShengAudioDiag overlaps ShengAudioTrace");
#elif defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(sizeof(ShengAudioDiag) <= 512u, "ShengAudioDiag overlaps ShengAudioTrace");
#endif
/* After it, every distinct property access in the order the audio server made it: selector, then object << 24 | scope's first byte << 16 |
 * kind (1 set, 0 get) | 2 if it failed. */
#define SHENG_AUDIO_TRACE_OFFSET 2560u
#define SHENG_AUDIO_TRACE_SLOTS 128u
typedef struct {
    volatile uint32_t count;
    volatile uint32_t entry[SHENG_AUDIO_TRACE_SLOTS][2];
} ShengAudioTrace;

/* fuxi: after the trace, the last paths VirtualAudio failed to fopen (plug-in arm64e hook), NUL-terminated, the end of the path kept. */
#define SHENG_AUDIO_PATHS_OFFSET 3600u
#define SHENG_AUDIO_PATHS_SLOTS 3u
#define SHENG_AUDIO_PATH_BYTES 160u

#endif
