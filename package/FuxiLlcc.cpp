/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* The system level cache of the SM8550, set up as the stock kernel does when its driver loads (MiCode fuxi-t-oss
 * drivers/soc/qcom/llcc-qcom.c qcom_llcc_cfg_program with kalama_data; kalama.dtsi cache-controller@25000000 "qcom,llcc-v41",
 * cap-based-alloc-and-pwr-collapse): every client's slice gets its size, priority and ways, and the slices marked activate_on_init are
 * switched on. Among these is the 5 MB slice of the CPUs: without it every miss of the L3 goes to DRAM.
 * The GPU's two slices are switched on by GpuLlcc.h, which accepts the configuration written here.
 * kern.unixnu_llcc shows the slices; fuxi_llcc_slice switches one off and on for a measurement. */
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <stdint.h>

#define LLCC_RO_CONST __attribute__((section("__DATA_CONST,__const")))

extern "C" {
void fuxi_llcc_start(void);
int fuxi_llcc_slice(unsigned slice, int on);
int fuxi_llcc_steps(unsigned steps);
size_t fuxi_llcc_text(char *out, size_t capacity);
}

namespace {
constexpr uint64_t kBase = 0x25000000, kBroadcast = 0x25800000;
constexpr uint32_t kBroadcastBytes = 0x200000, kStatus0 = 0x3400c, kStatus0Bytes = 0x35000;
constexpr uint32_t kWriteScidEnable = 0x21f20, kWriteScidCacheable = 0x21f2c, kDisableCapAlloc = 0x21f00;
const uint32_t kAlgorithm[] LLCC_RO_CONST = {0x21f0c, 0x21f10, 0x21f14, 0x21f18, 0x21f1c, 0x21f24, 0x21f28, 0x21f30};   // CFG1 to CFG8
constexpr uint32_t control(unsigned slice) {return slice * 0x1000;}
constexpr uint32_t status(unsigned slice) {return 4 + slice * 0x1000;}
constexpr uint32_t clear(unsigned slice) {return 8 + slice * 0x1000;}
constexpr uint32_t attr0(unsigned slice) {return 0x21000 + 8 * slice;}
constexpr uint32_t attr1(unsigned slice) {return 0x21004 + 8 * slice;}
constexpr uint32_t attr2(unsigned slice) {return 0x21100 + 4 * slice;}

// kalama_data: slice, priority, fixed size, cache mode, size in KB, bonus ways. None has reserved ways.
struct Slice {uint8_t id, priority, fixedSize, mode; uint16_t kb; uint32_t ways;};
const Slice slices[] LLCC_RO_CONST = {
    {1, 1, 0, 0, 5120, 0xffffff},       // CPUSS
    {2, 4, 1, 0, 512, 0xffffff},        // VIDSC0
    {6, 1, 1, 0, 1024, 0xffffff},       // AUDIO
    {25, 4, 0, 0, 1024, 0xffffff},      // MDMHPGRW
    {26, 1, 1, 0, 1024, 0xffffff},      // MDMHW
    {10, 1, 1, 0, 4096, 0xffffff},      // CMPT
    {11, 1, 1, 0, 512, 0xffffff},       // GPUHTW
    {9, 1, 0, 0, 3096, 0xffffff},       // GPU
    {18, 1, 1, 0, 512, 0xffffff},       // MMUHWT
    {16, 1, 1, 2, 6144, 0xffffff},      // DISP
    {27, 0, 1, 0, 1024, 0xf00000},      // MDMPNG
    {22, 1, 1, 0, 1024, 0xffffff},      // AUDHW
    {8, 4, 1, 0, 256, 0xffffff},        // CVP
    {29, 1, 1, 0, 64, 0xf00000},        // MDMVPE
    {31, 1, 1, 0, 512, 0xffffff},       // WRTCH
    {4, 4, 1, 0, 256, 0xf},             // CAMEXP0
    {5, 1, 1, 0, 512, 0xffffff},        // CPUHWT
    {7, 3, 1, 2, 3200, 0xfffff0},       // CAMEXP1
    {17, 4, 1, 0, 256, 0xffffff},       // CMPTHCP
    {30, 4, 1, 0, 128, 0xffffff},       // LCPDARE
    {3, 1, 1, 2, 3072, 0xfe01ff},       // AENPU
    {12, 7, 1, 0, 1792, 0xfe00},        // ISLAND1
    {15, 7, 1, 0, 256, 0x10000},        // ISLAND4
    {19, 3, 1, 2, 3200, 0xfffff0},      // CAMEXP2
    {20, 2, 1, 2, 3200, 0xfffff0},      // CAMEXP3
    {21, 2, 1, 2, 3200, 0xfffff0},      // CAMEXP4
    {23, 4, 1, 0, 1024, 0xffffff},      // DISP_WB
    {24, 1, 1, 2, 6144, 0xffffff},      // DISP_1
    {28, 4, 1, 0, 256, 0xffffff},       // VIDVSP
};
constexpr unsigned kSlices = sizeof slices / sizeof slices[0];
// The flag columns as one bit per slice. The eight algorithm registers end up 0: the stock driver writes each of them whole for one slice
// after the other, and the last one has none of these flags.
constexpr uint32_t kActivateOnInit = 0xc0040022, kWriteScid = 0x202, kWriteScidCache = 0x200, kNoCapAlloc = 0x0;
constexpr uint32_t kActive = 1u << 0, kInactive = 1u << 1, kComplete = 1u << 4;     // TRP_STATUS

IOMemoryMap *gMap;
IOLock *gLock;
uint32_t gBefore[kSlices][4];      // attributes 0 to 2 and the status as the boot loader left them
int gError = -ENODEV;
uint32_t gBanks;

volatile uint32_t &reg(uint32_t offset) {return *reinterpret_cast<volatile uint32_t *>(gMap->getVirtualAddress() + offset);}
void write(uint32_t offset, uint32_t value) {
    reg(offset) = value;
    __asm__ volatile("dsb sy" ::: "memory");
}
// The control page of a slice. The stock driver touches only those it switches; reading one of another processor's resets the phone.
uint32_t ownStatus(unsigned slice) {return kActivateOnInit & 1u << slice ? reg(status(slice)) : 0u;}
bool poll(uint32_t offset, uint32_t bit, bool set) {
    for (unsigned us = 0; us <= 100; ++us) {
        if (!!(reg(offset) & bit) == set) return true;
        IODelay(1);
    }
    return false;
}
// llcc_update_act_ctrl
int switchSlice(unsigned slice, bool on) {
    const uint32_t opcode = (on ? 1u : 2u) << 1;
    write(control(slice), opcode | 1u);
    write(control(slice), opcode);
    if (!poll(status(slice), kComplete, true)) return -ETIMEDOUT;
    const bool done = poll(status(slice), on ? kInactive : kActive, false);
    write(clear(slice), 1);
    return done ? 0 : -ETIMEDOUT;
}

// The steps of qcom_llcc_cfg_program, one bit each, so that a measurement can run them one by one.
enum {StepFlags = 1, StepCpuSize = 2, StepSizes = 4, StepCpuOn = 8, StepOthersOn = 16};
int runSteps(unsigned steps) {
    int result = 0;
    if (steps & StepFlags) {
        write(kWriteScidEnable, kWriteScid);
        write(kWriteScidCacheable, kWriteScidCache);
        write(kDisableCapAlloc, kNoCapAlloc);
        for (uint32_t offset : kAlgorithm) write(offset, 0);
    }
    for (const Slice &s : slices) {
        const bool cpu = s.id == 1;
        if (steps & (cpu ? StepCpuSize : StepSizes)) {
            const uint32_t lines = (uint32_t)s.kb * 1024u / gBanks / 64u;
            write(attr1(s.id), lines << 16 | (uint32_t)s.priority << 4 | (uint32_t)s.fixedSize << 3 | s.mode);
            write(attr0(s.id), 0);
            write(attr2(s.id), s.ways);
        }
        if (!(steps & (cpu ? StepCpuOn : StepOthersOn)) || !(kActivateOnInit & 1u << s.id)) continue;
        if (const int error = switchSlice(s.id, true)) {
            result = error;
            IOLog("[fuxi-llcc] slice %u: error %d\n", s.id, error);
        }
    }
    return result;
}
}

extern "C" void fuxi_llcc_start(void) {
    if (gMap) return;
    unsigned steps = StepFlags | StepCpuSize | StepCpuOn;      // the CPUs' part; fuxi-llcc=0 leaves everything alone
    PE_parse_boot_argn("fuxi-llcc", &steps, sizeof steps);
    IODeviceMemory *memory = IODeviceMemory::withRange(kBase, kStatus0Bytes);
    IOMemoryMap *first = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache | kIOMapReadOnly) : nullptr;
    if (memory) memory->release();
    gBanks = first ? *reinterpret_cast<volatile uint32_t *>(first->getVirtualAddress() + kStatus0) >> 28 : 0;
    if (first) first->release();
    gLock = IOLockAlloc();
    memory = IODeviceMemory::withRange(kBroadcast, kBroadcastBytes);
    if (gBanks && gLock) gMap = memory ? memory->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (memory) memory->release();
    if (!gMap) {
        IOLog("[fuxi-llcc] not set up, %u banks\n", gBanks);
        return;
    }
    for (unsigned i = 0; i < kSlices; ++i) {
        const unsigned s = slices[i].id;
        gBefore[i][0] = reg(attr0(s));
        gBefore[i][1] = reg(attr1(s));
        gBefore[i][2] = reg(attr2(s));
        gBefore[i][3] = ownStatus(s);
    }
    gError = runSteps(steps);
}

extern "C" int fuxi_llcc_steps(unsigned steps) {
    if (!gMap) return -ENODEV;
    IOLockLock(gLock);
    const int error = runSteps(steps);
    IOLockUnlock(gLock);
    return error;
}

extern "C" int fuxi_llcc_slice(unsigned slice, int on) {
    if (!gMap || slice > 31 || !(kActivateOnInit & 1u << slice)) return -EINVAL;
    IOLockLock(gLock);
    const int error = switchSlice(slice, on != 0);
    IOLockUnlock(gLock);
    return error;
}

extern "C" size_t fuxi_llcc_text(char *out, size_t capacity) {
    if (!out || !capacity) return 0;
    size_t n = (size_t)scnprintf(out, capacity, "error=%d banks=%u\n", gError, gBanks);
    if (gMap) {
        n += (size_t)scnprintf(out + n, capacity - n, "wrsc=%#x cacheable=%#x discap=%#x algo", reg(kWriteScidEnable), reg(kWriteScidCacheable), reg(kDisableCapAlloc));
        for (uint32_t offset : kAlgorithm) n += (size_t)scnprintf(out + n, capacity - n, " %#x", reg(offset));
        n += (size_t)scnprintf(out + n, capacity - n, "\n");
    }
    for (unsigned i = 0; gMap && i < kSlices; ++i) {
        const unsigned s = slices[i].id;
        n += (size_t)scnprintf(out + n, capacity - n, "slice %u kb=%u before=%#x,%#x,%#x status=%#x now=%#x,%#x,%#x status=%#x\n", s, slices[i].kb,
                               gBefore[i][0], gBefore[i][1], gBefore[i][2], gBefore[i][3], reg(attr0(s)), reg(attr1(s)), reg(attr2(s)), ownStatus(s));
    }
    return n + 1;
}
