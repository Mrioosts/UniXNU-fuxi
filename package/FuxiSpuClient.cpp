// SPDX-License-Identifier: BSD-2-Clause-Patent
// AppleSPULib ('ashd') user client above the Qcom Orientation HID device (0x0020/0x8a).
// Selectors 4 (open), 5 (close), and 6 (10-byte last-orientation reply + replay) serve
// CoreMotion CLOrientationNotifier. Selector 7 (root-only) serves fuxi-motiond:
//   in:  { compass_us, cursor [, accel_us, gyro_us, mag_us] }
//   out: { cursor, sample_count, light_lux, light_count, samples[] }
// Demands are automatically released on clientClose().
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOLib.h>
#include <sys/proc.h>
#include "fuxi_sensors_hid.h"

extern "C" void proc_selfname(char *buf, int size);
extern "C" uid_t kauth_getuid(void);

struct fuxi_compass_sample {
    uint64_t ts;
    int32_t v[4];
    int32_t acc;
    uint32_t type;
};

extern "C" uint32_t fuxi_compass_ring_read(uint32_t *cursor, struct fuxi_compass_sample *out, uint32_t max);

class FuxiSpuClient : public IOUserClient {
    OSDeclareDefaultStructors(FuxiSpuClient)
public:
    uint32_t demand = 0;
    uint32_t demandAccel = 0;
    uint32_t demandGyro = 0;
    uint32_t demandMag = 0;

    IOReturn clientClose() override {
        if (demand) {
            demand = 0;
            fuxi_sensors_set_demand(FUXI_SENSOR_DEVMOTION, 0);
        }
        if (demandAccel) {
            demandAccel = 0;
            fuxi_sensors_set_demand(FUXI_SENSOR_ACCEL, 0);
        }
        if (demandGyro) {
            demandGyro = 0;
            fuxi_sensors_set_demand(FUXI_SENSOR_GYRO, 0);
        }
        if (demandMag) {
            demandMag = 0;
            fuxi_sensors_set_demand(FUXI_SENSOR_MAG, 0);
        }
        terminate();
        return kIOReturnSuccess;
    }

    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args, IOExternalMethodDispatch *,
                            OSObject *, void *) override {
        uint32_t word = 0;
        if (args->structureInput) {
            memcpy(&word, args->structureInput, args->structureInputSize < 4 ? args->structureInputSize : 4);
        }
        const uint32_t room = args->structureOutput ? args->structureOutputSize : 0;

        if (selector == 7) {
            args->scalarOutputCount = 0;
            if (kauth_getuid() != 0) return kIOReturnNotPrivileged;
            if ((args->structureInputSize != 8 && args->structureInputSize != 20) ||
                !args->structureInput || !args->structureOutput ||
                room < 16 + sizeof(fuxi_compass_sample)) {
                return kIOReturnBadArgument;
            }
            uint32_t in[5] = {};
            uint32_t *out = static_cast<uint32_t *>(args->structureOutput);
            memcpy(in, args->structureInput, args->structureInputSize);
            if (in[0] != demand) {
                demand = in[0];
                fuxi_sensors_set_demand(FUXI_SENSOR_DEVMOTION, demand);
            }
            if (args->structureInputSize == 20) {
                if (in[2] != demandAccel) {
                    demandAccel = in[2];
                    fuxi_sensors_set_demand(FUXI_SENSOR_ACCEL, demandAccel);
                }
                if (in[3] != demandGyro) {
                    demandGyro = in[3];
                    fuxi_sensors_set_demand(FUXI_SENSOR_GYRO, demandGyro);
                }
                if (in[4] != demandMag) {
                    demandMag = in[4];
                    fuxi_sensors_set_demand(FUXI_SENSOR_MAG, demandMag);
                }
            }
            out[0] = in[1];
            out[1] = fuxi_compass_ring_read(
                &out[0],
                reinterpret_cast<fuxi_compass_sample *>(out + 4),
                (room - 16) / static_cast<uint32_t>(sizeof(fuxi_compass_sample)));
            fuxi_sensors_light(out + 2);
            args->structureOutputSize = 16 + out[1] * static_cast<uint32_t>(sizeof(fuxi_compass_sample));
            return kIOReturnSuccess;
        }

        static uint32_t logged;
        if (__atomic_fetch_add(&logged, 1u, __ATOMIC_RELAXED) < 24u) {
            char name[20] = {};
            proc_selfname(name, sizeof name);
            printf("[fuxi-spu] %s sel %u scalars %u (%#llx) in %u (%#x) out %u\n",
                   name, selector, args->scalarInputCount,
                   args->scalarInputCount ? static_cast<unsigned long long>(args->scalarInput[0]) : 0ull,
                   args->structureInputSize, word, args->structureOutputSize);
        }
        if (args->structureOutput && args->structureOutputSize) {
            bzero(args->structureOutput, args->structureOutputSize);
        }
        args->scalarOutputCount = 0;
        args->structureOutputSize = 0;
        if (selector < 4 || selector > 6) return kIOReturnUnsupported;
        if (selector == 6) {
            uint8_t last[9];
            if (args->structureInputSize == 1 && room >= 10 && fuxi_sensors_hid_orientation_last(last)) {
                uint8_t *out = static_cast<uint8_t *>(args->structureOutput);
                out[0] = static_cast<uint8_t>(word);
                memcpy(out + 1, last, sizeof last);
                args->structureOutputSize = 10;
            }
            fuxi_sensors_hid_orientation_replay();
        }
        return kIOReturnSuccess;
    }
};

OSDefineMetaClassAndStructors(FuxiSpuClient, IOUserClient)

extern "C" IOReturn fuxi_spu_client_open(IOService *provider, task_t task, void *security, UInt32 type,
                                         OSDictionary *properties, IOUserClient **handler) {
    FuxiSpuClient *client = OSTypeAlloc(FuxiSpuClient);
    if (!client) return kIOReturnNoMemory;
    if (!client->initWithTask(task, security, type, properties) || !client->attach(provider)) {
        client->release();
        return kIOReturnError;
    }
    if (!client->start(provider)) {
        client->detach(provider);
        client->release();
        return kIOReturnError;
    }
    *handler = client;
    return kIOReturnSuccess;
}
