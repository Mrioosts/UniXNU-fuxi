/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Shared refcounted SM8550 multimedia RPMh rail helper (mmcx.lvl, mxc.lvl, MM1) for
 * QcomIris (VideoProbe) and FuxiCamera. Pure-C refcount state machine is host-testable;
 * kernel implementation (FuxiMmRails.cpp) serializes APPS_RSC TCS 2/3/5 under fuxi_rpmh_tcs_lock. */
#ifndef FUXI_MM_RAILS_H
#define FUXI_MM_RAILS_H

#ifndef __cplusplus
#include <stdbool.h>
#endif
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
    FUXI_MM_CLIENT_CAMERA_IDX = 0u,
    FUXI_MM_CLIENT_VIDEO_IDX  = 1u,
    FUXI_MM_CLIENT_COUNT      = 2u,
    FUXI_MM_CLIENT_CAMERA = 1u << FUXI_MM_CLIENT_CAMERA_IDX,
    FUXI_MM_CLIENT_VIDEO  = 1u << FUXI_MM_CLIENT_VIDEO_IDX,
    FUXI_MM_CLIENT_MASK   = FUXI_MM_CLIENT_CAMERA | FUXI_MM_CLIENT_VIDEO,
    FUXI_MM_RAIL_MMCX     = 1u << 0,
    FUXI_MM_RAIL_MXC      = 1u << 1,
    FUXI_MM_RAIL_MM1      = 1u << 2,
    FUXI_MM_RAIL_DISPLAY_RETAINED = FUXI_MM_RAIL_MMCX | FUXI_MM_RAIL_MXC,
    FUXI_MM_RAIL_ALL      = FUXI_MM_RAIL_MMCX | FUXI_MM_RAIL_MXC | FUXI_MM_RAIL_MM1
};

typedef struct FuxiMmRailState {
    uint32_t clients_mask;
    uint32_t client_refs[FUXI_MM_CLIENT_COUNT];
    uint32_t active_mask;
    uint32_t on_count;
    uint32_t off_count;
    uint32_t errors;
} FuxiMmRailState;

static inline int fuxi_mm_client_index(uint32_t client_bit)
{
    if (client_bit == FUXI_MM_CLIENT_CAMERA) return (int)FUXI_MM_CLIENT_CAMERA_IDX;
    if (client_bit == FUXI_MM_CLIENT_VIDEO)  return (int)FUXI_MM_CLIENT_VIDEO_IDX;
    return -1;
}

static inline int fuxi_mm_client_bit_valid(uint32_t client_bit)
{
    return fuxi_mm_client_index(client_bit) >= 0;
}

static inline void fuxi_mm_rail_sync_mask(FuxiMmRailState *st)
{
    uint32_t mask = 0u;
    if (st->client_refs[FUXI_MM_CLIENT_CAMERA_IDX] > 0u) mask |= FUXI_MM_CLIENT_CAMERA;
    if (st->client_refs[FUXI_MM_CLIENT_VIDEO_IDX] > 0u)  mask |= FUXI_MM_CLIENT_VIDEO;
    st->clients_mask = mask;
}

static inline uint32_t fuxi_mm_rail_total_refs(const FuxiMmRailState *st)
{
    return st ? (st->client_refs[0] + st->client_refs[1]) : 0u;
}

/* Encode SM8550 BCM_TCS_CMD for fixed/enable-mask BCM (MM1):
 *   vote_y != 0 -> commit=1, valid=1, vote_y (e.g. 0x60000001u)
 *   vote_y == 0 -> commit=1, valid=0, vote_x=0, vote_y=0 (0x40000000u) */
static inline uint32_t fuxi_mm_rail_bcm_cmd(uint32_t vote_y)
{
    return (1u << 30) | (vote_y ? ((1u << 29) | (vote_y & 0x3fffu)) : 0u);
}

/* Plan a client get() with per-client nested reference counting:
 *   returns -1 if client_bit is invalid or client refcount would overflow
 *   returns  0 if rails are already ON (refcount incremented, clients_mask synced; no HW send needed)
 *   returns  1 if hardware power-on (total refs 0 -> 1) must be performed, then commit via
 *              fuxi_mm_rail_commit_get(st, client_bit, hw_ok) */
static inline int fuxi_mm_rail_plan_get(FuxiMmRailState *st, uint32_t client_bit)
{
    const int idx = fuxi_mm_client_index(client_bit);
    if (!st || idx < 0) return -1;
    if (st->client_refs[idx] == UINT32_MAX) return -1;
    if (st->client_refs[0] > 0u || st->client_refs[1] > 0u) {
        st->client_refs[idx]++;
        fuxi_mm_rail_sync_mask(st);
        return 0;
    }
    return 1;
}

static inline void fuxi_mm_rail_commit_get(FuxiMmRailState *st, uint32_t client_bit, int hw_ok)
{
    const int idx = fuxi_mm_client_index(client_bit);
    if (!st || idx < 0) return;
    if (hw_ok) {
        if (st->client_refs[idx] < UINT32_MAX) st->client_refs[idx]++;
        fuxi_mm_rail_sync_mask(st);
        st->active_mask = FUXI_MM_RAIL_ALL;
        st->on_count++;
    } else {
        fuxi_mm_rail_sync_mask(st);
        st->errors++;
    }
}

/* Plan a client put() with per-client nested reference counting and underflow protection:
 *   returns -1 if client_bit is invalid
 *   returns  0 if refcount was already 0 (underflow no-op) or >= 1 ref remains after decrement
 *   returns  1 if this is the final active ref across all clients (1 -> 0 transition; gate off MM1),
 *              then commit via fuxi_mm_rail_commit_put(st, client_bit, hw_ok).
 *   MMCX/MXC remain retained (FUXI_MM_RAIL_DISPLAY_RETAINED) to keep MDSS/DSI0 alive while awake. */
static inline int fuxi_mm_rail_plan_put(FuxiMmRailState *st, uint32_t client_bit)
{
    const int idx = fuxi_mm_client_index(client_bit);
    if (!st || idx < 0) return -1;
    if (st->client_refs[idx] == 0u) return 0;
    const uint32_t other = st->client_refs[1 - idx];
    if (st->client_refs[idx] > 1u || other > 0u) {
        st->client_refs[idx]--;
        fuxi_mm_rail_sync_mask(st);
        return 0;
    }
    return 1;
}

static inline void fuxi_mm_rail_commit_put(FuxiMmRailState *st, uint32_t client_bit, int hw_ok)
{
    const int idx = fuxi_mm_client_index(client_bit);
    if (!st || idx < 0) return;
    if (st->client_refs[idx] > 0u) st->client_refs[idx]--;
    fuxi_mm_rail_sync_mask(st);
    if (hw_ok) {
        st->active_mask = FUXI_MM_RAIL_DISPLAY_RETAINED;
        st->off_count++;
    } else {
        st->errors++;
    }
}

/* Dedicated APPS RSC RPMh TCS 2/3/5 serialization lock (independent of sm8550_apps_smmu_lock).
 * Implemented in CpuFreqProbe.cpp; always acquired and released on the same thread. */
bool fuxi_rpmh_tcs_lock(void);
void fuxi_rpmh_tcs_unlock(void);

/* Kernel API (implemented in FuxiMmRails.cpp, serialized under local state lock + fuxi_rpmh_tcs_lock). */
int fuxi_mm_rail_get(uint32_t client_bit);
void fuxi_mm_rail_put(uint32_t client_bit);
uint32_t fuxi_mm_rail_active_mask(void);
uint32_t fuxi_mm_rail_clients_mask(void);
/* Program SM8550 APPS RSC SLEEP_SET (TCS 3) and WAKE_SET (TCS 5) for MM1/mmcx/mxc:
 *   panel_off != 0: SLEEP_SET drops MM1/mmcx/mxc to 0; WAKE_SET restores mxc/mmcx (and MM1 if held).
 *   panel_off == 0: clears TCS 3 & 5 so solver leaves rails untouched across idle/sleep. */
int fuxi_mm_rails_program_sleep_wake(int panel_off);

#ifdef __cplusplus
}

/* RAII guard for fuxi_rpmh_tcs_lock (non-transferable: guarantees same-thread IOLockUnlock). */
class FuxiRpmhTcsLock {
    bool held;
public:
    FuxiRpmhTcsLock() : held(fuxi_rpmh_tcs_lock()) {}
    ~FuxiRpmhTcsLock() { if (held) fuxi_rpmh_tcs_unlock(); }
    bool ready() const { return held; }
    FuxiRpmhTcsLock(const FuxiRpmhTcsLock &) = delete;
    FuxiRpmhTcsLock &operator=(const FuxiRpmhTcsLock &) = delete;
};
#endif

#endif /* FUXI_MM_RAILS_H */
