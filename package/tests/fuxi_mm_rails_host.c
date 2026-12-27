/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Host ASan+UBSan unit test for package/FuxiMmRails.h nested per-client refcounting and
 * package/QcomRpmh.{h,c} active 3-command batching + SLEEP_SET / WAKE_SET TCS programming. */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include "FuxiMmRails.h"
#include "QcomRpmh.c"

static void test_nested_refcount(void) {
    FuxiMmRailState st = {0};

    /* 1. Client bit validation rejects 0, multi-bit masks, unknown client bits, and NULL. */
    assert(fuxi_mm_rail_plan_get(&st, 0u) == -1);
    assert(fuxi_mm_rail_plan_get(&st, FUXI_MM_CLIENT_MASK) == -1);
    assert(fuxi_mm_rail_plan_get(&st, 1u << 2) == -1);
    assert(fuxi_mm_rail_plan_put(&st, 0u) == -1);
    assert(fuxi_mm_rail_plan_put(&st, FUXI_MM_CLIENT_MASK) == -1);
    assert(fuxi_mm_rail_plan_put(NULL, FUXI_MM_CLIENT_VIDEO) == -1);

    /* 2. Underflow protection on empty state. */
    assert(fuxi_mm_rail_plan_put(&st, FUXI_MM_CLIENT_CAMERA) == 0);
    assert(fuxi_mm_rail_plan_put(&st, FUXI_MM_CLIENT_VIDEO) == 0);
    assert(st.client_refs[0] == 0u && st.client_refs[1] == 0u && st.clients_mask == 0u);

    /* 3. HW failure on 0 -> 1 leaves refs == 0 and clients_mask == 0 so next get retries cleanly. */
    assert(fuxi_mm_rail_plan_get(&st, FUXI_MM_CLIENT_CAMERA) == 1);
    fuxi_mm_rail_commit_get(&st, FUXI_MM_CLIENT_CAMERA, 0);
    assert(st.client_refs[FUXI_MM_CLIENT_CAMERA_IDX] == 0u && st.clients_mask == 0u &&
           st.active_mask == 0u && st.on_count == 0u && st.errors == 1u);

    /* 4. Nested same-client CAMERA get/get/put/put: stays powered until second put! */
    assert(fuxi_mm_rail_plan_get(&st, FUXI_MM_CLIENT_CAMERA) == 1);
    fuxi_mm_rail_commit_get(&st, FUXI_MM_CLIENT_CAMERA, 1);
    assert(st.client_refs[FUXI_MM_CLIENT_CAMERA_IDX] == 1u &&
           st.clients_mask == FUXI_MM_CLIENT_CAMERA &&
           st.active_mask == FUXI_MM_RAIL_ALL && st.on_count == 1u);

    assert(fuxi_mm_rail_plan_get(&st, FUXI_MM_CLIENT_CAMERA) == 0);
    assert(st.client_refs[FUXI_MM_CLIENT_CAMERA_IDX] == 2u &&
           st.clients_mask == FUXI_MM_CLIENT_CAMERA && st.on_count == 1u);

    /* First put decrements 2 -> 1 without dropping rails! */
    assert(fuxi_mm_rail_plan_put(&st, FUXI_MM_CLIENT_CAMERA) == 0);
    assert(st.client_refs[FUXI_MM_CLIENT_CAMERA_IDX] == 1u &&
           st.clients_mask == FUXI_MM_CLIENT_CAMERA &&
           st.active_mask == FUXI_MM_RAIL_ALL && st.off_count == 0u);

    /* Second put transitions 1 -> 0 and gates off MM1 only (retaining MMCX|MXC = 0x3). */
    assert(fuxi_mm_rail_plan_put(&st, FUXI_MM_CLIENT_CAMERA) == 1);
    fuxi_mm_rail_commit_put(&st, FUXI_MM_CLIENT_CAMERA, 1);
    assert(st.client_refs[FUXI_MM_CLIENT_CAMERA_IDX] == 0u && st.clients_mask == 0u &&
           st.active_mask == FUXI_MM_RAIL_DISPLAY_RETAINED && st.off_count == 1u);

    /* Extra put after 0 is an underflow-safe no-op. */
    assert(fuxi_mm_rail_plan_put(&st, FUXI_MM_CLIENT_CAMERA) == 0);
    assert(st.client_refs[FUXI_MM_CLIENT_CAMERA_IDX] == 0u && st.clients_mask == 0u);

    /* 5. Mixed overlapping Camera (x2) + Video (x2) nesting. */
    assert(fuxi_mm_rail_plan_get(&st, FUXI_MM_CLIENT_VIDEO) == 1);
    fuxi_mm_rail_commit_get(&st, FUXI_MM_CLIENT_VIDEO, 1);
    assert(fuxi_mm_rail_plan_get(&st, FUXI_MM_CLIENT_VIDEO) == 0);
    assert(fuxi_mm_rail_plan_get(&st, FUXI_MM_CLIENT_CAMERA) == 0);
    assert(fuxi_mm_rail_plan_get(&st, FUXI_MM_CLIENT_CAMERA) == 0);
    assert(st.client_refs[FUXI_MM_CLIENT_CAMERA_IDX] == 2u &&
           st.client_refs[FUXI_MM_CLIENT_VIDEO_IDX] == 2u &&
           st.clients_mask == (FUXI_MM_CLIENT_CAMERA | FUXI_MM_CLIENT_VIDEO) &&
           fuxi_mm_rail_total_refs(&st) == 4u && st.on_count == 2u);

    /* Release Video twice -> Video bit clears, Camera bit stays set, rails STAY ON. */
    assert(fuxi_mm_rail_plan_put(&st, FUXI_MM_CLIENT_VIDEO) == 0);
    assert(st.client_refs[FUXI_MM_CLIENT_VIDEO_IDX] == 1u &&
           st.clients_mask == (FUXI_MM_CLIENT_CAMERA | FUXI_MM_CLIENT_VIDEO));
    assert(fuxi_mm_rail_plan_put(&st, FUXI_MM_CLIENT_VIDEO) == 0);
    assert(st.client_refs[FUXI_MM_CLIENT_VIDEO_IDX] == 0u &&
           st.clients_mask == FUXI_MM_CLIENT_CAMERA && st.off_count == 1u);
    /* Extra Video put does not touch Camera refs or underflow Video. */
    assert(fuxi_mm_rail_plan_put(&st, FUXI_MM_CLIENT_VIDEO) == 0);
    assert(st.client_refs[FUXI_MM_CLIENT_VIDEO_IDX] == 0u &&
           st.client_refs[FUXI_MM_CLIENT_CAMERA_IDX] == 2u);

    /* Release Camera twice -> first keeps rails ON, second drops MM1. */
    assert(fuxi_mm_rail_plan_put(&st, FUXI_MM_CLIENT_CAMERA) == 0);
    assert(st.client_refs[FUXI_MM_CLIENT_CAMERA_IDX] == 1u && st.clients_mask == FUXI_MM_CLIENT_CAMERA);
    assert(fuxi_mm_rail_plan_put(&st, FUXI_MM_CLIENT_CAMERA) == 1);
    fuxi_mm_rail_commit_put(&st, FUXI_MM_CLIENT_CAMERA, 1);
    assert(st.client_refs[FUXI_MM_CLIENT_CAMERA_IDX] == 0u && st.clients_mask == 0u &&
           st.active_mask == FUXI_MM_RAIL_DISPLAY_RETAINED && st.off_count == 2u);

    /* 6. Failed put still drops refcount to 0, keeps active_mask == 0x7, and records error. */
    assert(fuxi_mm_rail_plan_get(&st, FUXI_MM_CLIENT_VIDEO) == 1);
    fuxi_mm_rail_commit_get(&st, FUXI_MM_CLIENT_VIDEO, 1);
    assert(fuxi_mm_rail_plan_put(&st, FUXI_MM_CLIENT_VIDEO) == 1);
    fuxi_mm_rail_commit_put(&st, FUXI_MM_CLIENT_VIDEO, 0);
    assert(st.client_refs[FUXI_MM_CLIENT_VIDEO_IDX] == 0u && st.clients_mask == 0u &&
           st.active_mask == FUXI_MM_RAIL_ALL && st.off_count == 2u && st.errors == 2u);

    /* 7. Overflow guard prevents wrapping UINT32_MAX refcount. */
    st.client_refs[FUXI_MM_CLIENT_CAMERA_IDX] = UINT32_MAX;
    fuxi_mm_rail_sync_mask(&st);
    assert(fuxi_mm_rail_plan_get(&st, FUXI_MM_CLIENT_CAMERA) == -1);
    assert(st.client_refs[FUXI_MM_CLIENT_CAMERA_IDX] == UINT32_MAX);
}

static void test_qcom_rpmh_active_and_sleep_wake(void) {
    /* Verify RSC v3 (SM8550) and v2.7 status / cmd_status register offsets & CONTROLLER_IDLE helper. */
    const QcomRscLayout v3 = qcom_rsc_layout(3u << 16);
    const QcomRscLayout v2 = qcom_rsc_layout(2u << 16);
    assert(v3.status == 0x28u && v2.status == 0x18u);
    assert(qcom_rpmh_tcs_status_offset(&v3, 2u) == 672u * 2u + 0x28u);
    assert(qcom_rpmh_tcs_status_offset(&v2, 2u) == 672u * 2u + 0x18u);
    assert(qcom_rpmh_cmd_status_offset(&v3, 2u, 0u) == 672u * 2u + 0x40u);
    assert(qcom_rpmh_cmd_status_offset(&v3, 2u, 2u) == 672u * 2u + 24u * 2u + 0x40u);
    assert(qcom_rpmh_cmd_status_offset(&v2, 2u, 1u) == 672u * 2u + 20u * 1u + 0x3cu);
    assert(qcom_rpmh_tcs_idle(0u) == 0);
    assert(qcom_rpmh_tcs_idle(QCOM_RPMH_TCS_STATUS_IDLE) == 1);
    assert(qcom_rpmh_tcs_idle(0x101u) == 1);

    /* Verify batched 3-command active request (mxc + mmcx + MM1) on TCS 2. */
    const uint32_t addrs[3] = {0x30010u, 0x30020u, 0x40030u};
    const uint32_t vals[3]  = {7u, 7u, fuxi_mm_rail_bcm_cmd(1u)};
    QcomRpmhWrite w[24];
    assert(qcom_rpmh_active_request(NULL, 2u, addrs, vals, 3u, w, 24u) == 0u);
    assert(qcom_rpmh_active_request(&v3, 2u, addrs, vals, 3u, w, 14u) == 0u); /* need 3*3+6 = 15 */
    const unsigned n = qcom_rpmh_active_request(&v3, 2u, addrs, vals, 3u, w, 24u);
    assert(n == 15u);
    const uint32_t base2 = v3.tcs_stride * 2u;
    assert(w[0].offset == base2 + v3.control && w[0].value == 0u);
    assert(w[1].offset == v3.irq_clear && w[1].value == (1u << 2));
    for (unsigned c = 0; c < 3u; ++c) {
        const uint32_t cmd = base2 + v3.cmd_stride * c;
        assert(w[2u + 3u * c].offset == cmd + v3.cmd_msgid && w[2u + 3u * c].value == 0x10108u);
        assert(w[3u + 3u * c].offset == cmd + v3.cmd_addr  && w[3u + 3u * c].value == addrs[c]);
        assert(w[4u + 3u * c].offset == cmd + v3.cmd_data  && w[4u + 3u * c].value == vals[c]);
    }
    assert(w[11].offset == base2 + v3.wait_for_cmpl && w[11].value == 0x7u);
    assert(w[12].offset == base2 + v3.cmd_enable    && w[12].value == 0x7u);
    assert(w[13].offset == base2 + v3.control       && w[13].value == (1u << 16));
    assert(w[14].offset == base2 + v3.control       && w[14].value == ((1u << 16) | (1u << 24)));

    /* Verify SLEEP_SET (TCS 3) programming: 3 commands, NO ACTIVE_MODE / NO TRIGGER! */
    const uint32_t sleepVals[3] = {fuxi_mm_rail_bcm_cmd(0u), 0u, 0u};
    assert(qcom_rpmh_sleep_wake_request(NULL, 3u, addrs, sleepVals, 3u, w, 24u) == 0u);
    assert(qcom_rpmh_sleep_wake_request(&v3, 3u, addrs, sleepVals, 17u, w, 64u) == 0u);
    assert(qcom_rpmh_sleep_wake_request(&v3, 3u, addrs, sleepVals, 3u, w, 12u) == 0u); /* need 3*3+4 = 13 */
    const unsigned sn = qcom_rpmh_sleep_wake_request(&v3, 3u, addrs, sleepVals, 3u, w, 24u);
    assert(sn == 13u);
    const uint32_t base3 = v3.tcs_stride * 3u;
    assert(w[0].offset == base3 + v3.control && w[0].value == 0u);
    assert(w[1].offset == base3 + v3.cmd_enable && w[1].value == 0u);
    for (unsigned c = 0; c < 3u; ++c) {
        const uint32_t cmd = base3 + v3.cmd_stride * c;
        assert(w[2u + 3u * c].offset == cmd + v3.cmd_msgid && w[2u + 3u * c].value == 0x10108u);
        assert(w[3u + 3u * c].offset == cmd + v3.cmd_addr  && w[3u + 3u * c].value == addrs[c]);
        assert(w[4u + 3u * c].offset == cmd + v3.cmd_data  && w[4u + 3u * c].value == sleepVals[c]);
    }
    assert(w[11].offset == base3 + v3.wait_for_cmpl && w[11].value == 0x7u);
    assert(w[12].offset == base3 + v3.cmd_enable    && w[12].value == 0x7u);
    /* Confirm NONE of the sleep_wake writes ever set CONTROL_ACTIVE_MODE or CONTROL_TRIGGER. */
    for (unsigned i = 0; i < sn; ++i) {
        if (w[i].offset == base3 + v3.control) {
            assert(w[i].value == 0u);
        }
    }

    /* Verify WAKE_SET (TCS 5) with 2 commands (mxc + mmcx when MM clients idle). */
    const unsigned wn = qcom_rpmh_sleep_wake_request(&v3, 5u, addrs, vals, 2u, w, 24u);
    assert(wn == 10u);
    const uint32_t base5 = v3.tcs_stride * 5u;
    assert(w[0].offset == base5 + v3.control && w[0].value == 0u);
    assert(w[1].offset == base5 + v3.cmd_enable && w[1].value == 0u);
    assert(w[8].offset == base5 + v3.wait_for_cmpl && w[8].value == 0x3u);
    assert(w[9].offset == base5 + v3.cmd_enable    && w[9].value == 0x3u);

    /* Verify clearing a SLEEP/WAKE TCS with count == 0. */
    const unsigned cn = qcom_rpmh_sleep_wake_request(&v3, 3u, NULL, NULL, 0u, w, 24u);
    assert(cn == 3u);
    assert(w[0].offset == base3 + v3.control       && w[0].value == 0u);
    assert(w[1].offset == base3 + v3.cmd_enable    && w[1].value == 0u);
    assert(w[2].offset == base3 + v3.wait_for_cmpl && w[2].value == 0u);
}

int main(void) {
    assert(FUXI_MM_RAIL_DISPLAY_RETAINED == (FUXI_MM_RAIL_MMCX | FUXI_MM_RAIL_MXC));
    assert(FUXI_MM_RAIL_DISPLAY_RETAINED == 0x3u);
    assert(FUXI_MM_RAIL_ALL == 0x7u);
    assert(fuxi_mm_rail_bcm_cmd(1u) == 0x60000001u);
    assert(fuxi_mm_rail_bcm_cmd(2u) == 0x60000002u);
    assert(fuxi_mm_rail_bcm_cmd(0u) == 0x40000000u);

    test_nested_refcount();
    test_qcom_rpmh_active_and_sleep_wake();

    printf("PASS: fuxi_mm_rails_host (BCM encoding, nested per-client refcount, underflow/overflow, active 3-cmd batch, SLEEP_SET/WAKE_SET TCS 3/5)\n");
    return 0;
}
