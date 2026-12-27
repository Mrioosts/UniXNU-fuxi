/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Host ASan/UBSan test for ShengChargeAuth.c (single-cell Xiaomi 13 BP4G + Mac USB host guard):
 *  - Verifies FG1 auth goes directly to ChargeCheckPdVerified (NEVER probes 0xa5 SlaveAuthentic).
 *  - Verifies 5V Fixed PDO2 (Mac USB-C 0x08019096) and USB-comm-capable PDO2 (bit 26) NEVER enter ChargeHostRole.
 *  - Verifies Xiaomi 67W Fixed 9V PDO2 (0x0002D12C / 0x0802D12C) enters ChargeHostRole both when
 *    SVID is initially 0 (on retry 3) AND when SVID=0x2717 is reported immediately (USB-A 5-pin 0xd561),
 *    completes full MiPPS VDM1..5 + HMAC + stock Android 7->6 order (0x13 REMOVE_COMPENSATION BEFORE
 *    0x12 VERIFIED, skipping 0x14), then 0x18 PD_VERIFED and 0x0c=0, setting adapter_verified=1.
 *  - Verifies SET_UOR(DFP) rejection (-95) on an already-confirmed SVID=0x2717 still completes MiPPS.
 *  - Verifies both Fixed 9V PDO2 and PPS APDO PDO2 abort cleanly without disrupting USB when host_ready == -16 (-EBUSY).
 *  - Verifies diagnostic properties use XM_PROP_PPS_PTF (0xde) and never OOB 0xe7 or dual-CP 0x1c/0x1e/0x31. */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "ShengChargeAuth.h"

static void put32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static uint32_t get32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void fake_random(void *buf, uint32_t n) { memset(buf, 0x5a, n); }
static void fake_hmac(const uint8_t *k, uint32_t kl, const uint8_t *m, uint32_t ml, uint8_t out[32]) {
    (void)k; (void)kl; (void)m; (void)ml;
    memset(out, 0xa5, 32);
}

static void reply_scalar(ShengChargeAuth *a, uint32_t op, uint32_t prop, uint32_t val, int32_t rc, uint64_t now) {
    uint8_t rsp[24];
    put32(rsp + 0, 32778u);
    put32(rsp + 4, 1u);
    put32(rsp + 8, op);
    put32(rsp + 12, prop);
    put32(rsp + 16, val);
    put32(rsp + 20, (uint32_t)rc);
    assert(sheng_charge_auth_receive(a, rsp, sizeof(rsp), now) == 1);
}

static void reply_vdm_digest(ShengChargeAuth *a, uint32_t op, uint32_t prop, uint8_t fill, uint64_t now) {
    uint8_t rsp[32];
    memset(rsp, 0, sizeof(rsp));
    put32(rsp + 0, 32778u);
    put32(rsp + 4, 1u);
    put32(rsp + 8, op);
    put32(rsp + 12, prop);
    memset(rsp + 16, fill, 16);
    assert(sheng_charge_auth_receive(a, rsp, sizeof(rsp), now) == 1);
}

static void test_ebusy_abort(const ShengChargeCrypto *crypto, uint32_t pdo2) {
    ShengChargeAuth a;
    sheng_charge_auth_init(&a, crypto);
    uint64_t now = 1000;
    sheng_charge_auth_observe(&a, 1, 6, now);
    int entered_host_role = 0;
    for (unsigned step = 0; step < 64; ++step) {
        if (a.state == ChargeHostRole) {
            entered_host_role = 1;
            a.host_ready = -16; /* USB host guard -EBUSY */
        }
        uint8_t req[SHENG_CHARGE_REQUEST_BYTES];
        uint32_t n = sheng_charge_auth_next(&a, now, req);
        if (!n) {
            uint32_t w = sheng_charge_auth_wait_ms(&a, now);
            if (!w) break;
            now += w;
            continue;
        }
        const uint32_t op = get32(req + 8);
        const uint32_t prop = get32(req + (n == 24 ? 16 : 12));
        assert(prop != 0xa5u);
        uint32_t val = 0;
        if (prop == 0x03u) val = 1u;
        else if (prop == 0x19u) val = pdo2;
        else if (prop == 0x17u) val = 0u;
        reply_scalar(&a, op, prop, val, 0, now);
    }
    assert(entered_host_role == 1);
    assert(a.state == ChargeFailed && a.result == -16);
    assert(sheng_charge_auth_holding_dfp(&a) == 0);
}

int main(void) {
    const ShengChargeCrypto crypto = { fake_random, fake_hmac };

    /* 0. Direct USB-PD 3.0 PDO2 classification checks */
    assert(sheng_charge_pdo2_allows_host_role(0u) == 0);
    assert(sheng_charge_pdo2_allows_host_role(0x08019096u) == 0); /* Fixed 5V 1.5A (Mac USB-C) */
    assert(sheng_charge_pdo2_allows_host_role(0x0C01912Cu) == 0); /* Fixed 5V 3A USB-comm capable */
    assert(sheng_charge_pdo2_allows_host_role(0x0402D12Cu) == 0); /* Fixed 9V 3A USB-comm capable dock */
    assert(sheng_charge_pdo2_allows_host_role(0x0002D12Cu) == 1); /* Fixed 9V 3A (Xiaomi 67W PDO2) */
    assert(sheng_charge_pdo2_allows_host_role(0x0802D12Cu) == 1); /* Fixed 9V 3A Unconstrained */
    assert(sheng_charge_pdo2_allows_host_role(0x0002D0C8u) == 1); /* Fixed 9V 2A */
    assert(sheng_charge_pdo2_allows_host_role(0x0004B12Cu) == 1); /* Fixed 15V 3A */
    assert(sheng_charge_pdo2_allows_host_role(0x00064145u) == 1); /* Fixed 20V 3.25A */
    assert(sheng_charge_pdo2_allows_host_role(0xC901903Cu) == 1); /* USB-PD 3.0 PPS APDO */

    /* 1. Fixed 5V PDO2 (Mac USB-C host: 0x08019096) and USB-comm 9V dock (0x0402D12C):
     *    Must NOT probe 0xa5 and must NEVER enter ChargeHostRole even when SVID == 0. */
    const uint32_t blocked_pdo2s[2] = { 0x08019096u, 0x0402D12Cu };
    for (unsigned i = 0; i < 2; ++i) {
        ShengChargeAuth a;
        sheng_charge_auth_init(&a, &crypto);
        uint64_t now = 1000;
        sheng_charge_auth_observe(&a, 1, 6, now);

        int saw_pps_ptf_0xde = 0;
        for (unsigned step = 0; step < 64; ++step) {
            uint8_t req[SHENG_CHARGE_REQUEST_BYTES];
            uint32_t n = sheng_charge_auth_next(&a, now, req);
            if (!n) {
                assert(a.state != ChargeHostRole);
                uint32_t w = sheng_charge_auth_wait_ms(&a, now);
                if (!w) break;
                now += w;
                continue;
            }
            const uint32_t op = get32(req + 8);
            const uint32_t prop = get32(req + (n == 24 ? 16 : 12));
            /* Single-cell Xiaomi 13 invariants: never probe slave FG 0xa5, OOB 0xe7, dual-CP 0x1c/0x1e, or 0x31 */
            assert(prop != 0xa5u && prop != 0xe7u && prop != 0x1cu && prop != 0x1eu && prop != 0x31u);
            if (prop == 0xdeu) saw_pps_ptf_0xde = 1;
            uint32_t val = 0;
            if (prop == 0x03u) val = 1u;          /* FG1 already authentic */
            else if (prop == 0x19u) val = blocked_pdo2s[i];
            else if (prop == 0x17u) val = 0u;     /* No Xiaomi SVID on Mac/hub port */
            reply_scalar(&a, op, prop, val, 0, now);
        }
        assert(a.state == ChargeDone);
        assert(a.host_role_tried == 0);
        assert(sheng_charge_auth_holding_dfp(&a) == 0);
        assert(saw_pps_ptf_0xde == 1);
    }

    /* 2. Xiaomi original 67W C-to-C charger (PDO2 = Fixed 9V 3A = 0x0002D12C, SVID=0 until SET_UOR DFP):
     *    Must complete full MiPPS VDM1..5 + HMAC + stock Android 7->6 (0x13 BEFORE 0x12, skipping 0x14) + 0x18! */
    {
        ShengChargeAuth a;
        sheng_charge_auth_init(&a, &crypto);
        uint64_t now = 1000;
        sheng_charge_auth_observe(&a, 1, 6, now);

        int entered_host_role = 0;
        int host_swapped = 0;
        int saw_pd_verified_set = 0;
        int saw_comp_set = 0, saw_verified_set = 0;
        int saw_verify_start = 0, saw_verify_end = 0;
        uint32_t post_hmac_ops[8] = {0};
        unsigned post_hmac_n = 0;
        uint32_t last_vdm_cmd = 0;

        for (unsigned step = 0; step < 128; ++step) {
            if (a.state == ChargeHostRole) {
                entered_host_role = 1;
                host_swapped = 1;
                a.host_ready = 1; /* SET_UOR(DFP) completed */
            }
            uint8_t req[SHENG_CHARGE_REQUEST_BYTES];
            uint32_t n = sheng_charge_auth_next(&a, now, req);
            if (!n) {
                uint32_t w = sheng_charge_auth_wait_ms(&a, now);
                if (!w) break;
                now += w;
                continue;
            }
            const uint32_t op = get32(req + 8);
            const uint32_t prop = get32(req + (n == 24 ? 16 : 12));
            const uint32_t arg = (n == 24) ? get32(req + 20) : 0u;
            assert(prop != 0xa5u && prop != 0x14u); /* Never probe slave FG or VDM8 reverse auth */

            if (op == 0x51u) {
                if (prop == 0x0cu && arg == 1u) saw_verify_start = 1;
                if (prop == 0x0cu && arg == 0u) {
                    saw_verify_end = 1;
                    if (post_hmac_n < 8) post_hmac_ops[post_hmac_n++] = prop;
                }
                if (prop >= 0x0du && prop <= 0x11u) last_vdm_cmd = prop - 0x0cu;
                if (prop == 0x13u && arg == 1u) {
                    saw_comp_set = 1;
                    if (post_hmac_n < 8) post_hmac_ops[post_hmac_n++] = prop;
                }
                if (prop == 0x12u && arg == 1u) {
                    saw_verified_set = 1;
                    if (post_hmac_n < 8) post_hmac_ops[post_hmac_n++] = prop;
                }
                if (prop == 0x18u && arg == 1u) {
                    saw_pd_verified_set = 1;
                    if (post_hmac_n < 8) post_hmac_ops[post_hmac_n++] = prop;
                }
                reply_scalar(&a, op, prop, arg, 0, now);
            } else if (prop == 0x11u) {
                reply_vdm_digest(&a, op, prop, 0xa5u, now);
            } else {
                uint32_t val = 0;
                if (prop == 0x03u) val = 1u;
                else if (prop == 0x19u) val = 0x0002D12Cu; /* Fixed 9V 3A PDO2 */
                else if (prop == 0x17u) val = host_swapped ? 0x2717u : 0u;
                else if (prop == 0x1au) val = last_vdm_cmd;
                else if (prop == 0x16u) val = 0x12345678u; /* Adapter ID */
                else if (prop == 0x33u) val = 67u;         /* PowerMax 67W */
                else if (prop == 0x2bu) val = 1u;          /* FastchgMode */
                reply_scalar(&a, op, prop, val, 0, now);
            }
        }
        assert(entered_host_role == 1);
        assert(saw_verify_start == 1 && saw_verify_end == 1);
        assert(saw_comp_set == 1 && saw_verified_set == 1 && saw_pd_verified_set == 1);
        /* Stock Android batterysecret order: 0x13 (VDM7 REMOVE_COMP) -> 0x12 (VDM6 VERIFIED) -> 0x18 (PD_VERIFED) -> 0x0c (VERIFY_END) */
        assert(post_hmac_n == 4 && post_hmac_ops[0] == 0x13u && post_hmac_ops[1] == 0x12u &&
               post_hmac_ops[2] == 0x18u && post_hmac_ops[3] == 0x0cu);
        assert(a.state == ChargeDone && a.adapter_verified == 1 && a.result == 0);
        assert(sheng_charge_auth_holding_dfp(&a) == 1);
        /* Unplugging clears DFP holding immediately */
        sheng_charge_auth_observe(&a, 0, 0, now + 100);
        assert(sheng_charge_auth_holding_dfp(&a) == 0);
    }

    /* 2b. Xiaomi 67W 5-pin USB-A-to-C charger (id=0xd561, PDO2=0x2d12c, SVID=0x2717 returned immediately):
     *     Must STILL request ChargeHostRole (SET_UOR DFP) before VDM1..5, then run 7->6->0x18->0x0c=0.
     *     Verify both host_ready=+1 (DR_Swap accepted) AND host_ready=-95 (DR_Swap refused) succeed cleanly. */
    const int32_t host_outcomes[2] = { 1, -95 };
    for (unsigned hi = 0; hi < 2; ++hi) {
        ShengChargeAuth a;
        sheng_charge_auth_init(&a, &crypto);
        uint64_t now = 1000;
        sheng_charge_auth_observe(&a, 1, 6, now);

        int host_role_count = 0;
        uint32_t post_hmac_ops[8] = {0};
        unsigned post_hmac_n = 0;
        uint32_t last_vdm_cmd = 0;
        for (unsigned step = 0; step < 128; ++step) {
            if (a.state == ChargeHostRole) {
                host_role_count++;
                a.host_ready = host_outcomes[hi];
            }
            uint8_t req[SHENG_CHARGE_REQUEST_BYTES];
            uint32_t n = sheng_charge_auth_next(&a, now, req);
            if (!n) {
                uint32_t w = sheng_charge_auth_wait_ms(&a, now);
                if (!w) break;
                now += w;
                continue;
            }
            const uint32_t op = get32(req + 8);
            const uint32_t prop = get32(req + (n == 24 ? 16 : 12));
            const uint32_t arg = (n == 24) ? get32(req + 20) : 0u;
            assert(prop != 0xa5u && prop != 0x14u);
            if (op == 0x51u) {
                if (prop >= 0x0du && prop <= 0x11u) {
                    assert(host_role_count == 1); /* Host role requested BEFORE VDM1..5 */
                    last_vdm_cmd = prop - 0x0cu;
                }
                if ((prop == 0x13u || prop == 0x12u || prop == 0x18u) && arg == 1u && post_hmac_n < 8)
                    post_hmac_ops[post_hmac_n++] = prop;
                if (prop == 0x0cu && arg == 0u && post_hmac_n < 8)
                    post_hmac_ops[post_hmac_n++] = prop;
                reply_scalar(&a, op, prop, arg, 0, now);
            } else if (prop == 0x11u) {
                reply_vdm_digest(&a, op, prop, 0xa5u, now);
            } else {
                uint32_t val = 0;
                if (prop == 0x03u) val = 1u;
                else if (prop == 0x19u) val = 0x0002D12Cu;
                else if (prop == 0x17u) val = 0x2717u; /* Immediate Xiaomi SVID */
                else if (prop == 0x1au) val = last_vdm_cmd;
                else if (prop == 0x16u) val = 0x0000d561u; /* Xiaomi 67W USB-A id=0xd561 */
                else if (prop == 0x33u) val = 67u;
                else if (prop == 0x2bu) val = 1u;
                reply_scalar(&a, op, prop, val, 0, now);
            }
        }
        assert(host_role_count == 1);
        assert(post_hmac_n == 4 && post_hmac_ops[0] == 0x13u && post_hmac_ops[1] == 0x12u &&
               post_hmac_ops[2] == 0x18u && post_hmac_ops[3] == 0x0cu);
        assert(a.state == ChargeDone && a.adapter_verified == 1 && a.result == 0);
        assert(sheng_charge_auth_holding_dfp(&a) == 1);
        /* Unplugging clears DFP holding immediately */
        sheng_charge_auth_observe(&a, 0, 0, now + 100);
        assert(sheng_charge_auth_holding_dfp(&a) == 0);
    }

    /* 2c. sheng_charge_auth_in_mipps_exchange() state classification checks */
    assert(sheng_charge_auth_in_mipps_exchange(ChargeIdle) == 0);
    assert(sheng_charge_auth_in_mipps_exchange(ChargeGaugeCheck) == 0);
    assert(sheng_charge_auth_in_mipps_exchange(ChargeDone) == 0);
    assert(sheng_charge_auth_in_mipps_exchange(ChargeFailed) == 0);
    assert(sheng_charge_auth_in_mipps_exchange(ChargeHostRole) == 1);
    assert(sheng_charge_auth_in_mipps_exchange(ChargeVerifyStart) == 1);
    assert(sheng_charge_auth_in_mipps_exchange(ChargeCompensation) == 1);
    assert(sheng_charge_auth_in_mipps_exchange(ChargeVerified) == 1);
    assert(sheng_charge_auth_in_mipps_exchange(ChargePdMark) == 1);
    assert(sheng_charge_auth_in_mipps_exchange(ChargeVerifyEnd) == 1);

    /* 3. Both Fixed 9V PDO2 (0x0002D12C) and PPS APDO PDO2 (0xC901903C) enter ChargeHostRole on retry 3
     *    and cleanly abort to ChargeDiagnostics/ChargeFailed when host_ready == -16 (-EBUSY). */
    test_ebusy_abort(&crypto, 0x0002D12Cu);
    test_ebusy_abort(&crypto, 0xC901903Cu);

    /* 4. MiPPS retry after VDM error while verify_active == 1:
     *    Must send VerifyProcess=0 (ChargeVerifyEnd) BEFORE retrying ChargeAdapterCheck,
     *    reset host_role_tried=0 so retry #2 re-checks ChargeHostRole, keep holding_dfp()==1
     *    across the retry gap, and complete full MiPPS verification cleanly on attempt #2. */
    {
        ShengChargeAuth a;
        sheng_charge_auth_init(&a, &crypto);
        uint64_t now = 1000;
        sheng_charge_auth_observe(&a, 1, 6, now);

        int host_role_entries = 0;
        int verify_starts = 0, verify_ends = 0;
        int injected_vdm2_err = 0;
        int saw_retry_verify_end_before_second_host_role = 0;
        uint32_t last_vdm_cmd = 0;

        for (unsigned step = 0; step < 256; ++step) {
            if (a.state == ChargeHostRole) {
                host_role_entries++;
                if (host_role_entries == 2 && verify_ends >= 1) {
                    saw_retry_verify_end_before_second_host_role = 1;
                }
                a.host_ready = 1;
            }
            if (host_role_entries >= 1) {
                /* Once DFP was requested for this wall charger, holding_dfp stays 1 across retry gap */
                assert(sheng_charge_auth_holding_dfp(&a) == 1);
            }
            uint8_t req[SHENG_CHARGE_REQUEST_BYTES];
            uint32_t n = sheng_charge_auth_next(&a, now, req);
            if (!n) {
                uint32_t w = sheng_charge_auth_wait_ms(&a, now);
                if (!w) break;
                now += w;
                continue;
            }
            const uint32_t op = get32(req + 8);
            const uint32_t prop = get32(req + (n == 24 ? 16 : 12));
            const uint32_t arg = (n == 24) ? get32(req + 20) : 0u;
            assert(prop != 0xa5u && prop != 0x14u);

            if (op == 0x51u) {
                if (prop == 0x0cu && arg == 1u) verify_starts++;
                if (prop == 0x0cu && arg == 0u) verify_ends++;
                if (prop == 0x0eu && !injected_vdm2_err) {
                    /* Fail VDM2 on attempt #1 while verify_active == 1 */
                    injected_vdm2_err = 1;
                    reply_scalar(&a, op, prop, 0u, -5, now);
                    assert(a.state == ChargeVerifyEnd && a.retry_pending == 1);
                    continue;
                }
                if (prop >= 0x0du && prop <= 0x11u) last_vdm_cmd = prop - 0x0cu;
                reply_scalar(&a, op, prop, arg, 0, now);
            } else if (prop == 0x11u) {
                reply_vdm_digest(&a, op, prop, 0xa5u, now);
            } else {
                uint32_t val = 0;
                if (prop == 0x03u) val = 1u;
                else if (prop == 0x19u) val = 0x0002D12Cu;
                else if (prop == 0x17u) val = 0x2717u;
                else if (prop == 0x1au) val = last_vdm_cmd;
                else if (prop == 0x16u) val = 0x0000d561u;
                else if (prop == 0x33u) val = 67u;
                else if (prop == 0x2bu) val = 1u;
                reply_scalar(&a, op, prop, val, 0, now);
            }
        }
        assert(injected_vdm2_err == 1);
        assert(verify_starts == 2 && verify_ends == 2);
        assert(host_role_entries == 2 && saw_retry_verify_end_before_second_host_role == 1);
        assert(a.state == ChargeDone && a.adapter_verified == 1 && a.result == 0);
        assert(sheng_charge_auth_holding_dfp(&a) == 1);
        sheng_charge_auth_reconnect(&a, now + 100);
        assert(sheng_charge_auth_holding_dfp(&a) == 0);
    }

    printf("PASS: charge_auth_host (single-cell FG1, Fixed-9V+PPS HostRole, 5V/USB-comm guard, -EBUSY abort, 0xde PTF, VerifyEnd retry, DFP flag)\n");
    return 0;
}
