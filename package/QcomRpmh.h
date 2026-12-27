/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* RPMh for a remote processor's proxy votes: find a resource in the AOP command database (cmd-db) and turn a level into the index the
 * ARC resource takes, and describe the register writes of one active-only request in a TCS of the application processor's RSC, for
 * both register layouts (the RSC's major version 3 moved the TCS registers). Nothing here touches hardware: the owner applies the
 * writes and waits for the TCS done interrupt. */
#ifndef QCOM_RPMH_H
#define QCOM_RPMH_H
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define QCOM_CMD_DB_MAGIC 0x0c0330dbu
#define QCOM_RPMH_MAX_LEVELS 16u

typedef struct {
    uint32_t address;
    uint16_t levels[QCOM_RPMH_MAX_LEVELS];
    unsigned level_count;
} QcomRpmhResource;

enum {QcomRpmhOk = 0, QcomRpmhNoDb = -1, QcomRpmhMissing = -2, QcomRpmhCorrupt = -3, QcomRpmhNoLevel = -4, QcomRpmhArgument = -5};

/* Looks name (up to 8 characters) up in a copy of the command database; levels are the ARC's voltage levels (aux data) when it has
 * them. */
int qcom_cmd_db_find(const uint8_t *db, size_t bytes, const char *name, QcomRpmhResource *out);
/* The ARC level index for a request of at least level (the highest index when level is above all of them; 0 turns the vote off). */
int qcom_rpmh_level_index(const QcomRpmhResource *r, uint32_t level, uint32_t *index);

typedef struct {uint32_t offset, value;} QcomRpmhWrite;

enum {
    QCOM_RPMH_TCS_STATUS_IDLE = 1u << 0,       /* CONTROLLER_IDLE in DRV_TCS_STATUS */
    QCOM_RPMH_CMD_STATUS_ISSUED = 1u << 0,     /* CMD_STATUS_ISSUED in DRV_CMD_STATUS */
    QCOM_RPMH_CMD_STATUS_COMPL = 1u << 16,     /* CMD_STATUS_COMPL in DRV_CMD_STATUS */
    QCOM_RPMH_ACTIVE_MAX_CMDS = 4u,
    QCOM_RPMH_SLEEP_WAKE_MAX_CMDS = 16u,
};

/* The register layout of an RSC DRV; offsets are relative to the TCS block (DRV base + tcs-offset).
 * Keep the 11-field layout ABI-compatible across all board archives (including SDX70). */
typedef struct {
    uint32_t tcs_stride, cmd_stride, irq_status, irq_clear, wait_for_cmpl, control, status, cmd_enable, cmd_msgid, cmd_addr, cmd_data;
} QcomRscLayout;

/* The layout for a DRV whose id register reads drv_id (major version in bits 23:16). */
QcomRscLayout qcom_rsc_layout(uint32_t drv_id);
/* Offset (relative to TCS block) of DRV_TCS_STATUS (bit 0 = CONTROLLER_IDLE). */
static inline uint32_t qcom_rpmh_tcs_status_offset(const QcomRscLayout *l, unsigned tcs)
{
    return l->tcs_stride * tcs + l->status;
}
/* Offset (relative to TCS block) of DRV_CMD_STATUS for command slot cmd (bit 16 = CMD_STATUS_COMPL). */
static inline uint32_t qcom_rpmh_cmd_status_offset(const QcomRscLayout *l, unsigned tcs, unsigned cmd)
{
    return l->tcs_stride * tcs + l->cmd_stride * cmd + l->cmd_data + 4u;
}
/* True when a DRV_TCS_STATUS reading reports CONTROLLER_IDLE (bit 0). */
static inline int qcom_rpmh_tcs_idle(uint32_t status_reg)
{
    return (status_reg & QCOM_RPMH_TCS_STATUS_IDLE) != 0u;
}
/* The writes of an active request of count (<= 4) data commands in TCS tcs, in order, ending with the trigger. Returns the number of
 * writes, 0 on bad arguments. */
unsigned qcom_rpmh_active_request(const QcomRscLayout *l, unsigned tcs, const uint32_t *addresses, const uint32_t *values, unsigned count,
                                  QcomRpmhWrite *writes, unsigned capacity);
/* The writes to program a SLEEP_SET (TCS 3..4) or WAKE_SET (TCS 5..6) solver-triggered TCS (0..16 commands).
 * Sets control=0 (never CONTROL_ACTIVE_MODE | CONTROL_TRIGGER) so SM8550 RSC hardware executes the TCS automatically on sleep entry/exit.
 * Passing count=0 clears control, cmd_enable, and wait_for_cmpl. Returns write count, or 0 on bad arguments. */
unsigned qcom_rpmh_sleep_wake_request(const QcomRscLayout *l, unsigned tcs, const uint32_t *addresses, const uint32_t *values, unsigned count,
                                      QcomRpmhWrite *writes, unsigned capacity);
/* The writes that return the TCS to idle after its done interrupt. */
unsigned qcom_rpmh_finish(const QcomRscLayout *l, unsigned tcs, QcomRpmhWrite *writes, unsigned capacity);

#ifdef __cplusplus
}
#endif
#endif
