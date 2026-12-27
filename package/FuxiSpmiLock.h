/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Lightweight cross-module spin lock serializing SM8550 PMIC Arbiter v7 accesses to shared
 * PMK8550 SDAM2 (SID 0, PPID 0x071: reboot-reason cell 0x48 in BootReset.c and RTC offset
 * cell 0xbc in BoardClock.cpp). Strong definitions live in BootReset.c (sheng-source-storage);
 * consumers in other kernel archives (e.g. BoardClock.cpp in libNativeLegacyDisplay) resolve
 * them via weak_import with safe freestanding fallback for host tests. */
#ifndef FUXI_SPMI_LOCK_H
#define FUXI_SPMI_LOCK_H

#ifdef __cplusplus
extern "C" {
#endif

#if defined(FUXI_SPMI_LOCK_IMPL)
int fuxi_spmi_sdam_lock(void);
void fuxi_spmi_sdam_unlock(void);

static inline int fuxi_spmi_sdam_acquire(void)
{
    return fuxi_spmi_sdam_lock();
}

static inline void fuxi_spmi_sdam_release(void)
{
    fuxi_spmi_sdam_unlock();
}
#else
extern int fuxi_spmi_sdam_lock(void) __attribute__((weak_import));
extern void fuxi_spmi_sdam_unlock(void) __attribute__((weak_import));

static inline int fuxi_spmi_sdam_acquire(void)
{
    return (&fuxi_spmi_sdam_lock != 0) ? fuxi_spmi_sdam_lock() : 1;
}

static inline void fuxi_spmi_sdam_release(void)
{
    if (&fuxi_spmi_sdam_unlock != 0) fuxi_spmi_sdam_unlock();
}
#endif

#ifdef __cplusplus
}
#endif

#endif /* FUXI_SPMI_LOCK_H */
