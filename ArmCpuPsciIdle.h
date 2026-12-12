// SPDX-License-Identifier: BSD-2-Clause-Patent
// Opt-in PSCI CPU_SUSPEND idle core power-down policy and state tracking for ArmCpu.
// Pure C11 header with zero kernel dependencies; host-tested by tests/armcpu_psci_idle_host.c.
#ifndef ARMCPU_PSCI_IDLE_H
#define ARMCPU_PSCI_IDLE_H
#include <stdint.h>

// PSCI 1.0/1.1 SMC64 CPU_SUSPEND function ID and SM8550 DT core rail power-collapse state.
// SM8550 DT defines only 0x40000004 (power-down) with no retention state; never probe 0x00000001.
#define ARMCPU_PSCI_FN_CPU_SUSPEND      UINT64_C(0xc4000001)
#define ARMCPU_PSCI_STATE_POWERDOWN     0x40000004u

// armcpu-psci-idle modes:
//   0 = off (plain WFI)
//   1 = panel_off=1 only, secondary cores (CPU 1..7)
//   2 = panel_off=1 + bright-screen adaptive idle (>= 8 ms residency streak, suppressed during active GPU render)
//   3 = canary: panel_off=1 only, single E-core (CPU 2, zero peripheral SPIs routed)
//   4 = parked: panel_off=1 only, secondary cores whose bit is set in parked_mask
#define ARMCPU_PSCI_MODE_OFF       0u
#define ARMCPU_PSCI_MODE_PANEL_OFF 1u
#define ARMCPU_PSCI_MODE_ADAPTIVE  2u
#define ARMCPU_PSCI_MODE_CANARY    3u
#define ARMCPU_PSCI_MODE_PARKED    4u
#define ARMCPU_PSCI_MODE_MAX       ARMCPU_PSCI_MODE_PARKED
#define ARMCPU_PSCI_CANARY_CPU     2u

// Safety and residency thresholds matching SM8550 DT min-residency-us (6700..8136 us).
#define ARMCPU_PSCI_BRIGHT_MIN_US     8000u
#define ARMCPU_PSCI_BRIGHT_STREAK     2u
#define ARMCPU_PSCI_PANEL_OFF_SHORT_US 1000u
#define ARMCPU_PSCI_PANEL_OFF_BACKOFF 3u
#define ARMCPU_PSCI_MAX_CONSEC_ERRORS 16u

struct armcpu_psci_core {
    uint32_t long_streak;
    uint32_t short_streak;
    uint32_t consec_errors;
    uint32_t disarmed;
    uint32_t in_flight;
    int32_t  last_err;
    uint64_t last_idle_us;
    uint64_t attempts;
    uint64_t powerdowns;
    uint64_t inline_ret;
    uint64_t errors;
    uint64_t migrated;
    uint64_t skip_timer;
    uint64_t skip_short;
    uint64_t gicr_rewakes;
} __attribute__((aligned(128)));

static inline void armcpu_psci_record_exit(struct armcpu_psci_core *c, uint64_t idle_us)
{
    c->last_idle_us = idle_us;
    if (idle_us >= ARMCPU_PSCI_BRIGHT_MIN_US) {
        if (c->long_streak < 64u) c->long_streak = c->long_streak + 1u;
        c->short_streak = 0u;
    } else if (idle_us < ARMCPU_PSCI_PANEL_OFF_SHORT_US) {
        c->long_streak = 0u;
        if (c->short_streak < 64u) c->short_streak = c->short_streak + 1u;
    } else {
        c->long_streak = 0u;
        c->short_streak = 0u;
    }
}

static inline int armcpu_psci_should_enter_ex(
    const struct armcpu_psci_core *c,
    uint32_t mode,
    uint32_t cpu_id,
    int is_secondary,
    int ready,
    int sleeping,
    int panel_off,
    int active_gpu_render,
    uint32_t parked_mask)
{
    if (mode == ARMCPU_PSCI_MODE_OFF || !is_secondary || !ready || sleeping || c->disarmed) {
        return 0;
    }
    if (mode == ARMCPU_PSCI_MODE_PARKED) {
        if (!panel_off || ((parked_mask & (1u << (cpu_id & 7u))) == 0u)) {
            return 0;
        }
        return c->short_streak < ARMCPU_PSCI_PANEL_OFF_BACKOFF ? 1 : 0;
    }
    if (mode == ARMCPU_PSCI_MODE_CANARY) {
        if (cpu_id != ARMCPU_PSCI_CANARY_CPU || !panel_off) return 0;
        return c->short_streak < ARMCPU_PSCI_PANEL_OFF_BACKOFF ? 1 : 0;
    }
    if (panel_off) {
        return c->short_streak < ARMCPU_PSCI_PANEL_OFF_BACKOFF ? 1 : 0;
    }
    if (mode != ARMCPU_PSCI_MODE_ADAPTIVE || active_gpu_render) {
        return 0;
    }
    return c->long_streak >= ARMCPU_PSCI_BRIGHT_STREAK ? 1 : 0;
}

static inline int armcpu_psci_should_enter(
    const struct armcpu_psci_core *c,
    uint32_t mode,
    uint32_t cpu_id,
    int is_secondary,
    int ready,
    int sleeping,
    int panel_off,
    int active_gpu_render)
{
    return armcpu_psci_should_enter_ex(
        c, mode, cpu_id, is_secondary, ready, sleeping, panel_off, active_gpu_render, 0u);
}

static inline void armcpu_psci_note_inline(struct armcpu_psci_core *c, int32_t rc)
{
    c->in_flight = 0u;
    if (rc == 0) {
        c->inline_ret = c->inline_ret + 1u;
        c->consec_errors = 0u;
    } else {
        c->errors = c->errors + 1u;
        c->last_err = rc;
        c->consec_errors = c->consec_errors + 1u;
        if (c->consec_errors >= ARMCPU_PSCI_MAX_CONSEC_ERRORS &&
            c->powerdowns == 0u && c->inline_ret == 0u) {
            c->disarmed = 1u;
        }
    }
}

static inline void armcpu_psci_note_resume(struct armcpu_psci_core *c)
{
    if (c->in_flight != 0u) {
        c->in_flight = 0u;
        c->powerdowns = c->powerdowns + 1u;
        c->consec_errors = 0u;
    }
}

#endif
