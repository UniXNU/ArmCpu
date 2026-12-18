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
//   1 = panel_off=1 only, secondary cores (CPU 1..15)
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
#define ARMCPU_PSCI_MAX_SLOTS      16u

// Safety and residency thresholds matching SM8550 DT min-residency-us (6700..8136 us).
#define ARMCPU_PSCI_BRIGHT_MIN_US     8000u
#define ARMCPU_PSCI_BRIGHT_STREAK     2u
#define ARMCPU_PSCI_PANEL_OFF_SHORT_US 1000u
#define ARMCPU_PSCI_PANEL_OFF_BACKOFF 3u
#define ARMCPU_PSCI_MAX_CONSEC_ERRORS 16u

// XNU's debugger rendezvous (osfmk/arm/model_dep.c DebuggerXCallEnter, run by every stackshot and panic) sets mp_kdp_trap, sends
// an IPI to each core it counts as running, and only then opens its ack window: debug_ack_timeout, 240000 counter ticks (12.5 ms
// at 19.2 MHz). A core in WFI takes the IPI at once. A core in a PSCI power-down is still running to XNU, but takes the IPI only
// after the hypervisor and firmware bring it back and it runs the kernel's reset path; after a long park that has taken longer
// than the window, and the rendezvous panicked ("Debugger synch pending on cpu N"). So while a rendezvous is open no core powers
// down, and the core sending its IPIs first brings back every core in a power-down and waits for them, at most
// ARMCPU_PSCI_DEBUG_WAKE_LIMIT_US, sending the wake again every ARMCPU_PSCI_DEBUG_REKICK_US.
#define ARMCPU_PSCI_DEBUG_WAKE_LIMIT_US 50000u
#define ARMCPU_PSCI_DEBUG_REKICK_US      2000u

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
    // Debugger rendezvous: times brought back from a power-down for one, times not back within the limit, idle entries kept out
    // of a power-down because one was open, and the longest wait for this core to come back (counter ticks).
    uint32_t dbg_wakes;
    uint32_t dbg_timeouts;
    uint32_t dbg_skips;
    uint32_t dbg_wait_most;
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
        if (!panel_off || cpu_id >= ARMCPU_PSCI_MAX_SLOTS || ((parked_mask & (1u << cpu_id)) == 0u)) {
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

// The extended policy, refused while a debugger rendezvous is open (debugger_sync: XNU's mp_kdp_trap != 0).
static inline int armcpu_psci_should_enter_v3(
    const struct armcpu_psci_core *c,
    uint32_t mode,
    uint32_t cpu_id,
    int is_secondary,
    int ready,
    int sleeping,
    int panel_off,
    int active_gpu_render,
    uint32_t parked_mask,
    int debugger_sync)
{
    if (debugger_sync) {
        return 0;
    }
    return armcpu_psci_should_enter_ex(
        c, mode, cpu_id, is_secondary, ready, sleeping, panel_off, active_gpu_render, parked_mask);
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

// The core set in_flight and then found a debugger rendezvous open: it stays in WFI instead, so the sender, which may already be
// waiting for in_flight to clear, goes on.
static inline void armcpu_psci_note_debug_skip(struct armcpu_psci_core *c)
{
    __atomic_store_n(&c->in_flight, 0u, __ATOMIC_RELEASE);
    c->dbg_skips = c->dbg_skips + 1u;
}

// Cores other than self in or entering a power-down (slots up to ARMCPU_PSCI_MAX_SLOTS).
static inline uint32_t armcpu_psci_down_mask(const struct armcpu_psci_core *cores, uint32_t slots, uint32_t self)
{
    uint32_t mask = 0u;
    if (slots > ARMCPU_PSCI_MAX_SLOTS) {
        slots = ARMCPU_PSCI_MAX_SLOTS;
    }
    for (uint32_t c = 0u; c < slots; ++c) {
        if (c != self && __atomic_load_n(&cores[c].in_flight, __ATOMIC_ACQUIRE) != 0u) {
            mask |= 1u << c;
        }
    }
    return mask;
}

// The clock (counter ticks) and the wake IPI the rendezvous wait uses.
struct armcpu_psci_wake_ops {
    uint64_t (*now)(void *ctx);
    void (*kick)(void *ctx, uint32_t cpu);
    void *ctx;
};

static inline void armcpu_psci_note_debug_wait(struct armcpu_psci_core *c, uint64_t ticks)
{
    const uint32_t t = ticks > UINT64_C(0xffffffff) ? 0xffffffffu : (uint32_t)ticks;
    __atomic_fetch_add(&c->dbg_wakes, 1u, __ATOMIC_RELAXED);
    if (t > __atomic_load_n(&c->dbg_wait_most, __ATOMIC_RELAXED)) {
        __atomic_store_n(&c->dbg_wait_most, t, __ATOMIC_RELAXED);
    }
}

// Run on the sending core, interrupts masked, while a debugger rendezvous is open: sends a wake IPI to every other core in a
// power-down, all at once so they come back in parallel, then waits until each has left it (in_flight cleared by its resume or
// inline return), sending the wake again to those still down every rekick ticks, for at most limit ticks. The rendezvous' own
// IPIs follow; the woken cores stay in WFI meanwhile (armcpu_psci_should_enter_v3). Returns the cores still down at the limit.
static inline uint32_t armcpu_psci_debug_wake(struct armcpu_psci_core *cores, uint32_t slots, uint32_t self,
                                              uint64_t limit, uint64_t rekick, const struct armcpu_psci_wake_ops *ops)
{
    if (slots > ARMCPU_PSCI_MAX_SLOTS) {
        slots = ARMCPU_PSCI_MAX_SLOTS;
    }
    uint32_t down = armcpu_psci_down_mask(cores, slots, self);
    if (down == 0u) {
        return 0u;
    }
    const uint64_t start = ops->now(ops->ctx);
    uint64_t kicked = start;
    for (uint32_t c = 0u; c < slots; ++c) {
        if ((down & (1u << c)) != 0u) {
            ops->kick(ops->ctx, c);
        }
    }
    for (;;) {
        const uint64_t t = ops->now(ops->ctx);
        const uint32_t back = down & ~armcpu_psci_down_mask(cores, slots, self);
        for (uint32_t c = 0u; c < slots; ++c) {
            if ((back & (1u << c)) != 0u) {
                armcpu_psci_note_debug_wait(&cores[c], t - start);
            }
        }
        down &= ~back;
        if (down == 0u) {
            return 0u;
        }
        if (t - start >= limit) {
            for (uint32_t c = 0u; c < slots; ++c) {
                if ((down & (1u << c)) != 0u) {
                    __atomic_fetch_add(&cores[c].dbg_timeouts, 1u, __ATOMIC_RELAXED);
                }
            }
            return down;
        }
        if (t - kicked >= rekick) {
            for (uint32_t c = 0u; c < slots; ++c) {
                if ((down & (1u << c)) != 0u) {
                    ops->kick(ops->ctx, c);
                }
            }
            kicked = t;
        }
    }
}

#endif
