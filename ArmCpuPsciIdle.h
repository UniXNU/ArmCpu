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
//   5 = lpm: secondary cores, panel on or off, with the selection of the stock SM8550 kernel's cpuidle governor (below)
#define ARMCPU_PSCI_MODE_OFF       0u
#define ARMCPU_PSCI_MODE_PANEL_OFF 1u
#define ARMCPU_PSCI_MODE_ADAPTIVE  2u
#define ARMCPU_PSCI_MODE_CANARY    3u
#define ARMCPU_PSCI_MODE_PARKED    4u
#define ARMCPU_PSCI_MODE_LPM       5u
#define ARMCPU_PSCI_MODE_MAX       ARMCPU_PSCI_MODE_LPM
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

// Mode 5. The "qcom-cpu-lpm" cpuidle governor (MiCode Xiaomi_Kernel_OpenSource fuxi-t-oss, drivers/cpuidle/governors/qcom-lpm.c)
// with its two states on this chip, WFI and the core rail power-down:
//   - after work a core stays in WFI for the busy hysteresis (sched_avg.c sched_lpm_disallowed_time; the stock settings
//     sched_util_busy_hyst_cpu_ns are 8.5 ms, 2 ms for the prime core), then a timer has it choose again;
//   - it powers down when its next timer is at least the state's min-residency-us away (kalama.dtsi idle-states), unless the last
//     five idle periods or the last five wake IPIs predict an earlier wake (find_deviation, cpu_predict);
//   - a WFI chosen by prediction ends by a timer shortly after the predicted wake (start_prediction_timer), and the next choice is
//     made without prediction.
#define ARMCPU_LPM_SAMPLES          5u      // MAXSAMPLES
#define ARMCPU_LPM_TIMER_ADD_US     100u    // PRED_TIMER_ADD
#define ARMCPU_LPM_PREMATURE        3u      // PRED_PREMATURE_CNT
#define ARMCPU_LPM_REF_STDDEV_US    500u    // PRED_REF_STDDEV
// An idle period that follows one ended by the governor's own timer within this time had no thread run in between, so it does not
// start the busy hysteresis again.
#define ARMCPU_LPM_REENTER_US       100u

struct armcpu_lpm_state {
    uint32_t min_residency_us, exit_latency_us, busy_hyst_us;   // exit latency: the device tree's entry plus exit latency
};
// The state of a core by its MIDR_EL1 part number: Cortex-A510 SILVER_OFF, A710 and A715 GOLD_OFF, X3 GOLD_PLUS_OFF. 0 for other cores.
static inline int armcpu_lpm_state_for(uint32_t part, struct armcpu_lpm_state *s)
{
    switch (part) {
    case 0xd46u: s->min_residency_us = 6700u; s->exit_latency_us = 1300u; s->busy_hyst_us = 8500u; return 1;
    case 0xd47u:
    case 0xd4du: s->min_residency_us = 8136u; s->exit_latency_us = 1900u; s->busy_hyst_us = 8500u; return 1;
    case 0xd4eu: s->min_residency_us = 7480u; s->exit_latency_us = 1850u; s->busy_hyst_us = 2000u; return 1;
    default: return 0;
    }
}

struct armcpu_lpm {
    uint32_t resi_us[ARMCPU_LPM_SAMPLES];
    uint8_t  down[ARMCPU_LPM_SAMPLES];      // the period was a power-down
    uint8_t  samples, at;
    uint8_t  history_invalid, timer_wake;   // the prediction timer ended the last period; add the next period to the sample before it
    uint8_t  chosen;                        // this idle period may power down
    uint8_t  entered;                       // and did
    uint8_t  own_timer;                     // 1 hysteresis timer, 2 prediction timer set for this period
    uint8_t  own_wake;                      // the last period ended by it
    uint32_t ipi_us[ARMCPU_LPM_SAMPLES];    // times between wake IPIs to this core, written by the sending cores
    uint32_t ipi_at;
    uint64_t ipi_last_us;
    uint64_t start_us, exit_us, busy_until_us, own_deadline_us;
    uint64_t periods, busy, residency, predicted;   // idle periods, and those kept in WFI by hysteresis, by the timer, by prediction
};

static inline uint32_t armcpu_lpm_sqrt(uint64_t v)
{
    uint64_t r = 0u, bit = UINT64_C(1) << 62;
    while (bit > v) bit >>= 2;
    for (; bit != 0u; bit >>= 2) {
        if (v >= r + bit) { v -= r + bit; r = (r >> 1) + bit; } else { r >>= 1; }
    }
    return (uint32_t)r;
}

// The mean of the samples when they vary little, leaving out at most one highest one; 0 for no prediction. A mean beyond the next
// timer or the state's residency is no prediction either.
static inline uint64_t armcpu_lpm_deviation(const uint32_t *samples, uint64_t sleep_us, uint32_t min_residency_us)
{
    uint64_t limit = UINT64_MAX;
    for (;;) {
        uint64_t most = 0u, mean = 0u, spread = 0u;
        uint32_t used = 0u;
        for (uint32_t i = 0u; i < ARMCPU_LPM_SAMPLES; ++i) {
            if (samples[i] > limit) continue;
            mean += samples[i];
            ++used;
            if (samples[i] > most) most = samples[i];
        }
        if (used == 0u) return 0u;
        mean /= used;
        for (uint32_t i = 0u; i < ARMCPU_LPM_SAMPLES; ++i) {
            if (samples[i] > limit) continue;
            const uint64_t d = samples[i] > mean ? samples[i] - mean : mean - samples[i];
            spread += d * d;
        }
        const uint32_t dev = armcpu_lpm_sqrt(spread / used);
        if ((mean > (uint64_t)dev * 6u && used >= ARMCPU_LPM_SAMPLES - 1u) || dev <= ARMCPU_LPM_REF_STDDEV_US) {
            return mean >= sleep_us || mean > min_residency_us ? 0u : mean;
        }
        if (used <= ARMCPU_LPM_SAMPLES - 1u || most == 0u) return 0u;
        limit = most - 1u;
    }
}

static inline uint64_t armcpu_lpm_predict(struct armcpu_lpm *l, const struct armcpu_lpm_state *s, uint64_t sleep_us)
{
    if (l->history_invalid) {
        l->history_invalid = 0u;
        l->timer_wake = 1u;
        return 0u;
    }
    if (l->samples < ARMCPU_LPM_SAMPLES) return 0u;
    const uint64_t mean = armcpu_lpm_deviation(l->resi_us, sleep_us, s->min_residency_us);
    if (mean != 0u) return mean;
    uint32_t early = 0u;
    uint64_t sum = 0u;
    for (uint32_t i = 0u; i < ARMCPU_LPM_SAMPLES; ++i) {
        if (l->down[i] && l->resi_us[i] < s->min_residency_us) { ++early; sum += l->resi_us[i]; }
    }
    if (early >= ARMCPU_LPM_PREMATURE) return sum / early;
    uint32_t ipi[ARMCPU_LPM_SAMPLES];
    for (uint32_t i = 0u; i < ARMCPU_LPM_SAMPLES; ++i) ipi[i] = __atomic_load_n(&l->ipi_us[i], __ATOMIC_RELAXED);
    return armcpu_lpm_deviation(ipi, sleep_us, s->min_residency_us);
}

// A wake IPI to the core, on the sending core.
static inline void armcpu_lpm_note_ipi(struct armcpu_lpm *l, uint64_t now_us)
{
    const uint64_t last = __atomic_exchange_n(&l->ipi_last_us, now_us, __ATOMIC_RELAXED);
    const uint64_t gap = now_us > last ? now_us - last : 0u;
    const uint32_t at = __atomic_fetch_add(&l->ipi_at, 1u, __ATOMIC_RELAXED) % ARMCPU_LPM_SAMPLES;
    __atomic_store_n(&l->ipi_us[at], gap > UINT64_C(0xffffffff) ? 0xffffffffu : (uint32_t)gap, __ATOMIC_RELAXED);
}

// Idle entry: whether the core may power down (l->chosen). sleep_us: the time to its next timer. Returns the time after which a
// timer has to end a WFI for the next choice, 0 for none.
static inline uint64_t armcpu_lpm_enter(struct armcpu_lpm *l, const struct armcpu_lpm_state *s, uint64_t now_us, uint64_t sleep_us)
{
    if (!l->own_wake || now_us - l->exit_us > ARMCPU_LPM_REENTER_US) l->busy_until_us = now_us + s->busy_hyst_us;
    l->own_wake = l->own_timer = l->chosen = l->entered = 0u;
    l->start_us = now_us;
    ++l->periods;
    if (now_us < l->busy_until_us) {
        ++l->busy;
        l->own_timer = 1u;
        l->own_deadline_us = l->busy_until_us;
        return l->busy_until_us - now_us;
    }
    if (s->min_residency_us > sleep_us) {
        ++l->residency;
        return 0u;
    }
    const uint64_t predicted = armcpu_lpm_predict(l, s, sleep_us);
    if (predicted == 0u || predicted >= s->min_residency_us) {
        l->chosen = 1u;
        return 0u;
    }
    ++l->predicted;
    const uint64_t most = s->min_residency_us - 1u;
    uint64_t timer = predicted + ARMCPU_LPM_TIMER_ADD_US;
    if (timer > most) timer = most;
    if (sleep_us <= timer || sleep_us - timer <= most) return 0u;
    l->own_timer = 2u;
    l->own_deadline_us = now_us + timer;
    return timer;
}

// Idle exit: records the period.
static inline void armcpu_lpm_exit(struct armcpu_lpm *l, const struct armcpu_lpm_state *s, uint64_t now_us)
{
    uint64_t us = now_us > l->start_us ? now_us - l->start_us : 0u;
    if (l->entered && us > s->exit_latency_us) us -= s->exit_latency_us;
    if (us > UINT64_C(0x7fffffff)) us = UINT64_C(0x7fffffff);
    if (l->timer_wake) {
        l->at = (uint8_t)((l->at + ARMCPU_LPM_SAMPLES - 1u) % ARMCPU_LPM_SAMPLES);
        us += l->resi_us[l->at];
        if (us > UINT64_C(0x7fffffff)) us = UINT64_C(0x7fffffff);
        l->timer_wake = 0u;
    }
    l->resi_us[l->at] = (uint32_t)us;
    l->down[l->at] = l->entered;
    l->at = (uint8_t)((l->at + 1u) % ARMCPU_LPM_SAMPLES);
    if (l->samples < ARMCPU_LPM_SAMPLES) ++l->samples;
    l->own_wake = l->own_timer != 0u && now_us >= l->own_deadline_us;
    if (l->own_wake && l->own_timer == 2u) l->history_invalid = 1u;
    l->exit_us = now_us;
}

struct armcpu_psci_core {
    struct armcpu_lpm lpm;
    struct armcpu_lpm_state lpm_state;
    uint32_t lpm_known;             // 0 not asked yet, 1 the core has a state, 2 it has none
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
    if (mode == ARMCPU_PSCI_MODE_LPM) {
        return c->lpm.chosen ? 1 : 0;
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
