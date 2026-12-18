// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../ArmCpuPsciIdle.h"

static unsigned g_checks = 0;
#define CHECK(expr) do { \
    if (!(expr)) { \
        fprintf(stderr, "%s:%d: FAILED: %s\n", __FILE__, __LINE__, #expr); \
        exit(1); \
    } \
    ++g_checks; \
} while (0)

static void test_gates_and_modes(void)
{
    struct armcpu_psci_core c;
    memset(&c, 0, sizeof c);

    // Mode 0 always refuses.
    CHECK(armcpu_psci_should_enter(&c, ARMCPU_PSCI_MODE_OFF, 2u, 1, 1, 0, 1, 0) == 0);
    // Boot CPU (is_secondary == 0) always refuses.
    CHECK(armcpu_psci_should_enter(&c, ARMCPU_PSCI_MODE_ADAPTIVE, 0u, 0, 1, 0, 1, 0) == 0);
    // Not ready or system sleeping always refuses.
    CHECK(armcpu_psci_should_enter(&c, ARMCPU_PSCI_MODE_PANEL_OFF, 2u, 1, 0, 0, 1, 0) == 0);
    CHECK(armcpu_psci_should_enter(&c, ARMCPU_PSCI_MODE_PANEL_OFF, 2u, 1, 1, 1, 1, 0) == 0);

    // Mode 3 (canary): ONLY CPU 2, ONLY on panel_off=1.
    CHECK(armcpu_psci_should_enter(&c, ARMCPU_PSCI_MODE_CANARY, 2u, 1, 1, 0, 1, 0) == 1);
    CHECK(armcpu_psci_should_enter(&c, ARMCPU_PSCI_MODE_CANARY, 2u, 1, 1, 0, 0, 0) == 0);
    CHECK(armcpu_psci_should_enter(&c, ARMCPU_PSCI_MODE_CANARY, 1u, 1, 1, 0, 1, 0) == 0);
    CHECK(armcpu_psci_should_enter(&c, ARMCPU_PSCI_MODE_CANARY, 3u, 1, 1, 0, 1, 0) == 0);

    // Mode 1: enters on panel_off=1 immediately for any secondary core, never on bright screen.
    CHECK(armcpu_psci_should_enter(&c, ARMCPU_PSCI_MODE_PANEL_OFF, 3u, 1, 1, 0, 1, 0) == 1);
    CHECK(armcpu_psci_should_enter(&c, ARMCPU_PSCI_MODE_PANEL_OFF, 3u, 1, 1, 0, 0, 0) == 0);
    armcpu_psci_record_exit(&c, 20000u);
    armcpu_psci_record_exit(&c, 20000u);
    CHECK(armcpu_psci_should_enter(&c, ARMCPU_PSCI_MODE_PANEL_OFF, 3u, 1, 1, 0, 0, 0) == 0);

    // Mode 2: enters on bright screen once >= 2 consecutive >= 8 ms idles occurred, unless active GPU render.
    CHECK(armcpu_psci_should_enter(&c, ARMCPU_PSCI_MODE_ADAPTIVE, 3u, 1, 1, 0, 0, 0) == 1);
    CHECK(armcpu_psci_should_enter(&c, ARMCPU_PSCI_MODE_ADAPTIVE, 3u, 1, 1, 0, 0, 1) == 0);
    // Canary stays strictly off on bright screen even after long streak.
    CHECK(armcpu_psci_should_enter(&c, ARMCPU_PSCI_MODE_CANARY, 2u, 1, 1, 0, 0, 0) == 0);
}

static void test_parked_mode(void)
{
    struct armcpu_psci_core c;
    memset(&c, 0, sizeof c);

    // Legacy 8-arg wrapper passes parked_mask=0, so MODE_PARKED must never enter through it.
    CHECK(armcpu_psci_should_enter(&c, ARMCPU_PSCI_MODE_PARKED, 3u, 1, 1, 0, 1, 0) == 0);

    // Empty parked_mask refuses all cores even on panel_off=1.
    for (uint32_t cpu = 0; cpu < 8u; ++cpu) {
        CHECK(armcpu_psci_should_enter_ex(&c, ARMCPU_PSCI_MODE_PARKED, cpu, cpu != 0u, 1, 0, 1, 0, 0u) == 0);
    }

    // P-core park (0xF8 = CPU 3..7): only CPU 3..7 enter on panel_off=1; CPU 0..2 stay in WFI.
    const uint32_t pcore_mask = 0xf8u;
    for (uint32_t cpu = 0; cpu < 8u; ++cpu) {
        const int expect = (cpu >= 3u) ? 1 : 0;
        CHECK(armcpu_psci_should_enter_ex(&c, ARMCPU_PSCI_MODE_PARKED, cpu, cpu != 0u, 1, 0, 1, 0, pcore_mask) == expect);
    }

    // Full secondary park (0xFE = CPU 1..7, even if bit 0 were erroneously set): boot CPU 0 never enters.
    CHECK(armcpu_psci_should_enter_ex(&c, ARMCPU_PSCI_MODE_PARKED, 0u, 0, 1, 0, 1, 0, 0xffu) == 0);
    for (uint32_t cpu = 1u; cpu < 8u; ++cpu) {
        CHECK(armcpu_psci_should_enter_ex(&c, ARMCPU_PSCI_MODE_PARKED, cpu, 1, 1, 0, 1, 0, 0xfeu) == 1);
    }

    // Bright screen (panel_off=0) never enters MODE_PARKED even after long idle streaks.
    armcpu_psci_record_exit(&c, 20000u);
    armcpu_psci_record_exit(&c, 20000u);
    CHECK(armcpu_psci_should_enter_ex(&c, ARMCPU_PSCI_MODE_PARKED, 4u, 1, 1, 0, 0, 0, 0xfeu) == 0);

    // Sleeping / not ready / disarmed refuse even with parked_mask set.
    CHECK(armcpu_psci_should_enter_ex(&c, ARMCPU_PSCI_MODE_PARKED, 4u, 1, 0, 0, 1, 0, 0xfeu) == 0);
    CHECK(armcpu_psci_should_enter_ex(&c, ARMCPU_PSCI_MODE_PARKED, 4u, 1, 1, 1, 1, 0, 0xfeu) == 0);
    c.disarmed = 1u;
    CHECK(armcpu_psci_should_enter_ex(&c, ARMCPU_PSCI_MODE_PARKED, 4u, 1, 1, 0, 1, 0, 0xfeu) == 0);
    c.disarmed = 0u;

    // Short-wake backoff applies in MODE_PARKED too (>= 3 sub-ms wakes pause entry until >= 1 ms idle).
    armcpu_psci_record_exit(&c, 100u);
    armcpu_psci_record_exit(&c, 100u);
    CHECK(armcpu_psci_should_enter_ex(&c, ARMCPU_PSCI_MODE_PARKED, 4u, 1, 1, 0, 1, 0, 0xfeu) == 1);
    armcpu_psci_record_exit(&c, 100u);
    CHECK(armcpu_psci_should_enter_ex(&c, ARMCPU_PSCI_MODE_PARKED, 4u, 1, 1, 0, 1, 0, 0xfeu) == 0);
    armcpu_psci_record_exit(&c, 1200u);
    CHECK(armcpu_psci_should_enter_ex(&c, ARMCPU_PSCI_MODE_PARKED, 4u, 1, 1, 0, 1, 0, 0xfeu) == 1);
}

static void test_residency_predictor(void)
{
    struct armcpu_psci_core c;
    memset(&c, 0, sizeof c);

    // Bright screen needs 2 consecutive >= 8000 us periods.
    CHECK(armcpu_psci_should_enter(&c, ARMCPU_PSCI_MODE_ADAPTIVE, 4u, 1, 1, 0, 0, 0) == 0);
    armcpu_psci_record_exit(&c, 7999u);
    CHECK(c.long_streak == 0u && c.short_streak == 0u);
    armcpu_psci_record_exit(&c, 8000u);
    CHECK(c.long_streak == 1u);
    CHECK(armcpu_psci_should_enter(&c, ARMCPU_PSCI_MODE_ADAPTIVE, 4u, 1, 1, 0, 0, 0) == 0);
    armcpu_psci_record_exit(&c, 12000u);
    CHECK(c.long_streak == 2u);
    CHECK(armcpu_psci_should_enter(&c, ARMCPU_PSCI_MODE_ADAPTIVE, 4u, 1, 1, 0, 0, 0) == 1);

    // Single short wake (< 8000 us) immediately backs off bright screen.
    armcpu_psci_record_exit(&c, 500u);
    CHECK(c.long_streak == 0u && c.short_streak == 1u);
    CHECK(armcpu_psci_should_enter(&c, ARMCPU_PSCI_MODE_ADAPTIVE, 4u, 1, 1, 0, 0, 0) == 0);

    // On panel_off=1, 1..2 sub-ms wakes still allow power-down; 3 consecutive < 1000 us wakes back off.
    CHECK(armcpu_psci_should_enter(&c, ARMCPU_PSCI_MODE_PANEL_OFF, 4u, 1, 1, 0, 1, 0) == 1);
    armcpu_psci_record_exit(&c, 200u);
    CHECK(c.short_streak == 2u);
    CHECK(armcpu_psci_should_enter(&c, ARMCPU_PSCI_MODE_PANEL_OFF, 4u, 1, 1, 0, 1, 0) == 1);
    armcpu_psci_record_exit(&c, 150u);
    CHECK(c.short_streak == 3u);
    CHECK(armcpu_psci_should_enter(&c, ARMCPU_PSCI_MODE_PANEL_OFF, 4u, 1, 1, 0, 1, 0) == 0);

    // One >= 1000 us idle clears short_streak and re-enables panel_off power-down.
    armcpu_psci_record_exit(&c, 1000u);
    CHECK(c.short_streak == 0u);
    CHECK(armcpu_psci_should_enter(&c, ARMCPU_PSCI_MODE_PANEL_OFF, 4u, 1, 1, 0, 1, 0) == 1);
}

static void test_accounting_and_auto_disarm(void)
{
    struct armcpu_psci_core c;
    memset(&c, 0, sizeof c);

    // Inline return rc == 0.
    c.in_flight = 1u;
    armcpu_psci_note_inline(&c, 0);
    CHECK(c.in_flight == 0u && c.inline_ret == 1u && c.errors == 0u && c.disarmed == 0u);

    // True warm-reset power-down resume.
    c.in_flight = 1u;
    armcpu_psci_note_resume(&c);
    CHECK(c.in_flight == 0u && c.powerdowns == 1u && c.consec_errors == 0u);
    // Spurious resume without in_flight is a no-op.
    armcpu_psci_note_resume(&c);
    CHECK(c.powerdowns == 1u);

    // Auto-disarm only when 16 consecutive errors happen with zero prior successes.
    struct armcpu_psci_core fail;
    memset(&fail, 0, sizeof fail);
    for (unsigned i = 0; i < ARMCPU_PSCI_MAX_CONSEC_ERRORS - 1u; ++i) {
        fail.in_flight = 1u;
        armcpu_psci_note_inline(&fail, -2);
        CHECK(fail.disarmed == 0u);
    }
    fail.in_flight = 1u;
    armcpu_psci_note_inline(&fail, -2);
    CHECK(fail.disarmed == 1u && fail.errors == ARMCPU_PSCI_MAX_CONSEC_ERRORS && fail.last_err == -2);
    CHECK(armcpu_psci_should_enter(&fail, ARMCPU_PSCI_MODE_PANEL_OFF, 2u, 1, 1, 0, 1, 0) == 0);

    // If a core previously succeeded, transient errors (e.g. PSCI_DENIED) do not permanently disarm.
    for (unsigned i = 0; i < ARMCPU_PSCI_MAX_CONSEC_ERRORS + 2u; ++i) {
        c.in_flight = 1u;
        armcpu_psci_note_inline(&c, -3);
    }
    CHECK(c.disarmed == 0u && c.last_err == -3);
}

// A simulated set of cores for the debugger rendezvous tests. Time is in ticks of 1 us; every read of the clock advances it one
// tick. A core in a power-down (in_flight) comes back latency[c] ticks after the first kick it does not drop (lost[c] kicks are
// dropped first, as a wake that never arrives would be).
struct sim {
    struct armcpu_psci_core cores[ARMCPU_PSCI_MAX_SLOTS];
    uint64_t now;
    uint64_t latency[ARMCPU_PSCI_MAX_SLOTS];
    uint32_t lost[ARMCPU_PSCI_MAX_SLOTS];
    uint64_t wake_at[ARMCPU_PSCI_MAX_SLOTS];
    uint32_t kicks[ARMCPU_PSCI_MAX_SLOTS];
};

static void sim_init(struct sim *s, uint32_t down_mask, uint64_t latency)
{
    memset(s, 0, sizeof *s);
    for (uint32_t c = 0; c < ARMCPU_PSCI_MAX_SLOTS; ++c) {
        s->latency[c] = latency;
        if ((down_mask & (1u << c)) != 0u) s->cores[c].in_flight = 1u;
    }
}

static void sim_run_to(struct sim *s, uint64_t t)
{
    s->now = t;
    for (uint32_t c = 0; c < ARMCPU_PSCI_MAX_SLOTS; ++c) {
        if (s->wake_at[c] != 0u && s->wake_at[c] <= t) {
            s->wake_at[c] = 0u;
            armcpu_psci_note_resume(&s->cores[c]);
        }
    }
}

static uint64_t sim_now(void *ctx)
{
    struct sim *s = (struct sim *)ctx;
    sim_run_to(s, s->now + 1u);
    return s->now;
}

static void sim_kick(void *ctx, uint32_t cpu)
{
    struct sim *s = (struct sim *)ctx;
    const uint32_t slot = cpu & (ARMCPU_PSCI_MAX_SLOTS - 1u);
    s->kicks[slot] = s->kicks[slot] + 1u;
    if (s->lost[slot] != 0u) {
        s->lost[slot] = s->lost[slot] - 1u;
        return;
    }
    if (s->cores[slot].in_flight != 0u && s->wake_at[slot] == 0u) {
        s->wake_at[slot] = s->now + s->latency[slot];
    }
}

static struct armcpu_psci_wake_ops sim_ops(struct sim *s)
{
    struct armcpu_psci_wake_ops ops;
    ops.now = sim_now;
    ops.kick = sim_kick;
    ops.ctx = s;
    return ops;
}

static void test_debugger_sync_gate(void)
{
    struct armcpu_psci_core c;
    memset(&c, 0, sizeof c);

    // While XNU's debugger rendezvous is open (mp_kdp_trap != 0, every stackshot), no core powers down, in any mode.
    for (uint32_t mode = ARMCPU_PSCI_MODE_PANEL_OFF; mode <= ARMCPU_PSCI_MODE_MAX; ++mode) {
        for (uint32_t cpu = 1u; cpu < 8u; ++cpu) {
            CHECK(armcpu_psci_should_enter_v3(&c, mode, cpu, 1, 1, 0, 1, 0, 0xfeu, 1) == 0);
            // Without a rendezvous the answer matches the extended policy.
            CHECK(armcpu_psci_should_enter_v3(&c, mode, cpu, 1, 1, 0, 1, 0, 0xfeu, 0) ==
                  armcpu_psci_should_enter_ex(&c, mode, cpu, 1, 1, 0, 1, 0, 0xfeu));
        }
    }
    CHECK(armcpu_psci_should_enter_v3(&c, ARMCPU_PSCI_MODE_PARKED, 4u, 1, 1, 0, 1, 0, 0xf8u, 0) == 1);

    // A core that set in_flight and then saw the rendezvous backs out: in_flight cleared, counted, no attempt or error.
    c.in_flight = 1u;
    armcpu_psci_note_debug_skip(&c);
    CHECK(c.in_flight == 0u && c.dbg_skips == 1u && c.attempts == 0u && c.errors == 0u && c.consec_errors == 0u);
}

static void test_down_mask(void)
{
    struct sim s;
    sim_init(&s, 0xf9u, 1000u);
    // In or entering a power-down: in_flight. The sender itself is never in the mask.
    CHECK(armcpu_psci_down_mask(s.cores, 8u, 0u) == 0xf8u);
    CHECK(armcpu_psci_down_mask(s.cores, 8u, 3u) == 0xf1u);
    CHECK(armcpu_psci_down_mask(s.cores, 4u, 1u) == 0x09u);
    CHECK(armcpu_psci_down_mask(s.cores, 8u, 8u) == 0xf9u);
    sim_init(&s, 0u, 1000u);
    CHECK(armcpu_psci_down_mask(s.cores, 8u, 0u) == 0u);
}

static void test_debug_wake(void)
{
    struct sim s;
    struct armcpu_psci_wake_ops ops;

    // Nothing powered down: no kick, the clock is not even read.
    sim_init(&s, 0u, 1000u);
    ops = sim_ops(&s);
    CHECK(armcpu_psci_debug_wake(s.cores, 8u, 0u, 20000u, 2000u, &ops) == 0u);
    CHECK(s.now == 0u);
    for (uint32_t c = 0; c < 8u; ++c) CHECK(s.kicks[c] == 0u);

    // Five parked cores (3..7) each needing 15 ms: all are kicked at once, so the wait is one latency, not five.
    sim_init(&s, 0xf8u, 15000u);
    ops = sim_ops(&s);
    CHECK(armcpu_psci_debug_wake(s.cores, 8u, 1u, 20000u, 2000u, &ops) == 0u);
    CHECK(s.now >= 15000u && s.now < 15100u);
    for (uint32_t c = 0; c < 8u; ++c) {
        // One wake at the start, then one every 2 ms while the core is still down (2, 4, ... 14 ms): re-pending a pending SPI
        // changes nothing.
        CHECK(s.kicks[c] == (c >= 3u ? 8u : 0u));
        CHECK(s.cores[c].in_flight == 0u);
        CHECK(s.cores[c].dbg_wakes == (c >= 3u ? 1u : 0u));
        CHECK(s.cores[c].dbg_timeouts == 0u);
        if (c >= 3u) CHECK(s.cores[c].dbg_wait_most >= 15000u && s.cores[c].dbg_wait_most < 15100u);
        else CHECK(s.cores[c].dbg_wait_most == 0u);
        CHECK(s.cores[c].powerdowns == (c >= 3u ? 1u : 0u));
    }

    // The sender is never kicked even if its own slot says in_flight (it cannot be powered down while it runs this).
    sim_init(&s, 0x11u, 500u);
    ops = sim_ops(&s);
    CHECK(armcpu_psci_debug_wake(s.cores, 8u, 0u, 20000u, 2000u, &ops) == 0u);
    CHECK(s.kicks[0] == 0u && s.kicks[4] == 1u && s.cores[0].in_flight == 1u);

    // A wake that never arrives is sent again every rekick interval until it gets through.
    sim_init(&s, 0x80u, 1000u);
    s.lost[7] = 2u;
    ops = sim_ops(&s);
    CHECK(armcpu_psci_debug_wake(s.cores, 8u, 0u, 20000u, 2000u, &ops) == 0u);
    CHECK(s.kicks[7] == 3u);
    CHECK(s.now >= 5000u && s.now < 5100u);
    CHECK(s.cores[7].dbg_wakes == 1u && s.cores[7].dbg_wait_most >= 5000u);

    // A core that does not come back within the limit: the wait ends at the limit, the core is reported and counted, and the
    // cores that did come back are counted as woken.
    sim_init(&s, 0x18u, 1000u);
    s.latency[4] = 50000u;
    ops = sim_ops(&s);
    CHECK(armcpu_psci_debug_wake(s.cores, 8u, 0u, 20000u, 2000u, &ops) == 0x10u);
    CHECK(s.now >= 20000u && s.now < 20100u);
    CHECK(s.cores[3].dbg_wakes == 1u && s.cores[3].dbg_timeouts == 0u);
    CHECK(s.cores[4].dbg_wakes == 0u && s.cores[4].dbg_timeouts == 1u && s.cores[4].in_flight == 1u);
    CHECK(s.kicks[4] == 10u);

    // The longest wait is kept per core across rendezvous.
    sim_init(&s, 0x08u, 3000u);
    s.cores[3].dbg_wait_most = 9000u;
    ops = sim_ops(&s);
    CHECK(armcpu_psci_debug_wake(s.cores, 8u, 0u, 20000u, 2000u, &ops) == 0u);
    CHECK(s.cores[3].dbg_wait_most == 9000u);
}

// XNU's DebuggerXCallEnter (osfmk/arm/model_dep.c): signal every other core, then open the ack window (debug_ack_timeout,
// 240000 ticks = 12.5 ms at 19.2 MHz) and wait for every signalled core to take its IPI. A core in WFI takes it at once; a core in
// a PSCI power-down only after it is back. Returns the cores that had not answered when the window closed.
static uint32_t xnu_rendezvous(struct sim *s, uint32_t self, int fixed)
{
    struct armcpu_psci_wake_ops ops = sim_ops(s);
    for (uint32_t c = 0; c < 8u; ++c) {
        if (c == self) continue;
        if (fixed) (void)armcpu_psci_debug_wake(s->cores, 8u, self, ARMCPU_PSCI_DEBUG_WAKE_LIMIT_US, ARMCPU_PSCI_DEBUG_REKICK_US, &ops);
        sim_kick(s, c);
    }
    const uint64_t start = s->now;
    for (;;) {
        const uint32_t pending = armcpu_psci_down_mask(s->cores, 8u, self);
        if (pending == 0u) return 0u;
        if (sim_now(s) - start >= 12500u) return armcpu_psci_down_mask(s->cores, 8u, self);
    }
}

static void test_rendezvous_with_parked_cores(void)
{
    struct sim s;
    // The 2026-12-13 reset: CPU 3..7 parked in power-down (mode 4, panel off) and slower to come back than the ack window;
    // "Debugger synch pending on cpu 3..7" without the wake, every core answers with it.
    sim_init(&s, 0xf8u, 15000u);
    CHECK(xnu_rendezvous(&s, 1u, 0) == 0xf8u);
    sim_init(&s, 0xf8u, 15000u);
    CHECK(xnu_rendezvous(&s, 1u, 1) == 0u);
    // Only the first signal of the rendezvous waits; the remaining ones find nothing powered down.
    for (uint32_t c = 3u; c < 8u; ++c) CHECK(s.cores[c].dbg_wakes == 1u);
    // A wake that is lost once is still made up inside the wait.
    sim_init(&s, 0xf8u, 4000u);
    s.lost[5] = 1u;
    CHECK(xnu_rendezvous(&s, 0u, 1) == 0u);
    // Cores in WFI were never a problem and are never kicked by the wake.
    sim_init(&s, 0u, 15000u);
    CHECK(xnu_rendezvous(&s, 0u, 0) == 0u);
    // Hardware spindump on SM8550 saw parked big-core wakes approach/exceed 20 ms (most_us=19763, to=289);
    // the configured limit must accommodate >20 ms tail wakeups with zero timeouts.
    CHECK(ARMCPU_PSCI_DEBUG_WAKE_LIMIT_US >= 50000u);
    sim_init(&s, 0xf8u, 25000u);
    CHECK(xnu_rendezvous(&s, 1u, 1) == 0u);
    for (uint32_t c = 3u; c < 8u; ++c) CHECK(s.cores[c].dbg_wakes == 1u && s.cores[c].dbg_timeouts == 0u);
}

static void test_16cpu_slots(void)
{
    struct armcpu_psci_core c;
    memset(&c, 0, sizeof c);

    // High cores (8..15) use their own bits in parked_mask, not aliased onto 0..7.
    const uint32_t high_mask = 0x0f00u; // CPUs 8..11 (e.g. 12-core third cluster)
    for (uint32_t cpu = 0; cpu < ARMCPU_PSCI_MAX_SLOTS; ++cpu) {
        const int expect = (cpu >= 8u && cpu <= 11u) ? 1 : 0;
        CHECK(armcpu_psci_should_enter_ex(&c, ARMCPU_PSCI_MODE_PARKED, cpu, cpu != 0u, 1, 0, 1, 0, high_mask) == expect);
    }
    CHECK(armcpu_psci_should_enter_ex(&c, ARMCPU_PSCI_MODE_PARKED, 16u, 1, 1, 0, 1, 0, 0xffffu) == 0);

    struct sim s;
    sim_init(&s, 0x8f00u, 5000u); // CPUs 8..11 and 15 down
    CHECK(armcpu_psci_down_mask(s.cores, ARMCPU_PSCI_MAX_SLOTS, 0u) == 0x8f00u);
    CHECK(armcpu_psci_down_mask(s.cores, ARMCPU_PSCI_MAX_SLOTS, 15u) == 0x0f00u);

    struct armcpu_psci_wake_ops ops = sim_ops(&s);
    CHECK(armcpu_psci_debug_wake(s.cores, ARMCPU_PSCI_MAX_SLOTS, 0u, 20000u, 2000u, &ops) == 0u);
    for (uint32_t cpu = 0; cpu < ARMCPU_PSCI_MAX_SLOTS; ++cpu) {
        const int was_down = ((0x8f00u & (1u << cpu)) != 0u);
        CHECK(s.cores[cpu].in_flight == 0u);
        CHECK(s.cores[cpu].dbg_wakes == (was_down ? 1u : 0u));
        CHECK(s.cores[cpu].dbg_timeouts == 0u);
        CHECK(s.kicks[cpu] == (was_down ? 3u : 0u));
    }
}

int main(void)
{
    test_gates_and_modes();
    test_parked_mode();
    test_residency_predictor();
    test_accounting_and_auto_disarm();
    test_debugger_sync_gate();
    test_down_mask();
    test_debug_wake();
    test_rendezvous_with_parked_cores();
    test_16cpu_slots();
    printf("armcpu_psci_idle_host: %u checks PASS\n", g_checks);
    return 0;
}
