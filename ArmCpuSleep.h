// SPDX-License-Identifier: BSD-2-Clause-Patent
// Platform sleep (suspend to idle) for boards without Apple's sleep hardware, the logic ArmCpu.cpp applies while the system sleeps:
// the boot core waits with interrupts masked for one of the board's wake sources, the other cores are off (PSCI CPU_OFF). While it
// waits only the wake sources stay enabled at the distributor; a pending interrupt is a wake when the board says so (should_wake) or
// when it is the wake-after timer. Interrupt numbers are GIC INTIDs (SPI n is INTID 32 + n). Host-tested by tests/armcpu_sleep_host.c.
#ifndef ARMCPU_SLEEP_H
#define ARMCPU_SLEEP_H
#include <stdint.h>
#include <string.h>

// GICD_ISENABLER<n> words: word 0 (SGIs and PPIs, banked per core) is left alone, words 1..31 cover INTIDs 32..1023.
#define ARMCPU_SLEEP_SPI_WORDS 32u
#define ARMCPU_SLEEP_NO_TIMER 0xffffffffu

#define ARMCPU_SLEEP_NEVER UINT64_MAX
#define ARMCPU_SLEEP_SPURIOUS 1023u
// A line the board turns down this many times in a row, each within a millisecond of the last, is a storm (armcpu_sleep_storm).
#define ARMCPU_SLEEP_STORM_LIMIT 1000u

// What a board gives ArmCpu (armcpu_sleep_register): prepare and restore run on the boot core with interrupts masked, before and after
// the wait; should_wake is asked about a pending wake source and may clear that source's own status when it answers 0. tick, when set,
// runs every tick_s seconds while the system sleeps (the board's watchdog ping), and the wait goes on.
struct armcpu_sleep_board {
    void (*prepare)(void);
    int (*should_wake)(uint32_t intid);
    void (*restore)(void);
    const uint32_t *wake_spis;
    uint32_t wake_spi_count;
    void (*tick)(void);
    uint32_t tick_s;
};
#define ARMCPU_SLEEP_BOARD_SIZE 56u

// Storm: a line kept firing after the board turned it down, and masking it left nothing to wake the system, so it woke.
// Powerdown: the boot core's deep wait (platform-sleep-psci) lost power and came back through the reset vector; the wake source is
// read from the distributor's pending bits afterwards.
// Pending: the board reported a wake event its driver had already taken before interrupts were masked (armcpu_sleep_register_pending), so
// the core did not wait.
enum armcpu_wake_reason {ArmcpuWakeNone, ArmcpuWakeSource, ArmcpuWakeTimer, ArmcpuWakeStorm, ArmcpuWakePowerdown, ArmcpuWakePending};

// phase: 1 in the hook, 2 the other cores off, 3 waiting, 4 woken, 5 restored (the last one reached shows where a hang stopped).
// masked: storming lines turned off for the rest of a sleep; ticks: board ticks; unarmed: sleeps that returned at once, nothing armed.
struct armcpu_sleep_stats {
    uint32_t phase, entries, spurious, last_intid, last_reason, cpu_off_failures;
    uint64_t asleep_ticks;
    uint32_t masked, ticks, unarmed;
};
#define ARMCPU_SLEEP_STATS_SIZE 48u

// The distributor enables to keep while asleep: those of the wake sources that were enabled before.
static inline void armcpu_sleep_keep(const uint32_t saved[ARMCPU_SLEEP_SPI_WORDS], const uint32_t *wake_spis, uint32_t count,
                                     uint32_t keep[ARMCPU_SLEEP_SPI_WORDS])
{
    memset(keep, 0, ARMCPU_SLEEP_SPI_WORDS * sizeof *keep);
    for (uint32_t i = 0; i < count; ++i) {
        const uint32_t intid = wake_spis[i];
        if (intid < 32 || intid > 1019) continue;
        const uint32_t bit = 1u << (intid % 32);
        keep[intid / 32] |= saved[intid / 32] & bit;
    }
}

// What a pending interrupt means for the wait: the board's yes first, then the wake-after timer, else keep waiting.
static inline enum armcpu_wake_reason armcpu_sleep_decide(uint32_t intid, int board_says_wake, uint32_t timer_intid)
{
    if (board_says_wake) return ArmcpuWakeSource;
    if (timer_intid != ARMCPU_SLEEP_NO_TIMER && intid == timer_intid) return ArmcpuWakeTimer;
    return ArmcpuWakeNone;
}

// Whether a wake source stays enabled while asleep (word 0 is never kept). With none and no wake-after timer nothing could end the
// wait, so the hook returns at once.
static inline int armcpu_sleep_armed(const uint32_t keep[ARMCPU_SLEEP_SPI_WORDS])
{
    for (uint32_t w = 1; w < ARMCPU_SLEEP_SPI_WORDS; ++w)
        if (keep[w]) return 1;
    return 0;
}

// The counter value `seconds` after start, for CNTV_CVAL (a 64-bit absolute deadline: an hour at 19.2 MHz is past CNTV_TVAL's 31 bits).
static inline uint64_t armcpu_sleep_deadline(uint64_t start, uint32_t seconds, uint64_t hz)
{
    return seconds ? start + (uint64_t)seconds * hz : ARMCPU_SLEEP_NEVER;
}

static inline uint64_t armcpu_sleep_next(uint64_t wake_at, uint64_t tick_at) {return wake_at < tick_at ? wake_at : tick_at;}

// What the virtual timer firing at now means: the wake-after deadline reached (it wins over a tick due at the same time), else a board
// tick due (the next one tick_ticks from now), else nothing (early, or spurious).
enum armcpu_timer_event {ArmcpuTimerNothing, ArmcpuTimerTick, ArmcpuTimerWake};
static inline enum armcpu_timer_event armcpu_sleep_timer(uint64_t now, uint64_t wake_at, uint64_t *tick_at, uint64_t tick_ticks)
{
    if (now >= wake_at) return ArmcpuTimerWake;
    if (*tick_at != ARMCPU_SLEEP_NEVER && now >= *tick_at) {
        *tick_at = now + tick_ticks;
        return ArmcpuTimerTick;
    }
    return ArmcpuTimerNothing;
}

// The lowest kept wake source pending at the distributor (GICD_ISPENDR words), 1023 if none. The timer's PPI outranks device SPIs, so
// when it fires the board is asked about these first: a real wake at the same moment as the timer wins.
static inline uint32_t armcpu_sleep_pending_source(const uint32_t pending[ARMCPU_SLEEP_SPI_WORDS],
                                                   const uint32_t keep[ARMCPU_SLEEP_SPI_WORDS])
{
    for (uint32_t w = 1; w < ARMCPU_SLEEP_SPI_WORDS; ++w) {
        const uint32_t both = pending[w] & keep[w];
        if (both) return w * 32 + (uint32_t)__builtin_ctz(both);
    }
    return ARMCPU_SLEEP_SPURIOUS;
}

// A turned-down line counted towards a storm: the same INTID as the last one, within window ticks of it. Returns 1 at the limit, and
// counts afresh after it.
struct armcpu_sleep_storm {uint32_t intid, count; uint64_t last;};
static inline int armcpu_sleep_storm(struct armcpu_sleep_storm *s, uint32_t intid, uint64_t now, uint64_t window)
{
    if (s->count == 0 || intid != s->intid || now - s->last > window) {
        s->intid = intid;
        s->count = 0;
    }
    s->last = now;
    if (++s->count < ARMCPU_SLEEP_STORM_LIMIT) return 0;
    s->count = 0;
    return 1;
}

// Deep platform sleep (boot-arg platform-sleep-psci=<power_state>, for example 0x41000044 for SM8550's cluster power collapse). The
// other cores are off (CPU_OFF), and the boot core's wait uses PSCI CPU_SUSPEND with that power_state and the kernel's reset vector
// instead of WFI, so the hypervisor and firmware may power down the cluster. A plain WFI under Gunyah only ever reaches the shallowest
// physical state. CPU_SUSPEND either returns inline (an interrupt was pending, or the firmware chose a shallower state) and the wait goes
// on as after WFI, or the core loses power and wakes through XNU's reset vector into start_cpu -> arm_init_cpu, the same wake path the
// sleep hook's return takes; ArmCpu::initCPU then finishes what the wait would have done after it. armcpu_sleep_deep[] slots:
enum armcpu_sleep_deep_slot {
    ArmcpuDeepState,        // the configured power_state (0: off)
    ArmcpuDeepAttempts,     // CPU_SUSPEND calls
    ArmcpuDeepPowerdowns,   // wakes through the reset vector
    ArmcpuDeepInline,       // returns inline
    ArmcpuDeepErrors,       // negative returns (then WFI for the rest of that sleep)
    ArmcpuDeepLastRc,       // the last inline return
    ArmcpuDeepTickRefused,  // sleeps kept on WFI because the board's tick could not be suspended
    ArmcpuDeepLastSource,   // the wake source found pending after the last power-down (1023: none, a timer)
    ArmcpuDeepSlotCount
};
#define ARMCPU_SLEEP_DEEP_SLOTS 8u

// The power_state this sleep's wait uses, 0 for WFI: none configured, no reset entry, or a board tick (the watchdog ping) that could not
// be suspended. After a power-down every timer wake is a full system wake, so a deep wait cannot carry a periodic tick.
static inline uint32_t armcpu_sleep_deep_state(uint32_t configured, uint64_t reset_entry, int board_tick, int tick_suspended)
{
    if (!configured || !reset_entry) return 0;
    if (board_tick && !tick_suspended) return 0;
    return configured;
}

// Whether power_state takes more than this core down. SM8550's states (kalama.dtsi idle-states) carry the core level in StateID bits 3:0
// (0x40000004) and the shared levels above them (0x41000044 L3 off, 0x4100c344 LLCC off). Linux enters the shared ones only in
// OS-initiated mode, chosen with PSCI_SET_SUSPEND_MODE when CPU_SUSPEND's PSCI_FEATURES answer has bit 0 (cpuidle-psci-domain.c
// psci_pd_try_set_osi_mode, psci.c psci_set_osi_mode); without it, it stays on the core state.
#define ARMCPU_PSCI_FN_FEATURES 0x8400000aULL
#define ARMCPU_PSCI_FN_SET_SUSPEND_MODE 0x8400000fULL
#define ARMCPU_PSCI_SUSPEND_MODE_PC 0u
#define ARMCPU_PSCI_SUSPEND_MODE_OSI 1u
#define ARMCPU_PSCI_FEATURE_OSI 1
static inline int armcpu_sleep_state_shared(uint32_t state) {return (state & 0x0ffffff0u) != 0;}
// The same state without its shared levels: power-down type (bit 30) and the core level.
static inline uint32_t armcpu_sleep_state_core(uint32_t state) {return state & 0x4000000fu;}

// After CPU_SUSPEND came back inline: 0 or more keeps the power_state for the next wait; an error (NOT_SUPPORTED, INVALID_PARAMETERS,
// DENIED ...) falls back to WFI for the rest of the sleep.
static inline uint32_t armcpu_sleep_deep_after_inline(uint32_t state, int64_t rc)
{
    return rc < 0 ? 0u : state;
}

#endif
