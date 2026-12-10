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

int main(void)
{
    test_gates_and_modes();
    test_parked_mode();
    test_residency_predictor();
    test_accounting_and_auto_disarm();
    printf("armcpu_psci_idle_host: %u checks PASS\n", g_checks);
    return 0;
}
