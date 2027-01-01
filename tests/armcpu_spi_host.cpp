// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests of the shared interrupt paths of ArmCpu.cpp: set-up of the distributor, attach, share, mask, dispatch, storm protection,
// routing and platform sleep. tools/check-spi-host.py takes the functions from ArmCpu.cpp; this file has a distributor and a CPU
// interface for them to run on. The model keeps its own table of the registers and refuses an access to anything else, to a line the
// distributor does not implement, and of a wrong width. The kernel, the redistributors, PSCI and real timing are not part of it.
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <set>
#include <vector>
#include "../ArmCpuSleep.h"
#include "../ArmCpuPsciIdle.h"

static unsigned checks;
#define CHECK(x) do {if (!(x)) {fprintf(stderr, "%s:%d: %s (GICD_TYPER %08x)\n", __FILE__, __LINE__, #x, sim.typer); abort();} ++checks;} while (0)

// ---- The distributor ----
enum File {Ctlr, Typer, Group, Enable, Disable, Pend, Unpend, Priority, Config, Router, Files};
struct Registers {unsigned normal, extended, lines, bytes;};   // offsets of the two ranges, interrupts per register, register size
static const Registers kRegisters[Files] = {
    {0x0000, 0, 0, 4}, {0x0004, 0, 0, 4},
    {0x0080, 0x1000, 32, 4}, {0x0100, 0x1200, 32, 4}, {0x0180, 0x1400, 32, 4}, {0x0200, 0x1600, 32, 4}, {0x0280, 0x1800, 32, 4},
    {0x0400, 0x2000, 1, 1}, {0x0c00, 0x3000, 16, 4}, {0x6000, 0x8000, 1, 8},
};
struct Access {
    char what;        // r, w, or b for a data barrier
    File file;
    uint32_t intid;   // the first interrupt of the register
    uint64_t value;
    bool operator==(const Access &o) const {return what == o.what && file == o.file && intid == o.intid && value == o.value;}
};
struct Line {
    uint64_t router;
    uint8_t priority, group, edge, enabled, latched, active, asserted, zero;
    bool pending() const {return latched || (asserted && !edge);}
};
static struct {
    uint32_t typer, ctlr;
    Line line[5120];
    std::set<uint32_t> raised;        // the lines that signalled; no other can be pending
    uint64_t here;                    // affinity of the core that runs
    std::vector<uint32_t> forced;     // INTIDs the CPU interface returns before any from the distributor
    std::vector<uint32_t> ended;
    uint64_t now, deadline;
    bool timer, interface;
    void (*wait)(unsigned round);
    unsigned round;
    std::vector<Access> log;
} sim;

static const uintptr_t kDist = 0x17000000;
static const uint64_t kBoot = 0x000;

// A device signals: an edge is latched, a level line stays asserted until the handler, or the board's should_wake, clears it.
static void raise(uint32_t intid)
{
    (sim.line[intid].edge ? sim.line[intid].latched : sim.line[intid].asserted) = 1;
    sim.raised.insert(intid);
}

static bool implemented(uint32_t intid)
{
    if (intid >= 32 && intid <= 1019) return intid <= 32 * (sim.typer & 31) + 31;
    if (intid >= 4096 && intid <= 5119) return (sim.typer & 0x100) && intid <= 32 * (sim.typer >> 27) + 4127;
    return false;
}

static File decode(uintptr_t base, unsigned offset, unsigned bytes, uint32_t *intid)
{
    CHECK(base == kDist && offset % bytes == 0);
    *intid = 0;
    if (offset < 8) {CHECK(bytes == 4); return offset ? Typer : Ctlr;}
    for (int f = Group; f < Files; ++f) {
        const Registers &r = kRegisters[f];
        for (int extended = 0; extended < 2; ++extended) {
            const unsigned start = extended ? r.extended : r.normal, size = 1024 / r.lines * r.bytes;
            if (offset < start || offset >= start + size) continue;
            CHECK(bytes == r.bytes || (f == Priority && bytes == 4));
            *intid = (extended ? 4096u : 0u) + (offset - start) / r.bytes * r.lines;
            CHECK(implemented(*intid));
            return static_cast<File>(f);
        }
    }
    fprintf(stderr, "no register at %#x\n", offset);
    CHECK(!"a register of the driver");
    return Files;
}

static uint64_t access(char what, uintptr_t base, unsigned offset, unsigned bytes, uint64_t value)
{
    uint32_t first;
    const File f = decode(base, offset, bytes, &first);
    uint64_t result = 0;
    if (f == Ctlr) {if (what == 'w') sim.ctlr = static_cast<uint32_t>(value); else result = sim.ctlr;}
    if (f == Typer) {CHECK(what == 'r'); result = sim.typer;}
    const unsigned lines = f <= Typer ? 0 : f == Priority ? bytes : kRegisters[f].lines;
    for (unsigned i = 0; i < lines; ++i) {
        Line &l = sim.line[first + i];
        const bool bit = value >> i & 1;
        uint64_t old = 0;
        switch (f) {
        case Group:    old = uint64_t(l.group) << i;            if (what == 'w') l.group = bit;                    break;
        case Enable:   old = uint64_t(l.enabled) << i;          if (what == 'w' && bit) l.enabled = 1;             break;
        case Disable:  old = uint64_t(l.enabled) << i;          if (what == 'w' && bit) l.enabled = 0;             break;
        case Pend:     old = uint64_t(l.pending()) << i;        if (what == 'w' && bit) {l.latched = 1; sim.raised.insert(first + i);} break;
        case Unpend:   old = uint64_t(l.pending()) << i;        if (what == 'w' && bit) l.latched = 0;             break;
        case Priority: old = uint64_t(l.priority) << 8 * i;     if (what == 'w') l.priority = value >> 8 * i;      break;
        case Config:   old = uint64_t(l.edge) << (2 * i + 1);   if (what == 'w') l.edge = value >> (2 * i + 1) & 1; break;
        case Router:   old = l.router;                          if (what == 'w') l.router = value;                 break;
        default: break;
        }
        result |= old;
    }
    sim.log.push_back({what, f, first, what == 'r' ? result : value});
    return result;
}

static uint8_t read8(uintptr_t base, unsigned offset) {return static_cast<uint8_t>(access('r', base, offset, 1, 0));}
static uint32_t read32(uintptr_t base, unsigned offset) {return static_cast<uint32_t>(access('r', base, offset, 4, 0));}
static uint64_t read64(uintptr_t base, unsigned offset) {return access('r', base, offset, 8, 0);}
static void write8(uintptr_t base, unsigned offset, uint8_t value) {access('w', base, offset, 1, value);}
static void write32(uintptr_t base, unsigned offset, uint32_t value) {access('w', base, offset, 4, value);}
static void write64(uintptr_t base, unsigned offset, uint64_t value) {access('w', base, offset, 8, value);}
static void simBarrier() {sim.log.push_back({'b', Ctlr, 0, 0});}
static bool waitClear(uintptr_t base, unsigned offset, uint32_t mask) {return (read32(base, offset) & mask) == 0;}

// ---- The CPU interface, the virtual timer and the waiting core ----
static uint64_t counter() {return ++sim.now;}

static uint32_t highest()
{
    if (!sim.forced.empty()) return sim.forced.front();
    if (sim.timer && sim.now >= sim.deadline) return 27;
    uint32_t best = 1023;
    for (uint32_t i : sim.raised) {
        const Line &l = sim.line[i];
        if (!l.enabled || !l.group || l.active || !l.pending() || l.router != sim.here) continue;
        if (best == 1023 || l.priority < sim.line[best].priority) best = i;
    }
    return best;
}

static uint64_t simMrs(const char *reg)
{
    const uint32_t intid = highest();
    if (!strcmp(reg, "icc_hppir1_el1")) return intid;
    CHECK(!strcmp(reg, "icc_iar1_el1"));
    if (!sim.forced.empty()) {
        sim.forced.erase(sim.forced.begin());
    } else if (intid >= 32 && intid != 1023) {
        sim.line[intid].active = 1;
        sim.line[intid].latched = 0;
    }
    return intid;
}

static void simMsr(const char *reg, uint64_t value)
{
    if (!strcmp(reg, "icc_eoir1_el1")) {
        sim.ended.push_back(static_cast<uint32_t>(value));
        if (value >= 32 && value < 5120) sim.line[value].active = 0;
    }
    else if (!strcmp(reg, "icc_igrpen1_el1")) sim.interface = value & 1;
    else if (!strcmp(reg, "cntv_cval_el0")) sim.deadline = value;
    else if (!strcmp(reg, "cntv_ctl_el0")) sim.timer = value == 1;
    else CHECK(!"a system register of the driver");
}

static void simWait()
{
    CHECK(sim.interface && sim.wait != nullptr && sim.round < 2 * ARMCPU_SLEEP_STORM_LIMIT);
    sim.wait(sim.round++);
}

// ---- What the functions use of the kernel and of the rest of ArmCpu.cpp ----
#define ARMCPU_SMP_SLOTS 16
#define ARMCPU_SMP_SLOT_MASK (ARMCPU_SMP_SLOTS - 1U)
typedef int IOReturn;
enum {kIOReturnSuccess, kIOReturnNotReady, kIOReturnBadArgument, kIOReturnExclusiveAccess, kIOReturnNoResources, kIOReturnTimeout, kIOReturnNotFound};
enum {CLUSTER_TYPE_E, CLUSTER_TYPE_P};
struct IOLock {int held;};
static IOLock theLock;
static IOLock *IOLockAlloc() {return &theLock;}
static void IOLockFree(IOLock *) {}
static void IOLockLock(IOLock *l) {CHECK(l->held == 0); l->held = 1;}
static void IOLockUnlock(IOLock *l) {CHECK(l->held == 1); l->held = 0;}
[[noreturn]] static void panic(const char *format, ...) {fprintf(stderr, "panic: %s\n", format); abort();}
struct ml_topology_cpu {uint32_t phys_id;};
struct ml_topology_info_t {unsigned num_cpus; ml_topology_cpu *cpus;};
static ml_topology_cpu theCpus[] = {{0x000}, {0x100}, {0x200}, {0x300}};
static const ml_topology_info_t theTopology = {4, theCpus};
static const ml_topology_info_t *ml_get_topology_info() {return &theTopology;}
static int ml_get_cpu_number(uint32_t phys) {return static_cast<int>(phys >> 8);}

struct ArmCpuCoreStats {uint32_t wakeOpen, deviceInterrupts;};
static ArmCpuCoreStats gCore[ARMCPU_SMP_SLOTS];
static void wokenBy(ArmCpuCoreStats &, unsigned) {}
static void timerTaken(ArmCpuCoreStats &, bool) {}
static void ipiTaken(ArmCpuCoreStats &, bool) {}
static unsigned timerCalls, ipiCalls;
static void rtclock_intr(unsigned) {++timerCalls;}
static volatile uint32_t armcpu_irq_phase, armcpu_irq_id, armcpu_irq_drain_most, armcpu_gic_ready = 1;
static volatile uint64_t armcpu_irq_long_drains, armcpu_timer_interrupts, armcpu_ipi_interrupts;
static volatile uint32_t armcpu_core_timer[ARMCPU_SMP_SLOTS], armcpu_core_sgi[ARMCPU_SMP_SLOTS];
static uintptr_t gDist = kDist;
static bool gSpiIpi = true;
static uint64_t gCounterHz = 19200000;

static volatile struct armcpu_sleep_stats armcpu_sleep_stats;
static volatile uint32_t armcpu_sleep_deep[ARMCPU_SLEEP_DEEP_SLOTS];
static const struct armcpu_sleep_board *volatile gSleepBoard;
static uint32_t gSleepWakeAfterS, gSleepPsciState;
static uint64_t gSleepResetEntry = 0x80000000;
static bool gSleepHvc;
static int (*volatile gSleepTickSuspend)(void);
static void (*volatile gSleepTickResume)(void);
static const uint32_t kVirtualTimerPpi = 27;
static char LowResetVectorBase[1], ResetHandlerData[1], const_boot_args[1];
static void cleanToMemory(const void *, size_t) {}
struct PowerLoss {};
static int64_t psciCall(bool, uint64_t function, uint64_t, uint64_t, uint64_t)
{
    CHECK(function == ARMCPU_PSCI_FN_CPU_SUSPEND);
    throw PowerLoss();
}

class ArmCpu {
public:
    uintptr_t dist = kDist;
    uint32_t logicalId = 0;
    void (*ipi_handler)() = [] {++ipiCalls;};
    bool initDistributor(void);
    void interrupt(void);
    void sleepDeepFinish(void);
    void restoreGicAfterPowerdown(uint64_t *) {}
};

#include "armcpu_spi_functions.inc"

// ---- The tests ----
static ArmCpu cpu;
static std::vector<uint32_t> shared;     // every shared interrupt of the distributor under test
static std::vector<uint32_t> device;     // some of them for devices: the ends of the ranges and of their registers among them

// A distributor as reset leaves it, brought up by the driver, and no handler registered.
static void fresh()
{
    const uint32_t typer = sim.typer;
    sim = {};
    sim.typer = typer;
    sim.here = kBoot;
    CHECK(cpu.initDistributor());
    sim.ctlr |= 2;
    sim.log.clear();
    memset(static_cast<void *>(gSpi), 0, sizeof gSpi);
    memset(static_cast<void *>(gSpiRoutes), 0, sizeof gSpiRoutes);
    gSpiUsed = 0;
    gSpiCpuArg = -1;
    gSmpSpiReady = gSpiParkedToBoot = gSpiRrCursor = gSpiSleepPendingRestore = gExpectedOnlineMask = gSpiNormalTargetMask = 0;
    gCoreOnlineMask = 1;
    gBootAffinity = kBoot;
    armcpu_spi_unhandled = armcpu_spi_storm_count = armcpu_spi_storm_id = armcpu_spi_unhandled_id = 0;
    cpu.logicalId = 0;
}

struct Device {
    uint32_t intid;
    unsigned calls;
    bool stuck;
};
static std::vector<uint32_t> order;   // INTIDs in the order their handlers ran
static void handler(void *context)
{
    Device &d = *static_cast<Device *>(context);
    ++d.calls;
    order.push_back(d.intid);
    if (!d.stuck) sim.line[d.intid].asserted = 0;
}
static void second(void *context) {++*static_cast<unsigned *>(context);}

static void take() {order.clear(); sim.ended.clear(); cpu.interrupt();}

// Set-up turns off what the firmware left on, and touches no other register of a line.
static void initialise()
{
    sim.ctlr = 0x03;
    for (uint32_t i : shared) sim.line[i] = {0x42, 0x10, 0, 0, 1, 0, 0, 0, 0};
    sim.log.clear();
    CHECK(cpu.initDistributor());
    CHECK(sim.ctlr == 0x10);
    for (const Line &l : sim.line) CHECK(!l.enabled);
    std::vector<Access> expected = {{'r', Ctlr, 0, 0x03}, {'w', Ctlr, 0, 0x00}, {'r', Ctlr, 0, 0x00}, {'w', Ctlr, 0, 0x10},
                                    {'r', Ctlr, 0, 0x10}, {'r', Typer, 0, sim.typer}};
    for (uint32_t i : shared) if (i % 32 == 0) expected.push_back({'w', Disable, i, 0xffffffff});
    CHECK(sim.log == expected);
}

// Every shared interrupt: the registers attach uses, in order, and that no other line changes; then mask, dispatch and the count.
static void attachEach()
{
    fresh();
    gSpiIpi = false;   // 1004 to 1019 are ordinary lines then
    for (uint32_t i : shared) {
        const bool edge = i % 3 == 0;
        static Line before[5120];
        memcpy(before, sim.line, sizeof before);
        memset(static_cast<void *>(gSpi), 0, sizeof gSpi);
        memset(static_cast<void *>(gSpiRoutes), 0, sizeof gSpiRoutes);
        gSpiUsed = 0;
        sim.raised.clear();
        Device d = {i, 0, false};
        uint32_t readback = 0;
        uint64_t router = ~0ull;
        const uint32_t bit = 1u << i % 32, config = 2u << i % 16 * 2, group = i / 32 * 32;
        const uint64_t groups = access('r', kDist, (i < 1024 ? 0x80 + i / 32 * 4 : 0x1000 + (i - 4096) / 32 * 4), 4, 0);
        const uint64_t configs = access('r', kDist, (i < 1024 ? 0xc00 + i / 16 * 4 : 0x3000 + (i - 4096) / 16 * 4), 4, 0);
        sim.log.clear();
        CHECK(armcpu_spi_attach(i, edge, handler, &d, &readback, &router) == kIOReturnSuccess);
        const std::vector<Access> expected = {
            {'r', Typer, 0, sim.typer}, {'w', Disable, group, bit}, {'r', Ctlr, 0, sim.ctlr},
            {'r', Group, group, groups}, {'w', Group, group, groups | bit}, {'w', Priority, i, 0xa0},
            {'r', Config, i / 16 * 16, configs}, {'w', Config, i / 16 * 16, edge ? configs | config : configs & ~uint64_t(config)},
            {'w', Router, i, kBoot}, {'b', Ctlr, 0, 0}, {'w', Enable, group, bit},   // the handler visible before the line is on
            {'r', Group, group, groups | bit}, {'r', Enable, group, bit},
            {'r', Config, i / 16 * 16, edge ? configs | config : configs & ~uint64_t(config)}, {'r', Priority, i, 0xa0}, {'r', Router, i, kBoot}};
        CHECK(sim.log == expected);
        CHECK(readback == (0xa000u | (edge ? 4u : 0u) | 3u) && router == kBoot);
        before[i] = {kBoot, 0xa0, 1, edge, 1, 0, 0, 0, 0};
        CHECK(!memcmp(before, sim.line, sizeof before));

        sim.log.clear();
        CHECK(armcpu_spi_mask(i, true) == kIOReturnSuccess);
        CHECK(sim.log == (std::vector<Access>{{'w', Disable, group, bit}, {'b', Ctlr, 0, 0}}));
        raise(i);
        take();
        CHECK(d.calls == 0 && sim.ended.empty());
        sim.log.clear();
        CHECK(armcpu_spi_mask(i, false) == kIOReturnSuccess);
        CHECK(sim.log == (std::vector<Access>{{'w', Enable, group, bit}, {'b', Ctlr, 0, 0}}));
        take();
        CHECK(d.calls == 1 && armcpu_spi_count(i) == 1 && sim.ended == std::vector<uint32_t>{i});
        CHECK(!sim.line[i].active && !sim.line[i].pending());
        CHECK(armcpu_spi_mask(i, true) == kIOReturnSuccess);
    }
    CHECK(armcpu_spi_unhandled == 0 && armcpu_spi_storm_count == 0);
    gSpiIpi = true;
}

// Numbers that are no shared interrupt of this distributor change no register.
static void refuseOthers()
{
    fresh();
    Device d = {};
    for (uint32_t i = 0; i < 8200; ++i) {
        if (implemented(i)) continue;
        CHECK(armcpu_spi_attach(i, false, handler, &d, nullptr, nullptr) == kIOReturnBadArgument);
        CHECK(armcpu_spi_share(i, handler, &d) == kIOReturnBadArgument);
        CHECK(armcpu_spi_mask(i, false) != kIOReturnSuccess && armcpu_spi_count(i) == 0);
    }
    CHECK(armcpu_spi_attach(UINT32_MAX, false, handler, &d, nullptr, nullptr) == kIOReturnBadArgument);
    for (const Access &a : sim.log) CHECK(a.what == 'r' && a.file == Typer);
    CHECK(gSpiUsed == 0 && theLock.held == 0);
    for (uint32_t i : device) CHECK(armcpu_spi_mask(i, false) == kIOReturnNotFound);   // a shared interrupt without a handler
}

// All slots in use by different interrupts, pending at once: every handler runs once, for its own interrupt.
static void fillSlots()
{
    fresh();
    static Device d[ARMCPU_SPI_SLOTS + 1];
    const size_t step = shared.size() / (ARMCPU_SPI_SLOTS + 1);
    for (unsigned n = 0; n <= ARMCPU_SPI_SLOTS; ++n) {
        d[n] = {shared[n * step], 0, false};
        CHECK(armcpu_spi_attach(d[n].intid, false, handler, &d[n], nullptr, nullptr) ==
              (n < ARMCPU_SPI_SLOTS ? kIOReturnSuccess : kIOReturnNoResources));
    }
    for (Device &x : d) raise(x.intid);
    take();
    for (unsigned n = 0; n < ARMCPU_SPI_SLOTS; ++n) CHECK(d[n].calls == 1 && order[n] == d[n].intid && armcpu_spi_count(d[n].intid) == 1);
    CHECK(d[ARMCPU_SPI_SLOTS].calls == 0 && order.size() == ARMCPU_SPI_SLOTS);
}

// Level handlers of one interrupt run in the order they were registered, from the first and the last slots alike.
static void share()
{
    for (uint32_t i : device) {
        fresh();
        static Device d;
        d = {i, 0, false};
        unsigned calls[ARMCPU_SPI_SLOTS] = {};
        CHECK(armcpu_spi_share(i, handler, &d) == kIOReturnSuccess);
        CHECK(armcpu_spi_attach(i, false, handler, &d, nullptr, nullptr) == kIOReturnExclusiveAccess);
        const size_t accesses = sim.log.size();
        for (unsigned n = 1; n < ARMCPU_SPI_SLOTS; ++n) CHECK(armcpu_spi_share(i, second, &calls[n]) == kIOReturnSuccess);
        CHECK(armcpu_spi_share(i, second, &calls[1]) == kIOReturnSuccess && gSpiUsed == ARMCPU_SPI_SLOTS);   // the same one again
        CHECK(armcpu_spi_share(i, second, &calls[0]) == kIOReturnNoResources);
        for (size_t a = accesses; a < sim.log.size(); ++a) CHECK(sim.log[a].what == 'r' && sim.log[a].file == Config);
        raise(i);
        take();
        CHECK(d.calls == 1 && calls[0] == 0);
        for (unsigned n = 1; n < ARMCPU_SPI_SLOTS; ++n) CHECK(calls[n] == 1);

        fresh();
        CHECK(armcpu_spi_attach(i, true, handler, &d, nullptr, nullptr) == kIOReturnSuccess);
        CHECK(armcpu_spi_share(i, second, &calls[0]) == kIOReturnBadArgument);   // an edge line cannot be shared
    }
}

// A line without a handler is turned off, and so is one that never goes quiet; both leave the other lines on.
static void unhandledAndStorm()
{
    for (uint32_t i : device) {
        fresh();
        Device stuck = {i, 0, true}, other = {i == device[0] ? device[1] : device[0], 0, false};
        CHECK(armcpu_spi_attach(other.intid, false, handler, &other, nullptr, nullptr) == kIOReturnSuccess);
        sim.line[i] = {kBoot, 0xa0, 1, 0, 1, 0, 0, 0, 0};
        raise(i);
        sim.log.clear();
        take();
        CHECK(sim.log == (std::vector<Access>{{'w', Disable, i / 32 * 32, 1u << i % 32}}));
        CHECK(armcpu_spi_unhandled == 1 && armcpu_spi_unhandled_id == i && sim.ended == std::vector<uint32_t>{i});
        CHECK(!sim.line[i].enabled && !sim.line[i].active && sim.line[other.intid].enabled);

        CHECK(armcpu_spi_attach(i, false, handler, &stuck, nullptr, nullptr) == kIOReturnSuccess);
        sim.log.clear();
        take();
        CHECK(sim.log == (std::vector<Access>{{'w', Disable, i / 32 * 32, 1u << i % 32}, {'b', Ctlr, 0, 0}}));
        CHECK(armcpu_spi_storm_count == 1 && armcpu_spi_storm_id == i && stuck.calls == 16383);
        CHECK(!sim.line[i].enabled && !sim.line[i].active && sim.line[other.intid].enabled && sim.ended.size() == 16384);
        raise(other.intid);
        take();
        CHECK(other.calls == 1 && armcpu_spi_storm_count == 1);
    }
}

// The timer, the kernel's IPIs, and the numbers that end a drain: they are neither dispatched nor ended.
static void privateAndSpecial()
{
    fresh();
    timerCalls = ipiCalls = 0;
    sim.forced = {27, 0};
    take();
    CHECK(timerCalls == 1 && ipiCalls == 1 && (sim.ended == std::vector<uint32_t>{27, 0}));
    for (uint32_t i : {1020u, 1021u, 1022u, 1023u, 1024u, 1056u, 4095u, 5120u, 8192u, 0xffffffu}) {
        sim.forced = {i, 27};
        take();
        CHECK(sim.ended.empty() && sim.forced.size() == 1 && armcpu_irq_id == i);
    }
    CHECK(timerCalls == 1 && armcpu_spi_unhandled == 0 && sim.log.empty());
    sim.forced.clear();
    if (!implemented(1004 + 3)) return;
    sim.ctlr = 0x12;
    configureBootSpiIpis(kDist);
    for (uint32_t core = 0; core < 4; ++core) {
        const Line &l = sim.line[1004 + core];
        CHECK(l.enabled && l.group && l.edge && l.priority == 0x80 && l.router == core << 8);
        spiIpiSend(kDist, core);
        sim.here = core << 8;
        cpu.logicalId = core;
        take();
        CHECK(ipiCalls == core + 2 && sim.ended == std::vector<uint32_t>{1004 + core});
    }
}

// Cores 1 to 3 are P cores: the last one is spared and the lines alternate between the others. Parking and sleep take every line to the
// boot core and back.
static void startCores()
{
    for (uint32_t c = 0; c < 4; ++c) {
        gCoreAffinity[c] = c << 8;
        gCoreClusterType[c] = c ? CLUSTER_TYPE_P : CLUSTER_TYPE_E;
    }
    gCoreOnlineMask = 0xf;
    retargetSpisAfterSmp();
}
static void route()
{
    fresh();
    std::vector<Device> d;
    for (uint32_t i : device) d.push_back({i, 0, false});
    for (Device &x : d) CHECK(armcpu_spi_share(x.intid, handler, &x) == kIOReturnSuccess);
    unsigned also = 0;
    CHECK(armcpu_spi_share(d[0].intid, second, &also) == kIOReturnSuccess);
    for (Device &x : d) CHECK(sim.line[x.intid].router == kBoot);
    startCores();
    const auto spread = [&] {for (size_t n = 0; n < d.size(); ++n) CHECK(sim.line[d[n].intid].router == (n % 2 + 1) << 8);};
    const auto parked = [&] {for (Device &x : d) CHECK(sim.line[x.intid].router == kBoot);};
    spread();
    for (size_t n = 0; n < d.size(); ++n) {
        raise(d[n].intid);
        sim.here = kBoot;
        cpu.logicalId = 0;
        take();
        CHECK(d[n].calls == 0);
        cpu.logicalId = n % 2 + 1;
        sim.here = cpu.logicalId << 8;
        take();
        CHECK(d[n].calls == 1);
    }
    CHECK(armcpu_spi_park_to_boot(1) == 0);
    parked();
    CHECK(armcpu_spi_park_to_boot(0) == 0);
    spread();
    sim.log.clear();
    gCoreOnlineMask = 1;
    gSpiSleepPendingRestore = 1;
    for (Device &x : d) sim.line[x.intid].router = kBoot;
    restoreSpisAfterSleep();
    parked();                      // not before every core is back
    gCoreOnlineMask = 0xf;
    restoreSpisAfterSleep();
    spread();
    CHECK(sim.log.size() == d.size() + 1 && sim.log.back().what == 'b');
}

// Platform sleep with two wake sources among the devices.
static uint32_t sources[2], asked[2], answer[2];
static struct armcpu_sleep_board board;
static std::vector<Device> sleepers;
static int shouldWake(uint32_t intid)
{
    const unsigned n = intid == sources[0] ? 0 : 1;
    CHECK(intid == sources[n]);
    ++asked[n];
    if (answer[n] == 0) sim.line[intid].asserted = 0;
    return answer[n] == 1;      // 0 no and quiet, 1 yes, 2 no and the line stays up
}
// The board's restore leaves every line on; the wake puts back only what was on before.
static void allOn() {for (uint32_t i : shared) sim.line[i].enabled = 1;}
static void onlySources(uint32_t without = 0)
{
    for (uint32_t i : shared) CHECK(sim.line[i].enabled == ((i == sources[0] || i == sources[1]) && i != without));
}
static void prepareSleep(uint32_t a, uint32_t b)
{
    fresh();
    sleepers.clear();
    for (uint32_t i : device) sleepers.push_back({i, 0, false});
    for (Device &x : sleepers) CHECK(armcpu_spi_attach(x.intid, false, handler, &x, nullptr, nullptr) == kIOReturnSuccess);
    startCores();
    sources[0] = a;
    sources[1] = b;
    memset(asked, 0, sizeof asked);
    memset(answer, 0, sizeof answer);
    board = {};
    board.should_wake = shouldWake;
    board.restore = allOn;
    board.wake_spis = sources;
    board.wake_spi_count = 2;
    gSleepBoard = &board;
    gSleepWakeAfterS = 0;
    gSleepPsciState = 0;
    memset(const_cast<struct armcpu_sleep_stats *>(&armcpu_sleep_stats), 0, sizeof armcpu_sleep_stats);
}
static void awakeAgain(uint32_t intid, uint32_t reason)
{
    CHECK(armcpu_sleep_stats.last_intid == intid && armcpu_sleep_stats.last_reason == reason && armcpu_sleep_stats.phase == 5);
    for (uint32_t i : shared) {
        bool on = false;
        for (Device &x : sleepers) on = on || x.intid == i;
        CHECK(sim.line[i].enabled == on && !sim.line[i].active);
    }
    for (Device &x : sleepers) CHECK(sim.line[x.intid].router == kBoot);
}
static uint32_t bystander()
{
    for (uint32_t i : device) if (i != sources[0] && i != sources[1]) return i;
    abort();
}

static void sleepPair(uint32_t a, uint32_t b)
{
    // A device that is no wake source stays out, a source the board turns down does not wake, then it does and its driver gets it.
    prepareSleep(a, b);
    sim.wait = [](unsigned round) {
        onlySources();
        if (round == 0) raise(bystander());
        if (round == 1) raise(sources[0]);
        if (round == 2) {
            CHECK(asked[0] == 1);
            answer[0] = 1;
            raise(sources[0]);
        }
        CHECK(round < 3);
    };
    sleepBootWait();
    CHECK(asked[0] == 2 && asked[1] == 0 && armcpu_sleep_stats.spurious == 1);
    awakeAgain(a, ArmcpuWakeSource);
    take();
    for (Device &x : sleepers) CHECK(x.calls == (x.intid == a || x.intid == bystander()));

    // A source that never goes quiet is turned off for the rest of the sleep; the other one still wakes.
    prepareSleep(a, b);
    answer[0] = 2;
    answer[1] = 1;
    sim.wait = [](unsigned) {
        raise(sources[0]);
        if (armcpu_sleep_stats.masked == 0) return;
        onlySources(sources[0]);
        raise(sources[1]);
    };
    sleepBootWait();
    CHECK(asked[0] == ARMCPU_SLEEP_STORM_LIMIT && asked[1] == 1 && armcpu_sleep_stats.masked == 1);
    CHECK(sim.ended == std::vector<uint32_t>(ARMCPU_SLEEP_STORM_LIMIT, a));
    awakeAgain(b, ArmcpuWakeSource);

    // With that one alone nothing is left to wake the system.
    prepareSleep(a, a);
    answer[0] = 2;
    sim.wait = [](unsigned) {raise(sources[0]);};
    sleepBootWait();
    awakeAgain(a, ArmcpuWakeStorm);

    // The wake-after timer fires while a source is pending: the source wins. With none pending the timer is the reason.
    for (int pending = 0; pending < 2; ++pending) {
        prepareSleep(a, b);
        answer[0] = 1;
        gSleepWakeAfterS = 1;
        sim.wait = pending ? [](unsigned) {sim.now += gCounterHz; raise(sources[0]);}
                           : [](unsigned) {sim.now += gCounterHz; raise(bystander());};
        sleepBootWait();
        awakeAgain(pending ? a : 27, pending ? ArmcpuWakeSource : ArmcpuWakeTimer);
    }

    // The deep wait loses power: the source is found among the pending lines on the way back.
    prepareSleep(a, b);
    gSleepPsciState = 0x41000044;
    ArmcpuSleepDeepContext context = {};
    gSleepDeep = &context;
    bool lost = false;
    try {sleepBootWait();} catch (PowerLoss) {lost = true;}
    CHECK(lost && gSleepDeepPending == 1);
    onlySources();
    raise(bystander());
    raise(a);
    answer[0] = 1;
    cpu.sleepDeepFinish();
    CHECK(asked[0] == 1 && asked[1] == 0);
    awakeAgain(a, ArmcpuWakePowerdown);
    gSleepDeep = nullptr;
}

static void platformSleep()
{
    for (size_t n = 0; n < device.size(); ++n) sleepPair(device[n], device[(n + 1) % device.size()]);
    // No wake source and no timer: back at once, with nothing changed.
    prepareSleep(device[0], device[1]);
    board.wake_spi_count = 0;
    sim.log.clear();
    sleepBootWait();
    for (const Access &a : sim.log) CHECK(a.what == 'r');
    CHECK(armcpu_sleep_stats.unarmed == 1);
}

int main(void)
{
    // GICD_TYPER: bits 4:0 registers of 32 SPIs - 1, bit 8 extended SPIs, bits 31:27 registers of 32 extended SPIs - 1.
    for (uint32_t typer : {0x0000001fu, 0x037a040au, 0xffb3041eu, 0xf800011fu, 0xa37a050au, 0x0000011eu}) {
        sim = {};
        sim.typer = typer;
        shared.clear();
        device.clear();
        for (uint32_t i = 0; i < 5120; ++i) if (implemented(i)) shared.push_back(i);
        for (uint32_t i : {32u, 47u, 240u, 319u, 513u, 1003u, 4096u, 4127u, 4128u, 4292u, 4368u, 4425u, 4766u, 5119u}) {
            if (implemented(i)) device.push_back(i);
        }
        initialise();
        attachEach();
        refuseOthers();
        fillSlots();
        share();
        unhandledAndStorm();
        privateAndSpecial();
        route();
        platformSleep();
    }
    printf("checks %u\n", checks);
    return 0;
}
