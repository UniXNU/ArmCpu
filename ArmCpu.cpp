// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <IOKit/IOCPU.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOLib.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSSymbol.h>
#include <kern/clock.h>
#include <libkern/libkern.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include "ArmCpuSleep.h"
#include "ArmCpuPsciIdle.h"

// Exact private entry from Darwin 23 arm/rtclock.h. Its full data header is
// not exported to IOKit; the IRQ path calls the real kernel implementation.
extern "C" void rtclock_intr (unsigned int);
// Kernel-internal entries used for secondary CPU startup (Darwin 23 osfmk).
extern "C" vm_offset_t ml_static_vtop (vm_offset_t);
extern "C" char LowResetVectorBase[], LowResetVectorEnd[], ResetHandlerData[], const_boot_args[];
extern "C" kern_return_t processor_start (processor_t);
extern "C" kern_return_t kernel_thread_start (void (*) (void *, wait_result_t), void *, thread_t *);
extern "C" void thread_deallocate (thread_t);
extern "C" thread_t current_thread (void);
extern "C" kern_return_t thread_terminate (thread_t);

#define ARMCPU_SMP_SLOTS 16
#define ARMCPU_SMP_SLOT_MASK (ARMCPU_SMP_SLOTS - 1U)
#define ARMCPU_SMP_ALL_MASK ((1U << ARMCPU_SMP_SLOTS) - 1U)

extern "C" {
volatile uint32_t armcpu_registered = 0;
volatile uint32_t armcpu_gic_ready = 0;
volatile uint64_t armcpu_timer_interrupts = 0;
volatile uint64_t armcpu_ipi_interrupts = 0;
volatile uint64_t armcpu_ipi_sent = 0;       // SGIs the kernel asked ArmCpu::signalCPU to send
volatile uint64_t armcpu_ipi_selftest_sent = 0;
// Boot core's own GIC registers read back once after enabling (own frame, the same one just written): 0 IGROUPR0, 1 ISENABLER0, 2 GICD_CTLR,
// 3 GICD_TYPER, 4 IGRPMODR0, 5 ICC_PMR_EL1, 6 ICC_IGRPEN1_EL1, 7 ICC_SRE_EL1.
volatile uint32_t armcpu_gic_boot[8];
volatile uint32_t armcpu_core_timer[ARMCPU_SMP_SLOTS], armcpu_core_sgi[ARMCPU_SMP_SLOTS];   // per logical core: architectural timer interrupts and SGI 0 taken
static bool gSpiIpi = false;                // boot-arg armcpu-spi-ipi=1: IPIs are software-pended SPIs 1004+core routed to that core (ICC_SGI1R_EL1 generates nothing on this board)
static bool gSelfIpi = false;               // boot-arg armcpu-self-ipi=1: every core sends itself SGI 0 from initCPU
volatile uint32_t armcpu_irq_phase = 0,armcpu_irq_id = 1023;
// IRQ drains (ArmCpu::interrupt takes interrupts until none is pending) that took more than 128, and the most one took. A burst
// of timer pops is normal under a hypervisor: a vCPU held off its core finds the next deadline rtclock_intr set already past
// when it signals end of interrupt, and the virtual timer fires again.
volatile uint64_t armcpu_irq_long_drains = 0;
volatile uint32_t armcpu_irq_drain_most = 0;
volatile uint32_t armcpu_quiesce_calls = 0,armcpu_halt_calls = 0;
// Secondary-CPU bring-up evidence (smp=1). Step values: 1 nub started, 2 registered, 3 start thread running,
// 4 PSCI CPU_ON issued, 5 entered initCPU on the new core, 6 GIC redistributor ready, 7 running.
volatile uint32_t armcpu_smp_requested = 0, armcpu_smp_running = 0, armcpu_smp_conduit = 0;
volatile uint32_t armcpu_smp_step[ARMCPU_SMP_SLOTS], armcpu_smp_mpidr[ARMCPU_SMP_SLOTS], armcpu_smp_seen_mpidr[ARMCPU_SMP_SLOTS], armcpu_smp_fail[ARMCPU_SMP_SLOTS], armcpu_boot_mpidr = 0;
// System registers seen on each secondary core at initCPU entry: CurrentEL, SCTLR_EL1, TCR_EL1, MAIR_EL1 (low words), MIDR_EL1.
volatile uint32_t armcpu_smp_sys[ARMCPU_SMP_SLOTS][5], armcpu_boot_sys[5];
volatile int32_t armcpu_smp_psci_rc[ARMCPU_SMP_SLOTS];
// 1 once the scheduler was told that every core is registered and started (ml_cpu_init_completed, boot-arg armcpu-edge=1). Until then
// it keeps its start-up state: no thread moves between the clusters.
volatile uint32_t armcpu_cpu_init_completed = 0;
// PSCI as the firmware answers it, asked once with boot-arg diag=1: 0 how far the questions went (0 not asked, 1 version only, 2 all),
// 1 PSCI_VERSION, 2 PSCI_FEATURES of CPU_SUSPEND (negative: absent; bit 0 OS-initiated mode, bit 1 extended state IDs),
// 3 PSCI_FEATURES of PSCI_SET_SUSPEND_MODE (0: present).
volatile int32_t armcpu_psci[4];
// Platform sleep (boot-arg platform-sleep=1, ArmCpuSleep.h): what the last sleeps did; last_cpu_off_rc is the PSCI answer of the last
// CPU_OFF that returned (a CPU_OFF that works does not return).
volatile struct armcpu_sleep_stats armcpu_sleep_stats;
volatile int32_t armcpu_sleep_last_cpu_off_rc = 0;
volatile uint32_t armcpu_sleep_deep[ARMCPU_SLEEP_DEEP_SLOTS];
// The answer of the last PSCI_SET_SUSPEND_MODE(OS-initiated) before a deep wait in a shared state; -1 when the firmware does not offer
// the mode, 1 when none was asked for.
volatile int32_t armcpu_sleep_osi_rc = 1;
}
// The board XNU patch's hook in ml_arm_sleep (osfmk/arm64/cpu.c): called on each core on its way to sleep, the boot core last.
extern "C" void (*arm64_platform_sleep_hook) (boolean_t boot_cpu) __attribute__((weak_import));
extern "C" boolean_t (*arm64_platform_idle_enter_hook) (cpu_id_t cpu_id, boolean_t no_local_timer,
                                                        boolean_t (*migrate_local_timers) (void)) __attribute__((weak_import));
extern "C" void (*arm64_platform_idle_resume_hook) (cpu_id_t cpu_id) __attribute__((weak_import));
extern "C" volatile uint32_t native_legacy_panel_off __attribute__((weak_import));
extern "C" volatile uint32_t native_external_display_active __attribute__((weak_import));
extern "C" volatile uint32_t sheng_system_sleeping __attribute__((weak_import));
extern "C" bool sheng_sched_has_active_gpu_render (void) __attribute__((weak_import));
extern "C" void ml_arm_sleep (void) __attribute__ ((noreturn));
extern "C" boolean_t ml_is_quiescing (void);
// osfmk/arm/model_dep.c: nonzero while a debugger rendezvous (DebuggerXCallEnter, every stackshot and panic) is open; set before
// its IPIs go out, cleared by DebuggerXCallReturn.
extern "C" unsigned int mp_kdp_trap;

static_assert ((ARMCPU_SMP_SLOTS & (ARMCPU_SMP_SLOTS - 1)) == 0 && ARMCPU_SMP_SLOTS <= 32,
               "ARMCPU_SMP_SLOTS must be a power of two <= 32");

// Wake and idle statistics of one logical core, on cache lines of its own: the core writes them on every interrupt and every IPI it
// sends. The counts are always kept. The times need boot-arg diag=1: the kernel then calls idleNotify around every WFI and each IPI
// stamps its target, so the rows say what ends a core's idle periods, how long they last, what a send costs the sender and how long
// the target takes to handle it, awake or out of idle. The last idle range is the one a core power-down state (PSCI CPU_SUSPEND) could
// use: such a state has a minimum residency of several milliseconds.
struct ArmCpuCoreStats {
  uint64_t idleSince;          // counter at the idle entry, 0 while not idle
  uint32_t wakeOpen;           // 1 from an idle exit until this core takes an interrupt
  uint32_t deviceInterrupts;   // shared peripheral interrupts taken
  uint32_t idlePeriods[4];     // idle periods under 100 us, under 1 ms, under 8 ms, longer
  uint64_t idleTicks[4];       // counter ticks spent in them
  uint32_t wokenBy[4];         // idle periods ended by the timer, an IPI, a device interrupt, no interrupt of this core
  uint32_t sent;               // IPIs this core sent
  uint32_t sentDeferred;       // those of them the scheduler asked to defer
  uint32_t cancelled;          // deferred IPIs the scheduler asked this core to take back
  uint32_t sendMost;           // counter ticks of the slowest timed send
  uint32_t sendsTimed;         // sends to another core while the times are kept
  uint64_t sendTicks;          // counter ticks of all timed sends
  uint64_t sentAt;             // counter at the oldest IPI sent to this core that it has not handled; 0 none. Atomic.
  uint32_t taken[2][4];        // IPIs handled under 50 us, under 200 us, under 1 ms, later after the send: [0] awake, [1] out of idle
  uint32_t takenMost[2];       // counter ticks of the slowest
  uint32_t timerLate[2][4];    // timer interrupts taken under 50 us, under 200 us, under 1 ms, later after their deadline: [0] awake, [1] out of idle
  uint32_t timerLateMost[2];   // counter ticks of the latest
} __attribute__ ((aligned (128)));
static ArmCpuCoreStats gCore[ARMCPU_SMP_SLOTS];
static volatile uint32_t gCoreSeen = 0;   // logical cores that registered, one bit each
static bool gStats = false;               // boot-arg diag=1
static uint64_t gCounterHz = 0;           // CNTFRQ_EL0
// Boot-arg armcpu-idle-latency-us: the time a core needs to leave idle, given to the kernel as the processor's power gate latency.
// The kernel then spins through a delay shorter than this instead of blocking the thread on a timer (ml_delay_should_spin), sets an
// idle core's timer this much ahead of the deadline and waits out the rest awake (SetIdlePop, rtclock_intr), and does not enter WFI
// for a deadline closer than this. 0, the default, registers no latency: every delay of a thread blocks and a timer is taken as late
// as the core takes to leave idle. The rows of armcpu_stats_row measure that time (timer late, in idle).
static uint32_t gIdleLatencyNs = 0;
// Platform sleep (see the functions above ArmCpu::enableCPUTimeBase).
static bool gSleepEnabled = false;                         // platform-sleep=1
static bool gSleepHvc = false;                             // the PSCI conduit, from /psci
static volatile uint32_t gSleepWakeAfterS = 0;             // platform-sleep-wake-after=<seconds>, armcpu_sleep_wake_after; 0 none
static const struct armcpu_sleep_board *volatile gSleepBoard = nullptr;
// Deep platform sleep (ArmCpuSleep.h, platform-sleep-psci=<power_state>): the power_state, the reset entry it resumes through, the
// board's tick suspend/resume (armcpu_sleep_register_deep), and what the wait leaves for sleepDeepFinish when the core loses power.
static uint32_t gSleepPsciState = 0;
static uint64_t gSleepResetEntry = 0;
static int (*volatile gSleepTickSuspend) (void) = nullptr;
static void (*volatile gSleepTickResume) (void) = nullptr;
static int (*volatile gSleepPending) (void) = nullptr;     // armcpu_sleep_register_pending
static bool gSleepOsi = false;                             // OS-initiated mode chosen for the current deep wait
// Allocated only when platform-sleep-psci is set: the kernel's __DATA has a few hundred bytes left before the retained collection data.
struct ArmcpuSleepDeepContext {
  uint32_t saved[ARMCPU_SLEEP_SPI_WORDS];
  uint32_t keep[ARMCPU_SLEEP_SPI_WORDS];
  unsigned words;
  uint64_t start;
  bool tickSuspended;
};
static struct ArmcpuSleepDeepContext *gSleepDeep = nullptr;
static volatile uint32_t gSleepDeepPending = 0;
// Opt-in PSCI CPU_SUSPEND idle core power-down (boot-arg armcpu-psci-idle=1 to 5; ArmCpuPsciIdle.h).
static bool gPsciIdleInstalled = false;
static bool gPsciIdleHvc = false;
static volatile uint32_t gPsciIdleMode = ARMCPU_PSCI_MODE_OFF;
static volatile uint32_t gPsciIdleReady = 0;
static volatile uint32_t gPsciParkedMask = 0;
static uint64_t gPsciResetEntry = 0;
static struct armcpu_psci_core *gPsciCore = nullptr;
static const uint32_t kVirtualTimerPpi = 27;
static bool psciConduit (bool *hvc);
static void armcpuPlatformSleep (boolean_t bootCpu);

class ArmCpu : public IOCPU {
  OSDeclareDefaultStructors (ArmCpu)
  OSSharedPtr<IOMemoryMap> distributor;
  OSSharedPtr<IOMemoryMap> redistributors;
  IOCPUInterruptController *controller = nullptr;
  const OSSymbol *cpuName = nullptr;
  uintptr_t dist = 0;
  uintptr_t redist = 0;
  uint64_t affinity = 0;
  uintptr_t redistBase = 0;
  uint64_t redistSize = 0;
  bool skipGic = false;
  bool diagnosePower = false;
  bool secondary = false;
  bool bootInitialized = false;
  uint32_t logicalId = 0;
  bool mapGic (void);
  bool initDistributor (void);
  bool wakeRedistributor (bool local);
  bool finishSecondary (void);
  static void drainPending (void);
  bool prepareGic (void);
  void startSecondary (void);
  static void startThread (void *argument, wait_result_t);
  void enableGic (void);
  void interrupt (void);
  static void dispatch (void *target, void *, void *, int);
  static void idleNotify (cpu_id_t cpu, boolean_t enter, uint64_t *timeout);
  static void idleTimer (void *, uint64_t *timeout);
  static boolean_t psciIdleEnter (cpu_id_t cpu, boolean_t noLocalTimer, boolean_t (*migrateLocalTimers) (void));
  static void psciIdleResume (cpu_id_t cpu);
  void restoreGicAfterPowerdown (uint64_t *rewakes);
  void sleepDeepFinish (void);
public:
  IOService *probe (IOService *provider, SInt32 *score) override;
  bool start (IOService *provider) override;
  void initCPU (bool boot) override;
  void quiesceCPU (void) override;
  void haltCPU (void) override;
  kern_return_t startCPU (vm_offset_t, vm_offset_t) override;
  void signalCPU (IOCPU *target) override;
  void signalCPUDeferred (IOCPU *target) override;
  void signalCPUCancel (IOCPU *target) override;
  uint64_t signalTarget (void) const { return affinity; }
  void enableCPUTimeBase (bool enabled) override;
  const OSSymbol *getCPUName (void) override;
};

OSDefineMetaClassAndStructors (ArmCpu, IOCPU)

// Redistributor ISENABLER0: the kernel's SGI 0 and virtual timer PPI 27.
static const uint32_t kSgiPpiEnable = 1U | (1U << 27);

static const uint32_t kIpiSpiBase = 1004;   // INTIDs 1004..1019 stand for 'IPI to logical core 0..15'
static_assert (kIpiSpiBase + ARMCPU_SMP_SLOTS <= 1020 && (kIpiSpiBase / 32) == ((kIpiSpiBase + ARMCPU_SMP_SLOTS - 1) / 32),
               "SPI IPI range must stay within one GICD word and below special INTID 1020");

// Device registers. The hypervisor traps and emulates the GIC, and it can decode only a single load or store of one register without
// writeback; any other form (a post-indexed load the compiler picks for a loop over a register file, a pair) comes back as a
// synchronous external abort. Each access is therefore one instruction with its address in a register (tools/check-mmio-access.py).
static uint8_t read8 (uintptr_t base, unsigned offset)
{
  uint32_t value;
  __asm__ volatile ("ldrb %w0, [%1]" : "=r" (value) : "r" (base + offset) : "memory");
  return static_cast<uint8_t> (value);
}

static void write8 (uintptr_t base, unsigned offset, uint8_t value)
{
  __asm__ volatile ("strb %w0, [%1]" :: "r" (static_cast<uint32_t> (value)), "r" (base + offset) : "memory");
}

static uint32_t read32 (uintptr_t base, unsigned offset)
{
  uint32_t value;
  __asm__ volatile ("ldr %w0, [%1]" : "=r" (value) : "r" (base + offset) : "memory");
  return value;
}

static void write32 (uintptr_t base, unsigned offset, uint32_t value)
{
  __asm__ volatile ("str %w0, [%1]" :: "r" (value), "r" (base + offset) : "memory");
}

static uint64_t read64 (uintptr_t base, unsigned offset)
{
  uint64_t value;
  __asm__ volatile ("ldr %0, [%1]" : "=r" (value) : "r" (base + offset) : "memory");
  return value;
}

static void write64 (uintptr_t base, unsigned offset, uint64_t value)
{
  __asm__ volatile ("str %0, [%1]" :: "r" (value), "r" (base + offset) : "memory");
}

// Distributor side of the software IPI of logical core `core`: group 1, edge-triggered, priority 0x80, routed to affinity `aff`, enabled.
static void spiIpiConfigure (uintptr_t dist, uint32_t core, uint64_t aff)
{
  const uint32_t id = kIpiSpiBase + core;
  write32 (dist, 0x80 + (id / 32) * 4, read32 (dist, 0x80 + (id / 32) * 4) | (1U << (id % 32)));
  write32 (dist, 0xc00 + (id / 16) * 4, read32 (dist, 0xc00 + (id / 16) * 4) | (2U << ((id % 16) * 2)));
  write32 (dist, 0x400 + (id / 4) * 4, 0x80808080);
  write64 (dist, 0x6000 + 8 * id, aff & 0xff00ffffffULL);
  __asm__ volatile ("dsb sy" ::: "memory");
  write32 (dist, 0x100 + (id / 32) * 4, 1U << (id % 32));
  __asm__ volatile ("dsb sy" ::: "memory");
}

static bool waitClear (uintptr_t base, unsigned offset, uint32_t mask);

// The startup threads share GICD IGROUPR/ICFGR words. Program every selected
// SPI-IPI route on the boot CPU before releasing secondary CPUs.
static void configureBootSpiIpis (uintptr_t dist)
{
  const ml_topology_info_t *topology = ml_get_topology_info ();
  uint32_t mask = 0;
  for (unsigned i = 0; i < topology->num_cpus; ++i) {
    const int core = ml_get_cpu_number (topology->cpus[i].phys_id);
    if (core >= 0 && core < ARMCPU_SMP_SLOTS) { mask |= 1U << ((kIpiSpiBase + static_cast<unsigned> (core)) % 32); }
  }
  const unsigned word = (kIpiSpiBase / 32) * 4;
  write32 (dist, 0x180 + word, mask);
  if (!waitClear (dist, 0, 1U << 31)) { panic ("ArmCpu: cannot mask SPI IPIs for setup"); }
  write32 (dist, 0x280 + word, mask);
  for (unsigned i = 0; i < topology->num_cpus; ++i) {
    const uint32_t aff = topology->cpus[i].phys_id;
    const int core = ml_get_cpu_number (aff);
    if (core >= 0 && core < ARMCPU_SMP_SLOTS) { spiIpiConfigure (dist, static_cast<unsigned> (core), aff); }
  }
}

static void spiIpiSend (uintptr_t dist, uint32_t core)
{
  const uint32_t id = kIpiSpiBase + core;
  __asm__ volatile ("dsb ishst" ::: "memory");
  write32 (dist, 0x200 + (id / 32) * 4, 1U << (id % 32));
  __asm__ volatile ("dsb sy" ::: "memory");
}

// The cluster type the ADT gives this core (cluster-type 'E' or 'P'), so each cluster registers as its own processor set.
static cluster_type_t clusterType (uint32_t physical)
{
  const ml_topology_info_t *topology = ml_get_topology_info ();
  for (unsigned i = 0; i < topology->num_cpus; i++) {
    if (topology->cpus[i].phys_id == physical) { return topology->cpus[i].cluster_type; }
  }
  return ml_get_boot_cluster_type ();
}

static uint64_t counter (void)
{
  uint64_t value;
  __asm__ volatile ("isb\n\tmrs %0, cntvct_el0" : "=r" (value));
  return value;
}

// Which of four ranges a duration falls in: under a, under b, under c, longer.
static unsigned range (uint64_t ticks, uint64_t a, uint64_t b, uint64_t c)
{
  return ticks < a ? 0 : ticks < b ? 1 : ticks < c ? 2 : 3;
}

// The first interrupt a core takes after an idle exit is what ended that idle period: 0 timer, 1 IPI, 2 device.
static inline void wokenBy (ArmCpuCoreStats &core, unsigned source)
{
  if (core.wakeOpen != 0) { core.wakeOpen = 0; core.wokenBy[source] = core.wokenBy[source] + 1; }
}

// The delay from the oldest unhandled send to this core until its handler runs, for a core that was awake or came out of idle.
static inline void ipiTaken (ArmCpuCoreStats &core, bool fromIdle)
{
  if (!gStats) { return; }
  const uint64_t sent = __atomic_exchange_n (&core.sentAt, 0ULL, __ATOMIC_ACQ_REL);
  if (sent == 0) { return; }
  const uint64_t ticks = counter () - sent;
  const unsigned which = fromIdle ? 1 : 0, slot = range (ticks, gCounterHz / 20000, gCounterHz / 5000, gCounterHz / 1000);
  core.taken[which][slot] = core.taken[which][slot] + 1;
  if (ticks > core.takenMost[which]) { core.takenMost[which] = ticks > 0xffffffffULL ? 0xffffffffU : static_cast<uint32_t> (ticks); }
}

// How long after its deadline this core takes the timer interrupt, awake or out of idle. CNTV_TVAL_EL0 is the deadline minus the
// counter as a signed 32-bit value and goes on counting down after the timer fired, so here it is the delay, negated. The timer is
// one per core and one-shot: the kernel writes each next deadline (ml_set_decrementer).
static inline void timerTaken (ArmCpuCoreStats &core, bool fromIdle)
{
  if (!gStats) { return; }
  uint64_t value;
  __asm__ volatile ("mrs %0, cntv_tval_el0" : "=r" (value));
  const int64_t left = static_cast<int32_t> (static_cast<uint32_t> (value));
  const uint64_t ticks = left < 0 ? static_cast<uint64_t> (-left) : 0;
  const unsigned which = fromIdle ? 1 : 0, slot = range (ticks, gCounterHz / 20000, gCounterHz / 5000, gCounterHz / 1000);
  core.timerLate[which][slot] = core.timerLate[which][slot] + 1;
  if (ticks > core.timerLateMost[which]) { core.timerLateMost[which] = static_cast<uint32_t> (ticks); }
}

// Polls until the bits clear. The limit counts polls as well as time: the counter runs on while the host has this vCPU's thread
// descheduled, so a time limit alone (it was 100 ms) can fail a wake that had no chance to complete.
static bool waitClear (uintptr_t base, unsigned offset, uint32_t mask)
{
  uint64_t frequency;
  __asm__ volatile ("mrs %0, cntfrq_el0" : "=r" (frequency));
  uint64_t started = counter ();
  for (unsigned polls = 0; (read32 (base, offset) & mask) != 0; ++polls) {
    if (polls > 100000 && counter () - started > frequency) {
      return false;
    }
  }
  return true;
}

// Parks a core that cannot join for good, in WFI with its virtual timer and Group 1 interrupts off, so that it waits blocked:
// Gunyah traps WFI and blocks the vCPU but runs WFE in the guest, and a vCPU left in WFE kept its physical core until the host's
// watchdog rebooted the phone.
static void __attribute__ ((noreturn)) parkCore (void)
{
  __asm__ volatile ("msr daifset, #0xf\n msr cntv_ctl_el0, xzr\n isb" ::: "memory");
  uint64_t pfr0;
  __asm__ volatile ("mrs %0, id_aa64pfr0_el1" : "=r" (pfr0));
  if (((pfr0 >> 24) & 0xf) != 0) {
    uint64_t sre;
    __asm__ volatile ("mrs %0, S3_0_C12_C12_5" : "=r" (sre));           // ICC_SRE_EL1
    if ((sre & 1) != 0) { __asm__ volatile ("msr S3_0_C12_C12_7, xzr\n isb" ::: "memory"); }   // ICC_IGRPEN1_EL1
  }
  for (;;) { __asm__ volatile ("dsb sy\n wfi" ::: "memory"); }
}

// GIC state shared by all CPU nubs. The boot CPU maps the distributor and redistributor frames; a secondary core
// only needs the virtual addresses and its own redistributor frame.
static OSSharedPtr<IOMemoryMap> gDistMap, gRedistMap;
static uintptr_t gDist = 0, gFrames = 0;
static uint64_t gFramesSize = 0;
static IOCPUInterruptController *gController = nullptr;
static volatile uint32_t gGicShared = 0;
static uint64_t gRedistStride = 0; // DT redistributor-stride; 0 = infer from GICR_TYPER.VLPIS
volatile uint32_t armcpu_gic_stride = 0, armcpu_gic_typer_probe[2];
static bool gSmpWanted = false;
// Secondary nubs never wait for the boot CPU (IOSleep needs the timer that only the boot nub enables): they queue here and
// the boot nub, or a late secondary once the boot CPU is registered, finishes them.
static class ArmCpu *volatile gPending[ARMCPU_SMP_SLOTS];
static volatile uint32_t gBootRegistered = 0;
static bool gRemoteGic = false; // smp-gic=1: the boot CPU prepares a new core's redistributor before CPU_ON

// Shared peripheral interrupts (GICv3 SPIs, INTID 32..1019). A driver attaches a handler for one INTID; the line is set to
// Group 1 non-secure, priority 0xa0, the given trigger and routed to the boot CPU during early boot (GICD_IROUTER, affinity
// routing is on), then enabled. Once SMP bring-up completes, retargetSpisAfterSmp() spreads SPIs round-robin across online
// P-cores (excluding the highest-numbered P-core when >= 2 exist, keeping SM8550 cpu7 Cortex-X3 clean for WindowServer),
// unless overridden by boot-arg `armcpu-spi-cpu=0` (kill-switch: keep CPU0) or `armcpu-spi-cpu=<1..15>` (pin to one CPU), or
// `armcpu-spi-mask=<bits>` (round-robin across the online CPUs of the mask, one bit per logical CPU).
// During platform sleep, sleepBootWait() routes SPIs back to the boot core so wake sources fire while secondary cores are off,
// and secondary wake restores their P-core routes once all cores return.
// The handler runs in the primary interrupt context, before the EOI, and must clear a level source.
// An SPI without a handler is counted and disabled instead of being acknowledged forever.
#define ARMCPU_SPI_SLOTS 64
struct ArmCpuSpi {uint32_t id; void (*handler) (void *); void *context; volatile uint64_t count; uint64_t targetAffinity;};
static ArmCpuSpi gSpi[ARMCPU_SPI_SLOTS];
static uint32_t gSpiRoutes[1024];
static volatile uint32_t gSpiUsed = 0;
static uint64_t gBootAffinity = 0;
static uint32_t gBootLogicalId = 0;
static uint64_t gCoreAffinity[ARMCPU_SMP_SLOTS];
static uint8_t gCoreClusterType[ARMCPU_SMP_SLOTS];
static volatile uint32_t gCoreOnlineMask = 0;
static uint32_t gExpectedOnlineMask = 0;
static int32_t gSpiCpuArg = -1;            // -1: auto P-core RR (excl. prime); 0: keep CPU0; 1..15: pin logical CPU
static uint32_t gSpiMaskArg = 0;           // armcpu-spi-mask: the CPUs of the round-robin; 0: auto
static volatile uint32_t gSmpSpiReady = 0;
static volatile uint32_t gSpiSleepPendingRestore = 0;
static uint32_t gSpiRrCursor = 0;
static volatile uint32_t gSpiParkedToBoot = 0;
static uint32_t gSpiNormalTargetMask = 0;
static IOLock *gSpiRegistrationLock;
extern "C" {
volatile uint32_t armcpu_spi_target_mask = 0;
volatile uint32_t armcpu_spi_retargeted = 0;
}
static uint64_t spiSelectAffinity (uint32_t rrIndex, uint32_t *targetMaskOut)
{
  const uint32_t online = __atomic_load_n (&gCoreOnlineMask, __ATOMIC_ACQUIRE);
  if (gSpiCpuArg == 0 || __atomic_load_n (&gSmpSpiReady, __ATOMIC_ACQUIRE) == 0) {
    if (targetMaskOut != nullptr) { *targetMaskOut = 1U << (gBootLogicalId & ARMCPU_SMP_SLOT_MASK); }
    return gBootAffinity;
  }
  if (gSpiCpuArg > 0 && gSpiCpuArg < ARMCPU_SMP_SLOTS) {
    const uint32_t c = static_cast<uint32_t> (gSpiCpuArg);
    if ((online & (1U << c)) != 0) {
      if (targetMaskOut != nullptr) { *targetMaskOut = 1U << c; }
      return gCoreAffinity[c];
    }
    if (targetMaskOut != nullptr) { *targetMaskOut = 1U << (gBootLogicalId & ARMCPU_SMP_SLOT_MASK); }
    return gBootAffinity;
  }
  // The CPUs of the mask, or in auto mode the online non-boot P-cores; when >= 2 exist, drop the highest-numbered P-core (Prime core,
  // e.g. X3).
  uint32_t targets[ARMCPU_SMP_SLOTS];
  unsigned count = 0;
  for (uint32_t c = 0; c < ARMCPU_SMP_SLOTS; c++) {
    if ((online & (1U << c)) == 0) { continue; }
    if (gSpiMaskArg != 0) {
      if ((gSpiMaskArg & (1U << c)) != 0) { targets[count++] = c; }
      continue;
    }
    if (c == gBootLogicalId) { continue; }
    if (gCoreClusterType[c] == static_cast<uint8_t> (CLUSTER_TYPE_P)) {
      targets[count++] = c;
    }
  }
  if (gSpiMaskArg == 0 && count >= 2) { --count; }
  if (count == 0) {
    if (targetMaskOut != nullptr) { *targetMaskOut = 1U << (gBootLogicalId & ARMCPU_SMP_SLOT_MASK); }
    return gBootAffinity;
  }
  if (targetMaskOut != nullptr) {
    uint32_t mask = 0;
    for (unsigned i = 0; i < count; i++) { mask |= 1U << targets[i]; }
    *targetMaskOut = mask;
  }
  return gCoreAffinity[targets[rrIndex % count]];
}
static IOLock *spiRegistrationLock (void)
{
  IOLock *lock = __atomic_load_n (&gSpiRegistrationLock, __ATOMIC_ACQUIRE);
  if (lock != nullptr) { return lock; }
  IOLock *candidate = IOLockAlloc ();
  if (candidate == nullptr) { return nullptr; }
  if (!__atomic_compare_exchange_n (&gSpiRegistrationLock, &lock, candidate, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
    IOLockFree (candidate); return lock;
  }
  return candidate;
}
static bool spiDispatch (uint32_t intid)
{
  bool handled = false;
  if (intid < 32 || intid >= 1024) { return false; }
  uint32_t routes = __atomic_load_n (&gSpiRoutes[intid], __ATOMIC_ACQUIRE);
  while (routes) {
    const uint32_t slot = __builtin_ctz (routes); routes &= routes - 1;
    ArmCpuSpi &spi = gSpi[slot];
    spi.count = spi.count + 1;
    spi.handler (spi.context); handled = true;
  }
  return handled;
}
extern "C" {
volatile uint64_t armcpu_spi_unhandled = 0;
volatile uint32_t armcpu_spi_unhandled_id = 0;
volatile uint64_t armcpu_spi_storm_count = 0;
volatile uint32_t armcpu_spi_storm_id = 0;
}

IOService *ArmCpu::probe (IOService *provider, SInt32 *score)
{
  OSData *type = OSDynamicCast (OSData, provider->getProperty ("device_type"));
  OSData *reg = OSDynamicCast (OSData, provider->getProperty ("reg"));
  uint32_t id;
  if ((type == nullptr) || (type->getLength () != 4) ||
      (memcmp (type->getBytesNoCopy (), "cpu", 4) != 0) ||
      (reg == nullptr) || (reg->getLength () < sizeof (id))) {
    return nullptr;
  }
  memcpy (&id, reg->getBytesNoCopy (), sizeof (id));
  if (ml_get_cpu_number (id) != ml_get_boot_cpu_number ()) {
    unsigned smp = 1;
    PE_parse_boot_argn ("smp", &smp, sizeof (smp));
    if (smp == 0 || ml_get_cpu_number (id) < 0 || ml_get_cpu_number (id) >= ARMCPU_SMP_SLOTS) {
      return nullptr; // Secondary startup is enabled by default (override with smp=0).
    }
  }
  return IOCPU::probe (provider, score);
}

bool ArmCpu::mapGic (void)
{
  IORegistryEntry *soc = IORegistryEntry::fromPath ("/arm-io", gIODTPlane);
  IORegistryEntry *gic = IORegistryEntry::fromPath ("/arm-io/intc", gIODTPlane);
  if ((soc == nullptr) || (gic == nullptr)) {
    if (soc != nullptr) { soc->release (); }
    if (gic != nullptr) { gic->release (); }
    return false;
  }
  OSData *ranges = OSDynamicCast (OSData, soc->getProperty ("ranges"));
  OSData *reg = OSDynamicCast (OSData, gic->getProperty ("reg"));
  OSData *compatible = OSDynamicCast (OSData, gic->getProperty ("compatible"));
  uint64_t bus[3];
  uint64_t regions[4];
  bool valid = (ranges != nullptr) && (ranges->getLength () == sizeof (bus)) &&
               (reg != nullptr) && (reg->getLength () == sizeof (regions)) &&
               (compatible != nullptr) && (compatible->getLength () == 11) &&
               (memcmp (compatible->getBytesNoCopy (), "arm,gic-v3", 11) == 0);
  if (valid) {
    memcpy (bus, ranges->getBytesNoCopy (), sizeof (bus));
    memcpy (regions, reg->getBytesNoCopy (), sizeof (regions));
  }
  OSData *strideProperty = OSDynamicCast (OSData, gic->getProperty ("redistributor-stride"));
  if (strideProperty != nullptr && strideProperty->getLength () == sizeof (uint64_t)) {
    memcpy (&gRedistStride, strideProperty->getBytesNoCopy (), sizeof (uint64_t));
    if (gRedistStride != 0x20000 && gRedistStride != 0x30000 && gRedistStride != 0x40000) { gRedistStride = 0; }
  }
  armcpu_gic_stride = static_cast<uint32_t> (gRedistStride);
  soc->release ();
  gic->release ();
  if (!valid || (regions[1] < 0x10000) || (regions[3] < 0x20000)) {
    return false;
  }
  for (unsigned index = 0; index < 4; index += 2) {
    if ((regions[index] < bus[0]) || (regions[index] - bus[0] > bus[2]) ||
        (regions[index + 1] > bus[2] - (regions[index] - bus[0])) ||
        (bus[1] + regions[index] - bus[0] < bus[1])) {
      return false;
    }
  }
  OSSharedPtr<IOMemoryDescriptor> distMemory (IOMemoryDescriptor::withPhysicalAddress (
      bus[1] + regions[0] - bus[0], regions[1], kIODirectionInOut), OSNoRetain);
  OSSharedPtr<IOMemoryDescriptor> rdMemory (IOMemoryDescriptor::withPhysicalAddress (
      bus[1] + regions[2] - bus[0], regions[3], kIODirectionInOut), OSNoRetain);
  if (!distMemory || !rdMemory) {
    return false;
  }
  distributor = OSSharedPtr<IOMemoryMap> (distMemory->map (kIOMapAnywhere | kIOMapInhibitCache), OSNoRetain);
  redistributors = OSSharedPtr<IOMemoryMap> (rdMemory->map (kIOMapAnywhere | kIOMapInhibitCache), OSNoRetain);
  if (!distributor || !redistributors) {
    return false;
  }
  dist = static_cast<uintptr_t> (distributor->getVirtualAddress ());
  if (((read32 (dist, 0xffe8) >> 4) & 15) != 3) {
    return false;
  }
  redistBase = static_cast<uintptr_t> (redistributors->getVirtualAddress ());
  redistSize = regions[3];
  gDistMap = distributor;
  gRedistMap = redistributors;
  gDist = dist;
  gFrames = redistBase;
  gFramesSize = redistSize;
  return true;
}

bool ArmCpu::initDistributor (void)
{
  uint32_t ctl = read32 (dist, 0);
  write32 (dist, 0, ctl & ~3U);
  if (!waitClear (dist, 0, 1U << 31)) { return false; }
  write32 (dist, 0, (ctl & ~3U) | 16U);
  if (!waitClear (dist, 0, 1U << 31)) { return false; }
  unsigned interrupts = ((read32 (dist, 4) & 31) + 1) * 32;
  for (unsigned id = 32; id < interrupts && id < 1020; id += 32) {
    write32 (dist, 0x180 + id / 8, 0xffffffff);
  }
  return true;
}

// Runs on the core whose redistributor is configured: the frame is selected by that core's own MPIDR affinity.
bool ArmCpu::wakeRedistributor (bool local)
{
  uintptr_t frames = redistBase;
  // local: this core finds its own frame from MPIDR. Remote: the boot CPU prepares a not-yet-started core's frame
  // from the DT affinity, so the new core never needs GIC MMIO of its own.
  if (local) { __asm__ volatile ("mrs %0, mpidr_el1" : "=r" (affinity)); }
  uint32_t target = static_cast<uint32_t> ((affinity & 0xffffff) | ((affinity >> 8) & 0xff000000));
  redist = 0;
  for (uint64_t offset = 0; offset + 0x20000 <= redistSize;) {
    armcpu_gic_typer_probe[0] = static_cast<uint32_t> (offset);
    uint64_t typer = read64 (frames + offset, 8);
    armcpu_gic_typer_probe[1] = static_cast<uint32_t> (typer);
    if (static_cast<uint32_t> (typer >> 32) == target) {
      redist = frames + offset;
      break;
    }
    if ((typer & 16) != 0) { break; }
    offset += gRedistStride != 0 ? gRedistStride : ((typer & 2) != 0 ? 0x40000 : 0x20000);
  }
  if (redist == 0) { return false; }
  write32 (redist, 0x14, read32 (redist, 0x14) & ~2U);
  if (!waitClear (redist, 0x14, 4)) { return false; }
  uintptr_t sgi = redist + 0x10000;
  write32 (sgi, 0x180, 0xffffffff);
  write32 (sgi, 0x80, 0xffffffff);
  write32 (sgi, 0xd00, 0);
  write32 (sgi, 0x280, 0xffffffff);
  for (unsigned offset = 0x400; offset < 0x420; offset += 4) {
    write32 (sgi, offset, offset == 0x418 ? 0x60808080U : 0x80808080U);
  }
  if (!local) { write32 (sgi, 0x100, kSgiPpiEnable); }
  __asm__ volatile ("dsb sy" ::: "memory");
  return waitClear (redist, 0, 8);
}

bool ArmCpu::prepareGic (void)
{
  if (!mapGic () || !initDistributor () || !wakeRedistributor (true)) { return false; }
  gGicShared = 1;
  return true;
}

void ArmCpu::enableGic (void)
{
  uint64_t value;
  __asm__ volatile ("mrs %0, icc_sre_el1" : "=r" (value));
  value |= 1;
  __asm__ volatile ("msr icc_sre_el1, %0\n\tisb" :: "r" (value) : "memory");
  __asm__ volatile ("mrs %0, icc_sre_el1" : "=r" (value));
  if ((value & 1) == 0) { panic ("ArmCpu: GICv3 system register interface unavailable"); }
  __asm__ volatile ("mrs %0, icc_ctlr_el1" : "=r" (value));
  value &= ~2ULL; // EOImode 0: EOIR also deactivates the interrupt.
  __asm__ volatile ("msr icc_ctlr_el1, %0" :: "r" (value) : "memory");
  value = 0xff;
  __asm__ volatile ("msr icc_pmr_el1, %0" :: "r" (value) : "memory");
  value = 0;
  __asm__ volatile ("msr icc_bpr1_el1, %0" :: "r" (value) : "memory");
  if (!secondary) { gBootAffinity = affinity & 0xff00ffffffULL; }
  if (!secondary || !gRemoteGic) {
    write32 (redist + 0x10000, 0x100, kSgiPpiEnable);
    write32 (dist, 0, read32 (dist, 0) | 0x12U);
  }
  value = 1;
  __asm__ volatile ("msr icc_igrpen1_el1, %0\n\tdsb sy\n\tisb" :: "r" (value) : "memory");
  if (!secondary) {
    uint64_t pmr, ig, sre;
    __asm__ volatile ("mrs %0, icc_pmr_el1" : "=r" (pmr));
    __asm__ volatile ("mrs %0, icc_igrpen1_el1" : "=r" (ig));
    __asm__ volatile ("mrs %0, icc_sre_el1" : "=r" (sre));
    armcpu_gic_boot[0] = read32 (redist + 0x10000, 0x80);
    armcpu_gic_boot[1] = read32 (redist + 0x10000, 0x100);
    armcpu_gic_boot[2] = read32 (dist, 0);
    armcpu_gic_boot[3] = read32 (dist, 4);
    armcpu_gic_boot[4] = read32 (redist + 0x10000, 0xd00);
    armcpu_gic_boot[5] = static_cast<uint32_t> (pmr);
    armcpu_gic_boot[6] = static_cast<uint32_t> (ig);
    armcpu_gic_boot[7] = static_cast<uint32_t> (sre);
  }
  armcpu_gic_ready = 1;
}


bool ArmCpu::start (IOService *provider)
{
  unsigned skip = 0;
  PE_parse_boot_argn ("armcpu-skip-gic", &skip, sizeof (skip));
  skipGic = skip != 0;
  unsigned selfIpi = 1;
  PE_parse_boot_argn ("armcpu-self-ipi", &selfIpi, sizeof (selfIpi));
  gSelfIpi = selfIpi == 1;
  unsigned spiIpi = 1;
  PE_parse_boot_argn ("armcpu-spi-ipi", &spiIpi, sizeof (spiIpi));
  gSpiIpi = spiIpi == 1;
  unsigned diagnostic = 0;
  PE_parse_boot_argn("armcpu-diagnostics", &diagnostic, sizeof(diagnostic));
  diagnosePower=diagnostic==1;
  unsigned stats = 0;
  PE_parse_boot_argn ("diag", &stats, sizeof (stats));
  __asm__ volatile ("mrs %0, cntfrq_el0" : "=r" (gCounterHz));
  gStats = stats == 1 && gCounterHz != 0;
  unsigned idleLatencyUs = 0;
  PE_parse_boot_argn ("armcpu-idle-latency-us", &idleLatencyUs, sizeof (idleLatencyUs));
  gIdleLatencyNs = idleLatencyUs > 4000000U ? 4000000000U : idleLatencyUs * 1000U;
  int32_t spiCpu = -1;
  if (PE_parse_boot_argn ("armcpu-spi-cpu", &spiCpu, sizeof (spiCpu))) { gSpiCpuArg = spiCpu; }
  PE_parse_boot_argn ("armcpu-spi-mask", &gSpiMaskArg, sizeof (gSpiMaskArg));
  uint32_t physical;
  OSData *reg = OSDynamicCast (OSData, provider->getProperty ("reg"));
  memcpy (&physical, reg->getBytesNoCopy (), sizeof (physical));
  logicalId = static_cast<uint32_t> (ml_get_cpu_number (physical));
  secondary = logicalId != static_cast<uint32_t> (ml_get_boot_cpu_number ());
  if (secondary) {
    if (!IOCPU::start (provider)) { return false; }
    armcpu_smp_step[logicalId] = 1;
    affinity = physical;
    armcpu_smp_mpidr[logicalId] = physical;
    cpuName = OSSymbol::withCStringNoCopy ("ARM architectural secondary CPU");
    if (cpuName == nullptr) { return false; }
    retain ();
    __atomic_store_n (&gPending[logicalId], this, __ATOMIC_RELEASE);
    if (gBootRegistered != 0) { drainPending (); }
    return true;
  } else {
    uint64_t bootMpidr;
    __asm__ volatile ("mrs %0, mpidr_el1" : "=r" (bootMpidr));
    armcpu_boot_mpidr = static_cast<uint32_t> (bootMpidr);
    if ((!skipGic && !prepareGic ()) || !IOCPU::start (provider)) { return false; }
    // Platform sleep: the hook goes in only with the switch on and a PSCI conduit to turn cores off; otherwise ml_arm_sleep keeps its
    // own path and the system keeps its sleep-disabled default.
    unsigned sleep = 0;
    PE_parse_boot_argn ("platform-sleep", &sleep, sizeof (sleep));
    unsigned wakeAfter = 0;
    PE_parse_boot_argn ("platform-sleep-wake-after", &wakeAfter, sizeof (wakeAfter));
    gSleepWakeAfterS = wakeAfter;
    if (sleep == 1 && &arm64_platform_sleep_hook && !skipGic && psciConduit (&gSleepHvc)) {
      gSleepEnabled = true;
      arm64_platform_sleep_hook = &armcpuPlatformSleep;
      unsigned sleepPsci = 0;
      PE_parse_boot_argn ("platform-sleep-psci", &sleepPsci, sizeof (sleepPsci));
      if (sleepPsci != 0) {
        gSleepDeep = static_cast<struct ArmcpuSleepDeepContext *> (IOMallocZero (sizeof (struct ArmcpuSleepDeepContext)));
        if (gSleepDeep != nullptr) {
          gSleepResetEntry = static_cast<uint64_t> (ml_static_vtop (reinterpret_cast<vm_offset_t> (LowResetVectorBase)));
          gSleepPsciState = sleepPsci;
          armcpu_sleep_deep[ArmcpuDeepState] = sleepPsci;
        }
      }
    }
    unsigned psciIdle = 0;
    PE_parse_boot_argn ("armcpu-psci-idle", &psciIdle, sizeof (psciIdle));
    if (psciIdle > ARMCPU_PSCI_MODE_MAX) { psciIdle = ARMCPU_PSCI_MODE_MAX; }
    if (psciIdle != 0 && &arm64_platform_idle_enter_hook && &arm64_platform_idle_resume_hook &&
        !skipGic && psciConduit (&gPsciIdleHvc)) {
      const uint64_t resetEntry = static_cast<uint64_t> (ml_static_vtop (reinterpret_cast<vm_offset_t> (LowResetVectorBase)));
      const size_t psciBytes = sizeof (struct armcpu_psci_core) * ARMCPU_SMP_SLOTS;
      struct armcpu_psci_core *slots = resetEntry != 0 ? static_cast<struct armcpu_psci_core *> (IOMallocData (psciBytes)) : nullptr;
      if (slots != nullptr) {
        bzero (slots, psciBytes);
        gPsciCore = slots;
        gPsciResetEntry = resetEntry;
        __atomic_store_n (&gPsciIdleMode, psciIdle, __ATOMIC_RELEASE);
        gPsciIdleInstalled = true;
        arm64_platform_idle_enter_hook = &ArmCpu::psciIdleEnter;
        arm64_platform_idle_resume_hook = &ArmCpu::psciIdleResume;
      }
    }
  }
  cpuName = OSSymbol::withCStringNoCopy ("ARM architectural boot CPU");
  if (cpuName == nullptr) { return false; }
  ml_processor_info_t info = {};
  info.cpu_id = this;
  info.phys_id = physical;
  info.log_id = logicalId;
  info.cluster_id = static_cast<uint32_t> (ml_get_cluster_number (physical));
  info.cluster_type = clusterType (physical);
  info.powergate_latency = gIdleLatencyNs;
  if (gStats || gPsciIdleInstalled) { info.processor_idle = &ArmCpu::idleNotify; }
  if (gPsciIdleInstalled) { info.idle_timer = &ArmCpu::idleTimer; }
  gBootLogicalId = logicalId & ARMCPU_SMP_SLOT_MASK;
  gCoreAffinity[logicalId & ARMCPU_SMP_SLOT_MASK] = static_cast<uint64_t> (physical) & 0xff00ffffffULL;
  gCoreClusterType[logicalId & ARMCPU_SMP_SLOT_MASK] = static_cast<uint8_t> (info.cluster_type);
  __atomic_fetch_or (&gCoreSeen, 1U << (logicalId & ARMCPU_SMP_SLOT_MASK), __ATOMIC_RELEASE);
  setCPUNumber (info.log_id);
  unsigned smp = 1;
  PE_parse_boot_argn ("smp", &smp, sizeof (smp));
  gSmpWanted = smp != 0;
  unsigned remote = 0;
  PE_parse_boot_argn ("smp-gic", &remote, sizeof (remote));
  gRemoteGic = remote != 0;
  armcpu_smp_requested = gSmpWanted ? 1 : 0;
  unsigned cpuCount = static_cast<unsigned> (ml_get_max_cpu_number ()) + 1;
  controller = new IOCPUInterruptController;
  if ((controller == nullptr) || (controller->initCPUInterruptController (cpuCount, 1) != kIOReturnSuccess)) {
    panic ("ArmCpu: CPU interrupt controller allocation failed");
  }
  controller->registerCPUInterruptController ();
  controller->enableCPUInterrupt (this);
  if (controller->registerInterrupt (provider, logicalId, this, &ArmCpu::dispatch, nullptr) != kIOReturnSuccess) {
    panic ("ArmCpu: CPU IRQ action registration failed");
  }
  gController = controller;
  // Newer kernels boot the processor from ml_processor_register, which calls initCPU and enables the GIC and
  // timer; the handler above must already be installed. Older kernels leave initCPU to the driver.
  perfmon_interrupt_handler_func pmi = nullptr;
  kern_return_t status = ml_processor_register (&info, &machProcessor, &ipi_handler, &pmi);
  if (status != KERN_SUCCESS) { panic ("ArmCpu: CPU %u registration failed: %d", logicalId, status); }
  armcpu_registered = 1;
  if (!bootInitialized) { initCPU (true); }
  registerService ();
  __atomic_store_n (&gBootRegistered, 1U, __ATOMIC_RELEASE);
  drainPending ();
  return true;
}

void ArmCpu::drainPending (void)
{
  for (unsigned id = 1; id < ARMCPU_SMP_SLOTS; id++) {
    ArmCpu *cpu = __atomic_exchange_n (&gPending[id], static_cast<ArmCpu *> (nullptr), __ATOMIC_ACQ_REL);
    if (cpu != nullptr) { cpu->finishSecondary (); }
  }
}

bool ArmCpu::finishSecondary (void)
{
  dist = gDist;
  redistBase = gFrames;
  redistSize = gFramesSize;
  if (gRemoteGic && !wakeRedistributor (false)) { armcpu_smp_fail[logicalId] = 3; return false; }
  ml_processor_info_t info = {};
  info.cpu_id = this;
  info.phys_id = static_cast<uint32_t> (affinity);
  info.log_id = logicalId;
  info.cluster_id = static_cast<uint32_t> (ml_get_cluster_number (static_cast<uint32_t> (affinity)));
  info.cluster_type = clusterType (static_cast<uint32_t> (affinity));
  info.powergate_latency = gIdleLatencyNs;
  if (gStats || gPsciIdleInstalled) { info.processor_idle = &ArmCpu::idleNotify; }
  if (gPsciIdleInstalled) { info.idle_timer = &ArmCpu::idleTimer; }
  gCoreAffinity[logicalId & ARMCPU_SMP_SLOT_MASK] = affinity & 0xff00ffffffULL;
  gCoreClusterType[logicalId & ARMCPU_SMP_SLOT_MASK] = static_cast<uint8_t> (info.cluster_type);
  __atomic_fetch_or (&gCoreSeen, 1U << (logicalId & ARMCPU_SMP_SLOT_MASK), __ATOMIC_RELEASE);
  perfmon_interrupt_handler_func pmi = nullptr;
  kern_return_t status = ml_processor_register (&info, &machProcessor, &ipi_handler, &pmi);
  if (status != KERN_SUCCESS) { armcpu_smp_fail[logicalId] = 4; return false; }
  setCPUNumber (info.log_id);
  armcpu_smp_step[logicalId] = 2;
  setCPUState (kIOCPUStateUninitalized);
  registerService ();
  startSecondary ();
  return true;
}

// PSCI conduit comes from the /psci node of the device tree ("smc" or "hvc"); no default is assumed.
static bool psciConduit (bool *hvc)
{
  IORegistryEntry *psci = IORegistryEntry::fromPath ("/psci", gIODTPlane);
  if (psci == nullptr) { return false; }
  OSData *method = OSDynamicCast (OSData, psci->getProperty ("method"));
  bool ok = false;
  if (method != nullptr && method->getLength () == 4 && memcmp (method->getBytesNoCopy (), "smc", 4) == 0) {
    *hvc = false; ok = true;
  } else if (method != nullptr && method->getLength () == 4 && memcmp (method->getBytesNoCopy (), "hvc", 4) == 0) {
    *hvc = true; ok = true;
  }
  psci->release ();
  return ok;
}

// The callee may change x0 to x17 (SMC calling convention): x0 to x3 carry results, the others are scratch.
static int64_t psciCall (bool hvc, uint64_t function, uint64_t a, uint64_t b, uint64_t c)
{
  register uint64_t x0 __asm__ ("x0") = function;
  register uint64_t x1 __asm__ ("x1") = a;
  register uint64_t x2 __asm__ ("x2") = b;
  register uint64_t x3 __asm__ ("x3") = c;
  if (hvc) {
    __asm__ volatile ("hvc #0" : "+r" (x0), "+r" (x1), "+r" (x2), "+r" (x3) : : "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
  } else {
    __asm__ volatile ("smc #0" : "+r" (x0), "+r" (x1), "+r" (x2), "+r" (x3) : : "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
  }
  return static_cast<int64_t> (x0);
}

static void retargetSpisAfterSmp (void)
{
  if (gDist == 0 || armcpu_gic_ready == 0) { return; }
  IOLock *lock = spiRegistrationLock ();
  if (lock == nullptr) { return; }
  IOLockLock (lock);
  gExpectedOnlineMask = __atomic_load_n (&gCoreOnlineMask, __ATOMIC_ACQUIRE);
  __atomic_store_n (&gSmpSpiReady, 1U, __ATOMIC_RELEASE);
  uint32_t targetMask = 0;
  (void)spiSelectAffinity (0, &targetMask);
  gSpiNormalTargetMask = targetMask;
  armcpu_spi_target_mask = (__atomic_load_n (&gSpiParkedToBoot, __ATOMIC_ACQUIRE) != 0)
                             ? (1U << (gBootLogicalId & ARMCPU_SMP_SLOT_MASK))
                             : targetMask;
  if (gSpiCpuArg != 0) {
    const uint32_t used = __atomic_load_n (&gSpiUsed, __ATOMIC_ACQUIRE);
    uint32_t moved = 0;
    for (uint32_t slot = 0; slot < used; slot++) {
      const uint32_t intid = gSpi[slot].id;
      bool dup = false;
      for (uint32_t prev = 0; prev < slot; prev++) {
        if (gSpi[prev].id == intid) { gSpi[slot].targetAffinity = gSpi[prev].targetAffinity; dup = true; break; }
      }
      if (dup) { continue; }
      const uint64_t target = spiSelectAffinity (gSpiRrCursor++, nullptr);
      gSpi[slot].targetAffinity = target;
      if (target != gBootAffinity) {
        if (__atomic_load_n (&gSpiParkedToBoot, __ATOMIC_ACQUIRE) == 0) {
          write64 (gDist, 0x6000 + 8 * intid, target);
        }
        ++moved;
      }
    }
    if (moved != 0) { __asm__ volatile ("dsb sy" ::: "memory"); }
    armcpu_spi_retargeted = moved;
  }
  IOLockUnlock (lock);
}

static void restoreSpisAfterSleep (void)
{
  if (gDist == 0 || armcpu_gic_ready == 0 || gSpiCpuArg == 0) { return; }
  const uint32_t online = __atomic_load_n (&gCoreOnlineMask, __ATOMIC_ACQUIRE);
  if (gExpectedOnlineMask == 0 || (online & gExpectedOnlineMask) != gExpectedOnlineMask) { return; }
  uint32_t pending = 1;
  if (!__atomic_compare_exchange_n (&gSpiSleepPendingRestore, &pending, 0U, false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) { return; }
  if (__atomic_load_n (&gSpiParkedToBoot, __ATOMIC_ACQUIRE) != 0) {
    armcpu_spi_target_mask = 1U << (gBootLogicalId & ARMCPU_SMP_SLOT_MASK);
    return;
  }
  const uint32_t used = __atomic_load_n (&gSpiUsed, __ATOMIC_ACQUIRE);
  for (uint32_t slot = 0; slot < used; slot++) {
    const uint32_t intid = gSpi[slot].id;
    bool dup = false;
    for (uint32_t prev = 0; prev < slot; prev++) {
      if (gSpi[prev].id == intid) { dup = true; break; }
    }
    if (dup) { continue; }
    const uint64_t target = gSpi[slot].targetAffinity;
    if (target != 0 && target != gBootAffinity) { write64 (gDist, 0x6000 + 8 * intid, target); }
  }
  if (gSpiNormalTargetMask != 0) { armcpu_spi_target_mask = gSpiNormalTargetMask; }
  __asm__ volatile ("dsb sy" ::: "memory");
}

void ArmCpu::startThread (void *argument, wait_result_t)
{
  ArmCpu *self = static_cast<ArmCpu *> (argument);
  armcpu_smp_step[self->logicalId] = 3;
  // Kernels that leave the start to the driver block here until the new core reaches the scheduler; a core that never arrives only
  // stalls this helper thread. Kernels that start a core when it registers return at once.
  processor_start (self->machProcessor);
  // Once every secondary core has started, the scheduler sets up its cluster edges (Edge migration and steal rules).
  static uint32_t started = 0;
  // armcpu-edge=0 leaves the Edge matrix all-disallowed (no thread moves between clusters). On iPadOS 27 the matrix fails the scheduler's
  // own consistency check, which the kernel now reports instead of asserting.
  unsigned edge = 0;
  PE_parse_boot_argn ("armcpu-edge", &edge, sizeof (edge));
  if (__atomic_add_fetch (&started, 1U, __ATOMIC_ACQ_REL) + 1 == ml_get_topology_info ()->num_cpus) {
    if (edge != 0) {
      ml_cpu_init_completed ();
      armcpu_cpu_init_completed = 1;
    }
    retargetSpisAfterSmp ();
    if (gPsciIdleInstalled && armcpu_psci[1] >= 0x10000 && armcpu_psci[2] >= 0) {
      __atomic_store_n (&gPsciIdleReady, 1U, __ATOMIC_RELEASE);
    }
  }
  thread_terminate (current_thread ());
}

void ArmCpu::startSecondary (void)
{
  thread_t thread;
  if (kernel_thread_start (&ArmCpu::startThread, this, &thread) != KERN_SUCCESS) {
    armcpu_smp_psci_rc[logicalId] = -1000;
    return;
  }
  thread_deallocate (thread);
}

void ArmCpu::initCPU (bool boot)
{
  if (secondary) {
    // !boot: the core comes back from platform sleep (CPU_OFF, then CPU_ON through the reset vector) and is set up as at its first
    // start; only the start-up counters are left alone.
    armcpu_smp_step[logicalId] = 5;
    uint64_t mpidr;
    __asm__ volatile ("mrs %0, mpidr_el1" : "=r" (mpidr));
    armcpu_smp_seen_mpidr[logicalId] = static_cast<uint32_t> (mpidr);
    // A failure is recorded and the core parked (rather than a panic that hides the other cores' state).
    if ((mpidr & 0xffffff) != (affinity & 0xffffff)) { armcpu_smp_fail[logicalId] = 1; parkCore (); }
    if (!gRemoteGic && !wakeRedistributor (true)) { armcpu_smp_fail[logicalId] = 2; parkCore (); }
    armcpu_smp_step[logicalId] = 6;
    enableGic ();
    // The shared IOCPUInterruptController blocks registrations until every core is enabled, so the secondary cores
    // install their handler directly. ml_install_interrupt_handler() records it in the calling core's cpu_data.
    ml_install_interrupt_handler (this, static_cast<int> (logicalId), this, reinterpret_cast<IOInterruptHandler> (&ArmCpu::dispatch), nullptr);
    enableCPUTimeBase (true);
    setCPUState (kIOCPUStateRunning);
    armcpu_smp_step[logicalId] = 7;
    if (boot) { (void)__atomic_add_fetch (&armcpu_smp_running, 1U, __ATOMIC_SEQ_CST); }
    gCoreAffinity[logicalId & ARMCPU_SMP_SLOT_MASK] = affinity & 0xff00ffffffULL;
    __atomic_fetch_or (&gCoreOnlineMask, 1U << (logicalId & ARMCPU_SMP_SLOT_MASK), __ATOMIC_RELEASE);
    if (!boot) { restoreSpisAfterSleep (); }
    // XNU clears SIGPdisabled for a core the first time that core takes an IPI, and cpu_signal() silently skips a core until then; Apple's
    // CPU driver provokes it with a self-IPI from initCPU (osfmk/kern/machine.c, processor_up).
    // Back from platform sleep the self-IPI is sent whatever armcpu-self-ipi says: processor_cpu_reinit waits for it.
    if (gSelfIpi || !boot) { signalCPU (this); }
    return;
  }
  if (!boot) {
    // The boot core back from platform sleep (arm_init_cpu's wake path): its CPU interface and timer on again. The distributor kept its
    // configuration; sleepBootWait put its enables back before returning, or, when its deep wait powered the core down and it came
    // back through the reset vector, sleepDeepFinish does that here first.
    if (__atomic_exchange_n (&gSleepDeepPending, 0U, __ATOMIC_ACQ_REL) != 0U) { sleepDeepFinish (); }
    if (!skipGic) {
      enableGic ();
      if (gSpiIpi) { configureBootSpiIpis (gDist); }
      enableCPUTimeBase (true);
    }
    setCPUState (kIOCPUStateRunning);
    // processor_cpu_reinit then turns interrupts on and waits until this core takes an IPI (SIGPdisabled, osfmk/kern/machine.c); no other
    // core runs yet to send one, so the core sends itself one.
    if (!skipGic) { signalCPU (this); }
    return;
  }
  if (skipGic) {
    // Explicit A/B hardware diagnostic: do not touch GIC MMIO or enable an
    // interrupt source. CPU registration still happens; the timer is left off.
    setCPUState (kIOCPUStateRunning);
    bootInitialized = true;
    return;
  }
  enableGic ();
  if (gSpiIpi) { configureBootSpiIpis (gDist); }
  enableCPUTimeBase (true);
  setCPUState (kIOCPUStateRunning);
  gCoreAffinity[logicalId & ARMCPU_SMP_SLOT_MASK] = gBootAffinity;
  __atomic_fetch_or (&gCoreOnlineMask, 1U << (logicalId & ARMCPU_SMP_SLOT_MASK), __ATOMIC_RELEASE);
  bootInitialized = true;
  if (gSelfIpi) { signalCPU (this); }
}

void ArmCpu::dispatch (void *target, void *, void *, int)
{
  static_cast<ArmCpu *> (target)->interrupt ();
}

// Counter ticks in microseconds, without an overflow at long uptimes.
static uint64_t ticksUs (uint64_t ticks)
{
  return ticks / gCounterHz * 1000000ULL + ticks % gCounterHz * 1000000ULL / gCounterHz;
}

// Microseconds to this core's next timer interrupt; the timer is one per core and holds the next deadline of the kernel.
static uint64_t timerLeftUs (void)
{
  uint64_t control, deadline;
  __asm__ volatile ("mrs %0, cntv_ctl_el0\n\tmrs %1, cntv_cval_el0" : "=r" (control), "=r" (deadline));
  if ((control & 3U) != 1U) { return UINT64_MAX; }
  const uint64_t now = counter ();
  return deadline > now ? ticksUs (deadline - now) : 0;
}

// The idle selection of mode 5 on idle entry; the kernel's idle timer ends a WFI that has to choose again (ArmCpuPsciIdle.h).
static void psciLpmEnter (armcpu_psci_core &pc, uint64_t now, uint64_t *timeout)
{
  if (pc.lpm_known == 0) {
    uint64_t midr;
    __asm__ volatile ("mrs %0, midr_el1" : "=r" (midr));
    pc.lpm_known = armcpu_lpm_state_for (static_cast<uint32_t> (midr >> 4) & 0xfffU, &pc.lpm_state) ? 1 : 2;
  }
  if (pc.lpm_known != 1) { return; }
  const uint64_t us = armcpu_lpm_enter (&pc.lpm, &pc.lpm_state, ticksUs (now), timerLeftUs ());
  if (us != 0 && timeout != nullptr) { nanoseconds_to_absolutetime (us * 1000ULL, timeout); }
}

// The kernel calls this when the idle timer set by idleNotify expires; the core then goes through idleNotify again.
void ArmCpu::idleTimer (void *, uint64_t *)
{
}

// The kernel's idle callback (registered with diag=1 or armcpu-psci-idle): called with interrupts masked right before a core's WFI
// and right after it. An idle period that follows one with no interrupt taken in between means the earlier WFI returned without an
// interrupt for this core.
void ArmCpu::idleNotify (cpu_id_t cpu, boolean_t enter, uint64_t *timeout)
{
  const uint32_t id = static_cast<ArmCpu *> (cpu)->logicalId & ARMCPU_SMP_SLOT_MASK;
  ArmCpuCoreStats &core = gCore[id];
  const uint64_t now = counter ();
  const bool lpm = gPsciIdleInstalled && gPsciCore != nullptr && gCounterHz != 0 && id != gBootLogicalId &&
                   __atomic_load_n (&gPsciIdleMode, __ATOMIC_ACQUIRE) == ARMCPU_PSCI_MODE_LPM;
  if (enter) {
    if (lpm) { psciLpmEnter (gPsciCore[id], now, timeout); }
    if (gStats && core.wakeOpen != 0) { core.wakeOpen = 0; core.wokenBy[3] = core.wokenBy[3] + 1; }
    core.idleSince = now;
    return;
  }
  if (core.idleSince == 0) { return; }
  const uint64_t ticks = now - core.idleSince;
  if (lpm && gPsciCore[id].lpm_known == 1) {
    armcpu_lpm_exit (&gPsciCore[id].lpm, &gPsciCore[id].lpm_state, ticksUs (now));
  }
  if (gPsciIdleInstalled && gPsciCore != nullptr && gCounterHz != 0) {
    armcpu_psci_record_exit (&gPsciCore[id], ticks * 1000000ULL / gCounterHz);
  }
  if (gStats) {
    const unsigned slot = range (ticks, gCounterHz / 10000, gCounterHz / 1000, gCounterHz / 125);
    core.idlePeriods[slot] = core.idlePeriods[slot] + 1;
    core.idleTicks[slot] = core.idleTicks[slot] + ticks;
    core.wakeOpen = 1;
  }
  core.idleSince = 0;
}

extern "C" int armcpu_psci_idle_control (int set, int value)
{
  if (!gPsciIdleInstalled) { return -1; }
  if (!set) { return static_cast<int> (__atomic_load_n (&gPsciIdleMode, __ATOMIC_ACQUIRE)); }
  if (value < 0 || value > static_cast<int> (ARMCPU_PSCI_MODE_MAX)) { return -2; }
  __atomic_store_n (&gPsciIdleMode, static_cast<uint32_t> (value), __ATOMIC_RELEASE);
  return 0;
}

// One field per core: power-downs / attempts, errors, and with the cpuidle selection the idle periods it kept in WFI by the busy
// hysteresis, by the next timer and by prediction.
extern "C" size_t armcpu_psci_idle_text (char *out, size_t size)
{
  if (out == nullptr || size == 0 || !gPsciIdleInstalled || gPsciCore == nullptr) { return 0; }
  size_t n = static_cast<size_t> (snprintf (out, size, "mode=%u", __atomic_load_n (&gPsciIdleMode, __ATOMIC_ACQUIRE)));
  const uint32_t seen = __atomic_load_n (&gCoreSeen, __ATOMIC_ACQUIRE);
  for (unsigned id = 0; id < ARMCPU_SMP_SLOTS && n < size; ++id) {
    if ((seen & (1U << id)) == 0) { continue; }
    const struct armcpu_psci_core &c = gPsciCore[id];
    n += static_cast<size_t> (snprintf (out + n, size - n, " cpu%u=%llu/%llu,e%llu,h%llu,t%llu,p%llu", id, c.powerdowns, c.attempts, c.errors,
                                        c.lpm.busy, c.lpm.residency, c.lpm.predicted));
  }
  return n < size ? n : size - 1;
}

extern "C" void armcpu_psci_set_parked_mask (uint32_t mask)
{
  mask &= ARMCPU_SMP_ALL_MASK & ~(1U << (gBootLogicalId & ARMCPU_SMP_SLOT_MASK));
  __atomic_store_n (&gPsciParkedMask, mask, __ATOMIC_RELEASE);
}

// Temporarily routes every registered peripheral SPI to the boot core (park != 0) so parked
// secondary cores do not wake for peripheral IRQs, or restores each SPI's normal targetAffinity
// (park == 0). Coordinates with restoreSpisAfterSleep() via gSpiParkedToBoot.
extern "C" int armcpu_spi_park_to_boot (int park)
{
  if (gDist == 0 || armcpu_gic_ready == 0) { return -1; }
  IOLock *lock = spiRegistrationLock ();
  if (lock == nullptr) { return -1; }
  IOLockLock (lock);
  if (__atomic_load_n (&gSmpSpiReady, __ATOMIC_ACQUIRE) == 0 || gSpiCpuArg == 0) {
    IOLockUnlock (lock);
    return 0;
  }
  const uint32_t want = park != 0 ? 1U : 0U;
  if (__atomic_load_n (&gSpiParkedToBoot, __ATOMIC_ACQUIRE) == want) {
    IOLockUnlock (lock);
    return 0;
  }
  if (want == 0 && gExpectedOnlineMask != 0) {
    const uint32_t online = __atomic_load_n (&gCoreOnlineMask, __ATOMIC_ACQUIRE);
    if ((online & gExpectedOnlineMask) != gExpectedOnlineMask) {
      IOLockUnlock (lock);
      return -1;
    }
  }
  const uint32_t used = __atomic_load_n (&gSpiUsed, __ATOMIC_ACQUIRE);
  for (uint32_t slot = 0; slot < used; slot++) {
    const uint32_t intid = gSpi[slot].id;
    bool dup = false;
    for (uint32_t prev = 0; prev < slot; prev++) {
      if (gSpi[prev].id == intid) { dup = true; break; }
    }
    if (dup) { continue; }
    const uint64_t target = want != 0 ? gBootAffinity
                                      : (gSpi[slot].targetAffinity != 0 ? gSpi[slot].targetAffinity : gBootAffinity);
    write64 (gDist, 0x6000 + 8 * intid, target);
  }
  __asm__ volatile ("dsb sy" ::: "memory");
  __atomic_store_n (&gSpiParkedToBoot, want, __ATOMIC_RELEASE);
  if (want != 0) {
    armcpu_spi_target_mask = 1U << (gBootLogicalId & ARMCPU_SMP_SLOT_MASK);
  } else if (gSpiNormalTargetMask != 0) {
    armcpu_spi_target_mask = gSpiNormalTargetMask;
  }
  IOLockUnlock (lock);
  return 0;
}

static bool debuggerRendezvous (void)
{
  return __atomic_load_n (&mp_kdp_trap, __ATOMIC_ACQUIRE) != 0;
}

static uint64_t psciDebugNow (void *)
{
  return counter ();
}

// The wake for a core in a power-down: its IPI, as signalCPU sends it, with nothing set in the kernel's signal mask for it, so its
// handler finds nothing to do (or the debugger signal the kernel has set meanwhile).
static void psciDebugKick (void *, uint32_t cpu)
{
  __atomic_fetch_add (&armcpu_ipi_sent, 1, __ATOMIC_RELAXED);
  if (gSpiIpi) {
    spiIpiSend (gDist, cpu & ARMCPU_SMP_SLOT_MASK);
    return;
  }
  const ml_topology_info_t *topology = ml_get_topology_info ();
  for (unsigned i = 0; i < topology->num_cpus; ++i) {
    const uint64_t aff = topology->cpus[i].phys_id;
    if (ml_get_cpu_number (static_cast<uint32_t> (aff)) != static_cast<int> (cpu & ARMCPU_SMP_SLOT_MASK)) { continue; }
    const uint64_t sgi = ((aff & 0xff00000000ULL) << 16) | ((aff & 0xff0000) << 16) | ((aff & 0xff00) << 8) | (1ULL << (aff & 0xff));
    __asm__ volatile ("dsb ishst\n\tmsr icc_sgi1r_el1, %0\n\tisb" :: "r" (sgi) : "memory");
    return;
  }
}

// XNU's debugger rendezvous opens its ack window (debug_ack_timeout) only after its last IPI. Before an IPI goes out during one,
// every core in a PSCI power-down is woken and waited for (ArmCpuPsciIdle.h armcpu_psci_debug_wake), so the window starts with
// them running; psciIdleEnter keeps them out of a power-down until the rendezvous ends. Runs on the sending core, interrupts masked.
static void psciDebugWake (uint32_t self)
{
  if (gPsciCore == nullptr || gCounterHz == 0 || !debuggerRendezvous ()) { return; }
  // Pairs with the barrier between setting in_flight and reading mp_kdp_trap in psciIdleEnter: either that core sees the
  // rendezvous and stays out of the power-down, or this one sees in_flight.
  __asm__ volatile ("dsb sy" ::: "memory");
  armcpu_psci_wake_ops ops;
  ops.now = psciDebugNow;
  ops.kick = psciDebugKick;
  ops.ctx = nullptr;
  (void)armcpu_psci_debug_wake (gPsciCore, ARMCPU_SMP_SLOTS, self & ARMCPU_SMP_SLOT_MASK,
                                gCounterHz * ARMCPU_PSCI_DEBUG_WAKE_LIMIT_US / 1000000ULL,
                                gCounterHz * ARMCPU_PSCI_DEBUG_REKICK_US / 1000000ULL, &ops);
}

boolean_t ArmCpu::psciIdleEnter (cpu_id_t cpu, boolean_t noLocalTimer, boolean_t (*migrateLocalTimers) (void))
{
  ArmCpu *self = static_cast<ArmCpu *> (cpu);
  if (self == nullptr || gPsciCore == nullptr || gPsciResetEntry == 0) { return FALSE; }
  const uint32_t id = self->logicalId & ARMCPU_SMP_SLOT_MASK;
  armcpu_psci_core &pc = gPsciCore[id];
  const uint32_t mode = __atomic_load_n (&gPsciIdleMode, __ATOMIC_ACQUIRE);
  const bool ready = __atomic_load_n (&gPsciIdleReady, __ATOMIC_ACQUIRE) != 0;
  const bool sleeping = (&sheng_system_sleeping != nullptr && __atomic_load_n (&sheng_system_sleeping, __ATOMIC_ACQUIRE) != 0) ||
                        ml_is_quiescing ();
  const bool extDisplayOn = (&native_external_display_active != nullptr &&
                             __atomic_load_n (&native_external_display_active, __ATOMIC_ACQUIRE) != 0);
  const bool panelOff = (&native_legacy_panel_off != nullptr &&
                         __atomic_load_n (&native_legacy_panel_off, __ATOMIC_ACQUIRE) != 0) && !extDisplayOn;
  const bool activeGpu = (&sheng_sched_has_active_gpu_render != nullptr && sheng_sched_has_active_gpu_render ());
  const uint32_t parkedMask = __atomic_load_n (&gPsciParkedMask, __ATOMIC_ACQUIRE);
  const bool debugSync = debuggerRendezvous ();

  if (!armcpu_psci_should_enter_v3 (&pc, mode, id, self->secondary ? 1 : 0, ready ? 1 : 0, sleeping ? 1 : 0,
                                    panelOff ? 1 : 0, activeGpu ? 1 : 0, parkedMask, debugSync ? 1 : 0)) {
    if (debugSync) {
      if (mode != ARMCPU_PSCI_MODE_OFF && self->secondary) { pc.dbg_skips = pc.dbg_skips + 1; }
      return FALSE;
    }
    const bool eligibleCore = self->secondary &&
        (mode != ARMCPU_PSCI_MODE_CANARY || id == ARMCPU_PSCI_CANARY_CPU) &&
        (mode != ARMCPU_PSCI_MODE_PARKED || (parkedMask & (1U << id)) != 0);
    if (mode != 0 && eligibleCore && ready && !sleeping &&
        (panelOff || mode == ARMCPU_PSCI_MODE_LPM || (mode == ARMCPU_PSCI_MODE_ADAPTIVE && !activeGpu))) {
      pc.skip_short = pc.skip_short + 1;
    }
    return FALSE;
  }

  if (!noLocalTimer) {
    if (migrateLocalTimers == nullptr || !migrateLocalTimers ()) {
      pc.skip_timer = pc.skip_timer + 1;
      return FALSE;
    }
    pc.migrated = pc.migrated + 1;
  }

  pc.in_flight = 1;
  __asm__ volatile ("dsb sy" ::: "memory");
  // A rendezvous opened since the check above, and its sender may be waiting for in_flight to clear (psciDebugWake): stay in WFI.
  if (debuggerRendezvous ()) {
    armcpu_psci_note_debug_skip (&pc);
    return FALSE;
  }
  pc.attempts = pc.attempts + 1;
  pc.lpm.entered = 1;
  const int64_t rc = psciCall (gPsciIdleHvc, ARMCPU_PSCI_FN_CPU_SUSPEND, ARMCPU_PSCI_STATE_POWERDOWN, gPsciResetEntry, 0);
  // Reached only if firmware returned inline (pending wake IRQ, downgraded standby, or error).
  armcpu_psci_note_inline (&pc, static_cast<int32_t> (rc));
  return rc == 0 ? TRUE : FALSE;
}

void ArmCpu::psciIdleResume (cpu_id_t cpu)
{
  ArmCpu *self = static_cast<ArmCpu *> (cpu);
  if (self == nullptr || gPsciCore == nullptr) { return; }
  const uint32_t id = self->logicalId & ARMCPU_SMP_SLOT_MASK;
  armcpu_psci_core &pc = gPsciCore[id];
  armcpu_psci_note_resume (&pc);
  uint64_t rewakes = pc.gicr_rewakes;
  self->restoreGicAfterPowerdown (&rewakes);
  pc.gicr_rewakes = rewakes;
}

// A core back through the reset vector after a PSCI power-down: its redistributor awake with SGIs and PPIs on, and its CPU interface on.
void ArmCpu::restoreGicAfterPowerdown (uint64_t *rewakes)
{
  if (skipGic) { return; }
  if (redist != 0) {
    if ((read32 (redist, 0x14) & 6U) != 0) {
      write32 (redist, 0x14, read32 (redist, 0x14) & ~2U);
      (void)waitClear (redist, 0x14, 4U);
      *rewakes = *rewakes + 1;
    }
    uintptr_t sgi = redist + 0x10000;
    if ((read32 (sgi, 0x100) & kSgiPpiEnable) != kSgiPpiEnable) {
      write32 (sgi, 0x80, 0xffffffff);
      write32 (sgi, 0xd00, 0);
      for (unsigned off = 0x400; off < 0x420; off += 4) {
        write32 (sgi, off, off == 0x418 ? 0x60808080U : 0x80808080U);
      }
      write32 (sgi, 0x100, kSgiPpiEnable);
      __asm__ volatile ("dsb sy" ::: "memory");
      (void)waitClear (redist, 0, 8U);
      *rewakes = *rewakes + 1;
    }
  }
  uint64_t value;
  __asm__ volatile ("mrs %0, icc_sre_el1" : "=r" (value));
  value |= 1;
  __asm__ volatile ("msr icc_sre_el1, %0\n\tisb" :: "r" (value) : "memory");
  __asm__ volatile ("mrs %0, icc_ctlr_el1" : "=r" (value));
  value &= ~2ULL;
  __asm__ volatile ("msr icc_ctlr_el1, %0" :: "r" (value) : "memory");
  value = 0xff;
  __asm__ volatile ("msr icc_pmr_el1, %0" :: "r" (value) : "memory");
  value = 0;
  __asm__ volatile ("msr icc_bpr1_el1, %0" :: "r" (value) : "memory");
  value = 1;
  __asm__ volatile ("msr icc_igrpen1_el1, %0\n\tdsb sy\n\tisb" :: "r" (value) : "memory");
}

void ArmCpu::interrupt (void)
{
  static const uint32_t kSpiStormLimit = 16384;
  static const uint32_t kIrqDrainPanicLimit = 200000;
  unsigned drained = 0;
  uint32_t stormSpiId = 0;
  unsigned stormSpiVotes = 0;
  const uint32_t slot = logicalId & ARMCPU_SMP_SLOT_MASK;
  ArmCpuCoreStats &core = gCore[slot];
  const bool fromIdle = core.wakeOpen != 0;
  for (;;) {
    armcpu_irq_phase = 1;
    uint64_t id;
    __asm__ volatile ("mrs %0, icc_iar1_el1" : "=r" (id));
    const uint32_t intid = static_cast<uint32_t> (id & 0xffffff);
    armcpu_irq_id = intid;
    if (intid >= 1020) {
      armcpu_irq_phase = 0;
      if (drained > 128) { armcpu_irq_long_drains = armcpu_irq_long_drains + 1; }
      if (drained > armcpu_irq_drain_most) { armcpu_irq_drain_most = drained; }
      break;
    }
    // Always guard against runaway IRQ drains (a level line nobody clears, or a stuck non-SPI)
    // so a core never loops forever with DAIF.I=1 until a hypervisor watchdog resets the SoC.
    ++drained;
    if (drained > kIrqDrainPanicLimit) {
      panic ("ArmCpu: IRQ drain exceeds %u id=%llx timer=%llu IPI=%llu storm=%llu(%u)",
             kIrqDrainPanicLimit, static_cast<unsigned long long> (id),
             static_cast<unsigned long long> (armcpu_timer_interrupts),
             static_cast<unsigned long long> (armcpu_ipi_interrupts),
             static_cast<unsigned long long> (__atomic_load_n (&armcpu_spi_storm_count, __ATOMIC_RELAXED)),
             __atomic_load_n (&armcpu_spi_storm_id, __ATOMIC_RELAXED));
    }
    if (intid == 27) {
      armcpu_timer_interrupts = armcpu_timer_interrupts + 1;
      armcpu_core_timer[slot] = armcpu_core_timer[slot] + 1;
      timerTaken (core, core.wakeOpen != 0);
      wokenBy (core, 0);
      armcpu_irq_phase = 2;
      rtclock_intr (0);
      armcpu_irq_phase = 3;
    } else if (intid == 0) {
      armcpu_ipi_interrupts = armcpu_ipi_interrupts + 1;
      armcpu_core_sgi[slot] = armcpu_core_sgi[slot] + 1;
      wokenBy (core, 1);
      ipiTaken (core, fromIdle);
      armcpu_irq_phase = 4;
      if (ipi_handler != nullptr) { ipi_handler (); }
      armcpu_irq_phase = 5;
    } else if (gSpiIpi && intid >= kIpiSpiBase && intid < kIpiSpiBase + ARMCPU_SMP_SLOTS) {
      armcpu_ipi_interrupts = armcpu_ipi_interrupts + 1;
      armcpu_core_sgi[slot] = armcpu_core_sgi[slot] + 1;
      wokenBy (core, 1);
      ipiTaken (core, fromIdle);
      armcpu_irq_phase = 4;
      if (ipi_handler != nullptr) { ipi_handler (); }
      armcpu_irq_phase = 5;
    } else {
      core.deviceInterrupts = core.deviceInterrupts + 1;
      wokenBy (core, 2);
      armcpu_irq_phase = 7;
      if (intid >= 32) {
        if (stormSpiVotes == 0) {
          stormSpiId = intid;
          stormSpiVotes = 1;
        } else if (stormSpiId == intid) {
          ++stormSpiVotes;
        } else {
          --stormSpiVotes;
        }
        if (stormSpiId == intid && stormSpiVotes >= kSpiStormLimit && gDist != 0) {
          __atomic_fetch_add (&armcpu_spi_storm_count, 1, __ATOMIC_RELAXED);
          __atomic_store_n (&armcpu_spi_storm_id, intid, __ATOMIC_RELEASE);
          write32 (gDist, 0x180 + (intid / 32) * 4, 1U << (intid % 32));
          __asm__ volatile ("dsb sy" ::: "memory");
          stormSpiId = 0;
          stormSpiVotes = 0;
        } else if (spiDispatch (intid)) {
        } else if (gDist != 0) {
          armcpu_spi_unhandled = armcpu_spi_unhandled + 1;
          armcpu_spi_unhandled_id = intid;
          write32 (gDist, 0x180 + (intid / 32) * 4, 1U << (intid % 32));
        } else {
          panic ("ArmCpu: unexpected architectural IRQ %llu", id);
        }
      } else {
        panic ("ArmCpu: unexpected architectural IRQ %llu", id);
      }
    }
    armcpu_irq_phase = 6;
    __asm__ volatile ("msr icc_eoir1_el1, %0\n\tisb" :: "r" (id) : "memory");
  }
}

void ArmCpu::signalCPU (IOCPU *target)
{
  ArmCpu *peer = OSDynamicCast (ArmCpu, target);
  if (peer == nullptr || (peer->signalTarget () & 0xff) >= 16) {
    panic ("ArmCpu: unsupported CPU signal target");
  }
  // During a debugger rendezvous the cores in a PSCI power-down are brought back before the IPI goes out.
  if (gPsciIdleInstalled) { psciDebugWake (logicalId & ARMCPU_SMP_SLOT_MASK); }
  uint64_t aff = peer->signalTarget ();
  uint64_t sgi = ((aff & 0xff00000000ULL) << 16) | ((aff & 0xff0000) << 16) |
                 ((aff & 0xff00) << 8) | (1ULL << (aff & 0xff));
  __atomic_fetch_add (&armcpu_ipi_sent, 1, __ATOMIC_RELAXED);
  if (gPsciIdleInstalled && peer != this && gCounterHz != 0 && __atomic_load_n (&gPsciIdleMode, __ATOMIC_ACQUIRE) == ARMCPU_PSCI_MODE_LPM) {
    armcpu_lpm_note_ipi (&gPsciCore[peer->logicalId & ARMCPU_SMP_SLOT_MASK].lpm, ticksUs (counter ()));
  }
  // The kernel's cpu_signal path calls this on the sending core with interrupts masked, so that core's statistics need no lock and
  // nothing runs between the two counter reads. The start-up IPI a core sends itself from initCPU is counted but neither stamped
  // nor timed: the core takes it only when it first unmasks interrupts, which is not a cross-core delay, and on the boot core
  // initCPU runs in thread context, where the handler could run inside the timed send.
  ArmCpuCoreStats &core = gCore[logicalId & ARMCPU_SMP_SLOT_MASK];
  core.sent = core.sent + 1;
  const bool timed = gStats && peer != this;
  uint64_t before = 0;
  if (timed) {
    before = counter ();
    uint64_t none = 0;
    __atomic_compare_exchange_n (&gCore[peer->logicalId & ARMCPU_SMP_SLOT_MASK].sentAt, &none, before, false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED);
  }
  if (gSpiIpi) {
    spiIpiSend (gDist, peer->logicalId & ARMCPU_SMP_SLOT_MASK);
  } else {
    __asm__ volatile ("dsb ishst\n\tmsr icc_sgi1r_el1, %0\n\tisb" :: "r" (sgi) : "memory");
  }
  if (timed) {
    const uint64_t ticks = counter () - before;
    core.sendsTimed = core.sendsTimed + 1;
    core.sendTicks = core.sendTicks + ticks;
    if (ticks > core.sendMost) { core.sendMost = ticks > 0xffffffffULL ? 0xffffffffU : static_cast<uint32_t> (ticks); }
  }
}

// The scheduler asks for a deferred IPI when it wakes an idle core for a thread that is not realtime, and takes it back when the
// sending core runs that thread itself first. The GIC has no delayed signal: the IPI goes out at once and a cancel finds nothing to
// take back, as IOCPU does by default. Both requests are counted, which says how many wakes a delayed signal would have saved.
void ArmCpu::signalCPUDeferred (IOCPU *target)
{
  ArmCpuCoreStats &core = gCore[logicalId & ARMCPU_SMP_SLOT_MASK];
  core.sentDeferred = core.sentDeferred + 1;
  signalCPU (target);
}

void ArmCpu::signalCPUCancel (IOCPU *)
{
  ArmCpuCoreStats &core = gCore[logicalId & ARMCPU_SMP_SLOT_MASK];
  core.cancelled = core.cancelled + 1;
}

// Diagnostic: sends SGI 0 to the core whose MPIDR affinity is aff (the DT "reg" value, e.g. 0x100 for core 1) exactly as signalCPU
// does. The handler on the target runs the kernel's IPI callback with nothing pending, which is harmless. Returns nothing: the caller
// compares armcpu_ipi_interrupts before and after.
// Read-only snapshot of the GIC state that decides whether SGI 0 reaches the core with MPIDR affinity aff: its redistributor's SGI frame and
// the distributor control register. out: 0 IGROUPR0, 1 ISENABLER0, 2 ISPENDR0, 3 IGRPMODR0, 4 GICR_WAKER, 5 GICD_CTLR, 6 IPRIORITYR0, 7 found(1).
// armcpu_gic_diag_stage names the access in progress, so a read that never returns is identified from another thread:
// 0x100+frame walk, 2 IGROUPR0, 3 ISENABLER0, 4 ISPENDR0, 5 IGRPMODR0, 6 WAKER, 7 GICD_CTLR, 8 IPRIORITYR0, 9 done, 0xe not found.
volatile uint32_t armcpu_gic_diag_stage = 0;
extern "C" void armcpu_gic_diag (uint64_t aff, uint32_t *out)
{
  for (unsigned i = 0; i < 8; i++) { out[i] = 0xdeadbeef; }
  if (gDist == 0 || gFrames == 0) { armcpu_gic_diag_stage = 0xe; return; }
  const uint32_t target = static_cast<uint32_t> ((aff & 0xffffff) | ((aff >> 8) & 0xff000000));
  for (uint64_t offset = 0; offset + 0x20000 <= gFramesSize;) {
    armcpu_gic_diag_stage = 0x100 + static_cast<uint32_t> (offset >> 16);
    const uint64_t typer = read64 (gFrames + offset, 8);
    if (static_cast<uint32_t> (typer >> 32) == target) {
      const uintptr_t redist = gFrames + offset, sgi = redist + 0x10000;
      armcpu_gic_diag_stage = 2; out[0] = read32 (sgi, 0x80);
      armcpu_gic_diag_stage = 3; out[1] = read32 (sgi, 0x100);
      armcpu_gic_diag_stage = 4; out[2] = read32 (sgi, 0x200);
      armcpu_gic_diag_stage = 5; out[3] = read32 (sgi, 0xd00);
      armcpu_gic_diag_stage = 6; out[4] = read32 (redist, 0x14);
      armcpu_gic_diag_stage = 7; out[5] = read32 (gDist, 0);
      armcpu_gic_diag_stage = 8; out[6] = read32 (sgi, 0x400);
      out[7] = 1;
      armcpu_gic_diag_stage = 9;
      return;
    }
    if ((typer & 16) != 0) { break; }
    offset += gRedistStride != 0 ? gRedistStride : ((typer & 2) != 0 ? 0x40000 : 0x20000);
  }
  armcpu_gic_diag_stage = 0xe;
}

// Measure self-delivery of the owned SGIs with IRQs masked. A pending SGI is acknowledged and ended here; a delayed delivery is handled
// by the kernel's registered IPI handler. out[8], out[9]: CNTVCT ticks for an ICC_SGI1R_EL1 write and ICC_PMR_EL1 read. out: 0 MPIDR,
// 1 pending Group 1 mask, 2 pending Group 0 mask, 3 ICC_PMR, 4 ICC_IGRPEN1, 5 ICC_SRE, 6 ICC_CTLR, 7 ICC_RPR.
extern "C" void armcpu_sgi_selfprobe (uint64_t *out)
{
  uint64_t mpidr, daif, v;
  __asm__ volatile ("mrs %0, mpidr_el1" : "=r" (mpidr));
  __asm__ volatile ("mrs %0, daif\n\tmsr daifset, #2\n\tisb" : "=r" (daif) :: "memory");
  for (unsigned i = 0; i < 10; i++) { out[i] = 0; }
  out[0] = mpidr;
  __asm__ volatile ("mrs %0, icc_pmr_el1" : "=r" (v)); out[3] = v;
  __asm__ volatile ("mrs %0, icc_igrpen1_el1" : "=r" (v)); out[4] = v;
  __asm__ volatile ("mrs %0, icc_sre_el1" : "=r" (v)); out[5] = v;
  __asm__ volatile ("mrs %0, icc_ctlr_el1" : "=r" (v)); out[6] = v;
  __asm__ volatile ("mrs %0, icc_rpr_el1" : "=r" (v)); out[7] = v;
  if ((mpidr & 0xff) < 16) {
    const uint64_t base = ((mpidr & 0xff00000000ULL) << 16) | ((mpidr & 0xff0000) << 16) | ((mpidr & 0xff00) << 8) | (1ULL << (mpidr & 0xff));
    for (uint64_t intid = 0; intid < 16; intid++) {
      if (!(kSgiPpiEnable & (1U << intid))) { continue; }
      const uint64_t sgi = base | (intid << 24);
      uint64_t h = 1023, ta, tb;
      __asm__ volatile ("dsb ishst\n\tisb\n\tmrs %0, cntvct_el0\n\tisb" : "=r" (ta) :: "memory");
      __asm__ volatile ("msr icc_sgi1r_el1, %1\n\tisb\n\tmrs %0, cntvct_el0" : "=r" (tb) : "r" (sgi) : "memory");
      if (intid == 0) { out[8] = tb - ta; }
      for (unsigned polls = 0; polls < 400; polls++) {
        __asm__ volatile ("mrs %0, icc_hppir1_el1" : "=r" (h));
        if ((h & 0xffffff) == intid) { break; }
        __asm__ volatile ("isb" ::: "memory");
      }
      if ((h & 0xffffff) == intid) {
        out[1] |= 1ULL << intid;
        __asm__ volatile ("mrs %0, icc_iar1_el1" : "=r" (v));
        __asm__ volatile ("msr icc_eoir1_el1, %0\n\tisb" :: "r" (v) : "memory");
        continue;
      }
      __asm__ volatile ("dsb ishst\n\tmsr icc_sgi0r_el1, %0\n\tisb" :: "r" (sgi) : "memory");
      for (unsigned polls = 0; polls < 400; polls++) {
        __asm__ volatile ("mrs %0, icc_hppir0_el1" : "=r" (h));
        if ((h & 0xffffff) == intid) { break; }
        __asm__ volatile ("isb" ::: "memory");
      }
      if ((h & 0xffffff) == intid) {
        out[2] |= 1ULL << intid;
        __asm__ volatile ("mrs %0, icc_iar0_el1" : "=r" (v));
        __asm__ volatile ("msr icc_eoir0_el1, %0\n\tisb" :: "r" (v) : "memory");
      }
    }
  }
  {
    uint64_t ta, tb;
    __asm__ volatile ("isb\n\tmrs %0, cntvct_el0\n\tisb\n\tmrs %2, icc_pmr_el1\n\tisb\n\tmrs %1, cntvct_el0" : "=r" (ta), "=r" (tb), "=r" (v) :: "memory");
    out[9] = tb - ta;
  }
  __asm__ volatile ("msr daif, %0\n\tisb" :: "r" (daif) : "memory");
}

extern "C" void armcpu_ipi_selftest (uint64_t aff)
{
  uint64_t sgi = ((aff & 0xff00000000ULL) << 16) | ((aff & 0xff0000) << 16) | ((aff & 0xff00) << 8) | (1ULL << (aff & 0xff));
  armcpu_ipi_selftest_sent = armcpu_ipi_selftest_sent + 1;
  if (gSpiIpi) {
    const int core = ml_get_cpu_number (static_cast<uint32_t> (aff));
    spiIpiSend (gDist, (core >= 0 ? static_cast<uint32_t> (core) : static_cast<uint32_t> (aff >> 8)) & ARMCPU_SMP_SLOT_MASK);
    return;
  }
  __asm__ volatile ("dsb ishst\n\tmsr icc_sgi1r_el1, %0\n\tisb" :: "r" (sgi) : "memory");
}

// ---- Platform sleep (boot-arg platform-sleep=1; ArmCpuSleep.h) ----
// XNU's sleep ends in ml_arm_sleep, whose non-Apple arm64_prepare_for_sleep is a WFI loop with no way back. The board XNU patch calls
// arm64_platform_sleep_hook there instead: a core other than the boot core goes off with PSCI CPU_OFF (it comes back through CPU_ON
// and the reset vector when the system wakes, as at boot); the boot core waits here with interrupts masked for one of the board's
// wake sources, then returns, and the patch resumes it through arm_init_cpu's wake path.
extern "C" int armcpu_sleep_register (const struct armcpu_sleep_board *board)
{
  if (!gSleepEnabled) { return KERN_NOT_SUPPORTED; }
  __atomic_store_n (&gSleepBoard, board, __ATOMIC_RELEASE);
  return 0;
}

// The board's tick suspend/resume for the deep wait (ArmCpuSleep.h): tick_suspend returns 0 when the tick is no longer needed (sheng: the
// hypervisor watchdog disabled), tick_resume undoes it after the wake.
extern "C" int armcpu_sleep_register_deep (int (*tick_suspend) (void), void (*tick_resume) (void))
{
  if (!gSleepEnabled) { return KERN_NOT_SUPPORTED; }
  gSleepTickResume = tick_resume;
  __atomic_store_n (&gSleepTickSuspend, tick_suspend, __ATOMIC_RELEASE);
  return 0;
}

// Asked once on the boot core, interrupts masked, the wake sources armed and the board prepared: nonzero ends the sleep before the wait.
// It closes the window between the system's decision to sleep and here, in which a driver's handler still takes the wake source's
// interrupt and nothing would be left pending to end the wait. Linux asks pm_wakeup_pending at the same point (suspend_enter).
extern "C" int armcpu_sleep_register_pending (int (*pending) (void))
{
  if (!gSleepEnabled) { return KERN_NOT_SUPPORTED; }
  __atomic_store_n (&gSleepPending, pending, __ATOMIC_RELEASE);
  return 0;
}

// The deep wait's power_state at run time (UniXNU-sheng kern.unixnu_sleep_psci), as platform-sleep-psci sets it at boot; 0 turns it
// off. Returns the state for a get, 0 for a set, -1 without platform sleep, -12 when the context cannot be allocated.
extern "C" int armcpu_sleep_psci_control (int set, uint32_t value)
{
  if (!gSleepEnabled) { return -1; }
  if (!set) { return static_cast<int> (__atomic_load_n (&gSleepPsciState, __ATOMIC_ACQUIRE)); }
  if (value != 0 && gSleepDeep == nullptr) {
    struct ArmcpuSleepDeepContext *context =
      static_cast<struct ArmcpuSleepDeepContext *> (IOMallocZero (sizeof (struct ArmcpuSleepDeepContext)));
    if (context == nullptr) { return -12; }
    gSleepDeep = context;
  }
  if (gSleepResetEntry == 0) {
    gSleepResetEntry = static_cast<uint64_t> (ml_static_vtop (reinterpret_cast<vm_offset_t> (LowResetVectorBase)));
  }
  __atomic_store_n (&gSleepPsciState, value, __ATOMIC_RELEASE);
  armcpu_sleep_deep[ArmcpuDeepState] = value;
  return 0;
}

// The wake-after time at run time, as platform-sleep-wake-after sets it at boot: the next sleeps end after this many seconds when nothing
// else ends them, 0 for no limit. Returns the previous value, -1 without platform sleep.
extern "C" int armcpu_sleep_wake_after (uint32_t seconds)
{
  if (!gSleepEnabled || seconds > 0x7fffffffU) { return -1; }
  return static_cast<int> (__atomic_exchange_n (&gSleepWakeAfterS, seconds, __ATOMIC_ACQ_REL));
}

// Before a deep wait: a shared state needs OS-initiated mode; without it the wait uses the core state. The other cores are off.
static uint32_t sleepEnterMode (uint32_t state)
{
  armcpu_sleep_osi_rc = 1;
  if (state == 0 || !armcpu_sleep_state_shared (state)) { return state; }
  const int32_t features = static_cast<int32_t> (psciCall (gSleepHvc, ARMCPU_PSCI_FN_FEATURES, ARMCPU_PSCI_FN_CPU_SUSPEND, 0, 0));
  int32_t rc = -1;
  if (features >= 0 && (features & ARMCPU_PSCI_FEATURE_OSI) != 0) {
    rc = static_cast<int32_t> (psciCall (gSleepHvc, ARMCPU_PSCI_FN_SET_SUSPEND_MODE, ARMCPU_PSCI_SUSPEND_MODE_OSI, 0, 0));
  }
  armcpu_sleep_osi_rc = rc;
  if (rc != 0) { return armcpu_sleep_state_core (state); }
  gSleepOsi = true;
  return state;
}

static void sleepLeaveMode (void)
{
  if (!gSleepOsi) { return; }
  gSleepOsi = false;
  (void)psciCall (gSleepHvc, ARMCPU_PSCI_FN_SET_SUSPEND_MODE, ARMCPU_PSCI_SUSPEND_MODE_PC, 0, 0);
}

static void cleanToMemory (const void *start, size_t length);

static void sleepCoreOff (void)
{
  uint64_t value = 2;   // timer masked
  __asm__ volatile ("msr cntv_ctl_el0, %0\n\tisb" :: "r" (value) : "memory");
  value = 0;
  __asm__ volatile ("msr icc_igrpen1_el1, %0\n\tdsb sy\n\tisb" :: "r" (value) : "memory");
  // PSCI 0.2 CPU_OFF. It returns only when it fails; the core then waits as XNU's own loop would.
  const int64_t rc = psciCall (gSleepHvc, 0x84000002ULL, 0, 0, 0);
  armcpu_sleep_last_cpu_off_rc = static_cast<int32_t> (rc);
  armcpu_sleep_stats.cpu_off_failures = armcpu_sleep_stats.cpu_off_failures + 1;
  __asm__ volatile ("msr daifset, #15" ::: "memory");
  for (;;) { __asm__ volatile ("dsb sy\n\twfi" ::: "memory"); }
}

static bool sleepIsWakeSource (const struct armcpu_sleep_board *board, uint32_t intid)
{
  for (uint32_t i = 0; board != nullptr && i < board->wake_spi_count; i++) {
    if (board->wake_spis[i] == intid) { return true; }
  }
  return false;
}

// The virtual timer while asleep: the next of the wake-after deadline and the board's tick, as an absolute CNTV_CVAL; off for neither.
static void sleepArmTimer (uint64_t at)
{
  uint64_t value = 2;   // masked, off
  if (at != ARMCPU_SLEEP_NEVER) {
    __asm__ volatile ("msr cntv_cval_el0, %0" :: "r" (at) : "memory");
    value = 1;          // enabled, not masked
  }
  __asm__ volatile ("msr cntv_ctl_el0, %0\n\tisb" :: "r" (value) : "memory");
}

// Acknowledges and ends the highest pending interrupt (EOImode 0: EOIR1 also deactivates it). A level line still asserted is pending
// again at once; the wait loop counts that towards a storm.
static void sleepAcknowledge (void)
{
  uint64_t id;
  __asm__ volatile ("mrs %0, icc_iar1_el1" : "=r" (id));
  id &= 0xffffff;
  if (id < 1020) { __asm__ volatile ("msr icc_eoir1_el1, %0\n\tisb" :: "r" (id) : "memory"); }
}

// The boot core, interrupts masked: only the board's enabled wake sources stay on at the distributor, and the CPU interface's Group 1 is
// on so that WFI ends on a pending one. A wake source the board accepts stays pending for its driver to take after the wake; every other
// interrupt is acknowledged and ended, and a line that keeps firing after the board turned it down (ARMCPU_SLEEP_STORM_LIMIT times in a
// row, each within a millisecond) is turned off for the rest of the sleep. The virtual timer carries the wake-after deadline and the
// board's ticks; when it fires, a wake source pending behind it (its PPI outranks device SPIs) is asked about first. With no wake
// source enabled and no wake-after deadline, nothing could end the wait, so it returns at once.
static void sleepBootWait (void)
{
  volatile struct armcpu_sleep_stats &st = armcpu_sleep_stats;
  __asm__ volatile ("msr daifset, #15" ::: "memory");
  const struct armcpu_sleep_board *board = __atomic_load_n (&gSleepBoard, __ATOMIC_ACQUIRE);
  st.phase = 2;
  if (gDist == 0) {
    st.unarmed = st.unarmed + 1;
    st.last_reason = ArmcpuWakeNone;
    st.phase = 5;
    return;
  }
  const unsigned lines = ((read32 (gDist, 4) & 31) + 1) * 32;
  const unsigned words = lines / 32 < ARMCPU_SLEEP_SPI_WORDS ? lines / 32 : ARMCPU_SLEEP_SPI_WORDS;
  uint32_t saved[ARMCPU_SLEEP_SPI_WORDS] = {}, keep[ARMCPU_SLEEP_SPI_WORDS];
  for (unsigned w = 1; w < words; w++) { saved[w] = read32 (gDist, 0x100 + 4 * w); }
  armcpu_sleep_keep (saved, board != nullptr ? board->wake_spis : nullptr, board != nullptr ? board->wake_spi_count : 0, keep);
  const uint64_t start = counter ();
  const uint64_t wakeAt = armcpu_sleep_deadline (start, __atomic_load_n (&gSleepWakeAfterS, __ATOMIC_ACQUIRE), gCounterHz);
  if (!armcpu_sleep_armed (keep) && wakeAt == ARMCPU_SLEEP_NEVER) {
    st.unarmed = st.unarmed + 1;
    st.last_reason = ArmcpuWakeNone;
    st.phase = 5;
    return;
  }
  const uint64_t tickTicks = board != nullptr && board->tick != nullptr && board->tick_s != 0 ? uint64_t (board->tick_s) * gCounterHz : 0;
  uint64_t tickAt = tickTicks != 0 ? start + tickTicks : ARMCPU_SLEEP_NEVER;
  // Deep wait: the board's tick suspended first (a tick left on would make every ping a full wake after a power-down).
  bool tickSuspended = false;
  uint32_t deepState = 0;
  if (gSleepPsciState != 0) {
    int (*suspendTick) (void) = __atomic_load_n (&gSleepTickSuspend, __ATOMIC_ACQUIRE);
    if (tickTicks != 0 && suspendTick != nullptr && suspendTick () == 0) {
      tickSuspended = true;
      tickAt = ARMCPU_SLEEP_NEVER;
    }
    deepState = armcpu_sleep_deep_state (gSleepPsciState, gSleepResetEntry, tickTicks != 0 ? 1 : 0, tickSuspended ? 1 : 0);
    if (deepState == 0) { armcpu_sleep_deep[ArmcpuDeepTickRefused] = armcpu_sleep_deep[ArmcpuDeepTickRefused] + 1; }
    deepState = sleepEnterMode (deepState);
    cleanToMemory (LowResetVectorBase, 0x10000);
    cleanToMemory (ResetHandlerData, 0x1000);
    cleanToMemory (const_boot_args, 0x1000);
  }
  for (unsigned w = 1; w < words; w++) { write32 (gDist, 0x180 + 4 * w, 0xffffffff); }
  (void)waitClear (gDist, 0, 1U << 31);
  // Secondary cores are powered off during platform sleep; route registered SPIs to the boot core so wake sources reach WFI,
  // and clear non-boot online bits so secondary wake restores P-core routes once all cores return.
  if (gSpiCpuArg != 0 && __atomic_load_n (&gSmpSpiReady, __ATOMIC_ACQUIRE) != 0) {
    __atomic_store_n (&gCoreOnlineMask, 1U << (gBootLogicalId & ARMCPU_SMP_SLOT_MASK), __ATOMIC_RELEASE);
    const uint32_t used = __atomic_load_n (&gSpiUsed, __ATOMIC_ACQUIRE);
    for (uint32_t slot = 0; slot < used; slot++) {
      write64 (gDist, 0x6000 + 8 * gSpi[slot].id, gBootAffinity);
    }
    __asm__ volatile ("dsb sy" ::: "memory");
    __atomic_store_n (&gSpiSleepPendingRestore, 1U, __ATOMIC_RELEASE);
  }
  for (unsigned w = 1; w < words; w++) { if (keep[w] != 0) { write32 (gDist, 0x100 + 4 * w, keep[w]); } }
  if (board != nullptr && board->prepare != nullptr) { board->prepare (); }
  sleepArmTimer (armcpu_sleep_next (wakeAt, tickAt));
  uint64_t value = 1;
  __asm__ volatile ("msr icc_igrpen1_el1, %0\n\tdsb sy\n\tisb" :: "r" (value) : "memory");
  st.phase = 3;
  struct armcpu_sleep_storm storm = {};
  uint32_t intid = ARMCPU_SLEEP_SPURIOUS;
  enum armcpu_wake_reason reason = ArmcpuWakeNone;
  int (*pendingEvent) (void) = __atomic_load_n (&gSleepPending, __ATOMIC_ACQUIRE);
  if (pendingEvent != nullptr && pendingEvent () != 0) { reason = ArmcpuWakePending; }
  while (reason == ArmcpuWakeNone) {
    if (deepState != 0) {
      // What sleepDeepFinish needs if this call does not come back here (the core powered down and woke through the reset vector).
      memcpy (gSleepDeep->saved, saved, sizeof (saved));
      memcpy (gSleepDeep->keep, keep, sizeof (keep));
      gSleepDeep->words = words;
      gSleepDeep->start = start;
      gSleepDeep->tickSuspended = tickSuspended;
      __atomic_store_n (&gSleepDeepPending, 1U, __ATOMIC_RELEASE);
      armcpu_sleep_deep[ArmcpuDeepAttempts] = armcpu_sleep_deep[ArmcpuDeepAttempts] + 1;
      cleanToMemory (gSleepDeep, sizeof (*gSleepDeep));
      cleanToMemory (const_cast<const uint32_t *> (&gSleepDeepPending), sizeof (gSleepDeepPending));
      cleanToMemory (const_cast<const uint32_t *> (armcpu_sleep_deep), sizeof (armcpu_sleep_deep));
      const int64_t rc = psciCall (gSleepHvc, ARMCPU_PSCI_FN_CPU_SUSPEND, deepState, gSleepResetEntry, 0);
      __atomic_store_n (&gSleepDeepPending, 0U, __ATOMIC_RELEASE);
      armcpu_sleep_deep[ArmcpuDeepInline] = armcpu_sleep_deep[ArmcpuDeepInline] + 1;
      armcpu_sleep_deep[ArmcpuDeepLastRc] = static_cast<uint32_t> (rc);
      if (rc < 0) { armcpu_sleep_deep[ArmcpuDeepErrors] = armcpu_sleep_deep[ArmcpuDeepErrors] + 1; }
      deepState = armcpu_sleep_deep_after_inline (deepState, rc);
      __asm__ volatile ("isb" ::: "memory");
    } else {
      __asm__ volatile ("dsb sy\n\twfi\n\tisb" ::: "memory");
    }
    uint64_t hppir;
    __asm__ volatile ("mrs %0, icc_hppir1_el1" : "=r" (hppir));
    intid = static_cast<uint32_t> (hppir & 0xffffff);
    if (intid >= 1020) { continue; }
    if (intid == kVirtualTimerPpi) {
      uint32_t pending[ARMCPU_SLEEP_SPI_WORDS] = {};
      for (unsigned w = 1; w < words; w++) { pending[w] = read32 (gDist, 0x200 + 4 * w); }   // ISPENDR
      const uint32_t source = armcpu_sleep_pending_source (pending, keep);
      if (source != ARMCPU_SLEEP_SPURIOUS && board != nullptr && board->should_wake != nullptr && board->should_wake (source)) {
        intid = source;
        reason = ArmcpuWakeSource;
        break;
      }
      const enum armcpu_timer_event event = armcpu_sleep_timer (counter (), wakeAt, &tickAt, tickTicks);
      if (event == ArmcpuTimerTick) {
        board->tick ();
        st.ticks = st.ticks + 1;
      }
      sleepArmTimer (event == ArmcpuTimerWake ? ARMCPU_SLEEP_NEVER : armcpu_sleep_next (wakeAt, tickAt));   // the line drops
      sleepAcknowledge ();
      if (event == ArmcpuTimerWake) {
        reason = ArmcpuWakeTimer;
        break;
      }
      continue;
    }
    int says = 0;
    if (board != nullptr && board->should_wake != nullptr && sleepIsWakeSource (board, intid)) { says = board->should_wake (intid); }
    reason = armcpu_sleep_decide (intid, says, ARMCPU_SLEEP_NO_TIMER);
    if (reason != ArmcpuWakeNone) { break; }
    sleepAcknowledge ();
    st.spurious = st.spurious + 1;
    if (!armcpu_sleep_storm (&storm, intid, counter (), gCounterHz / 1000)) { continue; }
    const uint32_t bit = 1U << (intid % 32);
    if (intid >= 32 && (keep[intid / 32] & bit) != 0) {
      keep[intid / 32] &= ~bit;
      write32 (gDist, 0x180 + 4 * (intid / 32), bit);   // ICENABLER: off until the enables are put back
      (void)waitClear (gDist, 0, 1U << 31);
      st.masked = st.masked + 1;
      if (armcpu_sleep_armed (keep) || wakeAt != ARMCPU_SLEEP_NEVER) { continue; }
    }
    reason = ArmcpuWakeStorm;   // nothing left to wake the system, or a line this wait cannot turn off
    break;
  }
  st.phase = 4;
  sleepLeaveMode ();
  value = 0;
  __asm__ volatile ("msr icc_igrpen1_el1, %0\n\tdsb sy\n\tisb" :: "r" (value) : "memory");
  sleepArmTimer (ARMCPU_SLEEP_NEVER);
  if (board != nullptr && board->restore != nullptr) { board->restore (); }
  for (unsigned w = 1; w < words; w++) { write32 (gDist, 0x180 + 4 * w, 0xffffffff); }
  (void)waitClear (gDist, 0, 1U << 31);
  for (unsigned w = 1; w < words; w++) { if (saved[w] != 0) { write32 (gDist, 0x100 + 4 * w, saved[w]); } }
  st.last_intid = intid;
  st.last_reason = reason;
  st.asleep_ticks = counter () - start;
  st.entries = st.entries + 1;
  if (tickSuspended) {
    void (*resumeTick) (void) = __atomic_load_n (&gSleepTickResume, __ATOMIC_ACQUIRE);
    if (resumeTick != nullptr) { resumeTick (); }
  }
  st.phase = 5;
}

// The boot core back from a deep wait's power-down (arm_init_cpu's wake path, from initCPU): what sleepBootWait does after its loop, with
// the wake source read from the distributor's pending bits, then the redistributor and CPU interface as after a runtime PSCI power-down.
void ArmCpu::sleepDeepFinish (void)
{
  volatile struct armcpu_sleep_stats &st = armcpu_sleep_stats;
  const struct armcpu_sleep_board *board = __atomic_load_n (&gSleepBoard, __ATOMIC_ACQUIRE);
  st.phase = 4;
  sleepLeaveMode ();
  armcpu_sleep_deep[ArmcpuDeepPowerdowns] = armcpu_sleep_deep[ArmcpuDeepPowerdowns] + 1;
  sleepArmTimer (ARMCPU_SLEEP_NEVER);
  const unsigned words = gSleepDeep->words < ARMCPU_SLEEP_SPI_WORDS ? gSleepDeep->words : ARMCPU_SLEEP_SPI_WORDS;
  uint32_t pending[ARMCPU_SLEEP_SPI_WORDS] = {};
  for (unsigned w = 1; w < words; w++) { pending[w] = read32 (gDist, 0x200 + 4 * w); }   // ISPENDR
  const uint32_t source = armcpu_sleep_pending_source (pending, gSleepDeep->keep);
  armcpu_sleep_deep[ArmcpuDeepLastSource] = source;
  // The board records its wake source (and clears a lid edge it turns down); the system is awake either way.
  if (source != ARMCPU_SLEEP_SPURIOUS && board != nullptr && board->should_wake != nullptr) { (void)board->should_wake (source); }
  if (board != nullptr && board->restore != nullptr) { board->restore (); }
  for (unsigned w = 1; w < words; w++) { write32 (gDist, 0x180 + 4 * w, 0xffffffff); }
  (void)waitClear (gDist, 0, 1U << 31);
  for (unsigned w = 1; w < words; w++) { if (gSleepDeep->saved[w] != 0) { write32 (gDist, 0x100 + 4 * w, gSleepDeep->saved[w]); } }
  uint64_t rewakes = 0;
  restoreGicAfterPowerdown (&rewakes);
  st.last_intid = source;
  st.last_reason = ArmcpuWakePowerdown;
  st.asleep_ticks = counter () - gSleepDeep->start;
  st.entries = st.entries + 1;
  if (gSleepDeep->tickSuspended) {
    void (*resumeTick) (void) = __atomic_load_n (&gSleepTickResume, __ATOMIC_ACQUIRE);
    if (resumeTick != nullptr) { resumeTick (); }
  }
  st.phase = 5;
}

static void armcpuPlatformSleep (boolean_t bootCpu)
{
  if (!bootCpu) { sleepCoreOff (); }
  armcpu_sleep_stats.phase = 1;
  sleepBootWait ();
}

void ArmCpu::enableCPUTimeBase (bool enabled)
{
  uint64_t value = enabled ? 1 : 2;
  __asm__ volatile ("msr cntv_ctl_el0, %0\n\tisb" :: "r" (value) : "memory");
}

void ArmCpu::quiesceCPU (void)
{
  armcpu_quiesce_calls=armcpu_quiesce_calls+1;
  // System sleep: XNU's cpu_sleep (no USE_APPLEARMSMP on this kernel) only calls this, and a return is a "zombie processor" panic.
  // ml_arm_sleep takes the core to the platform hook above; the boot core comes back through arm_init_cpu, never here.
  if (gSleepEnabled && ml_is_quiescing ()) {
    enableCPUTimeBase (false);
    ml_arm_sleep ();
  }
  if(diagnosePower)panic("ArmCpu: unsupported quiesce requested before timer/GIC disable caller=%p halt=%u timer=%llu phase=%u",__builtin_return_address(0),armcpu_halt_calls,armcpu_timer_interrupts,armcpu_irq_phase);
  enableCPUTimeBase (false);
  uint64_t value = 0;
  __asm__ volatile ("msr icc_igrpen1_el1, %0\n\tdsb sy\n\tisb" :: "r" (value) : "memory");
}

// IOCPUSleepKernel, its only caller, calls this on the boot core for every core in turn before processor_sleep() takes that core
// down from its own context (cpu_sleep → quiesceCPU): only the state is recorded here.
void ArmCpu::haltCPU (void)
{
  armcpu_halt_calls=armcpu_halt_calls+1;
  setCPUState (kIOCPUStateStopped);
}

// The new core runs with its MMU and caches off until start_cpu enables them, so it reads the reset vector, ResetHandlerData
// and the boot arguments from memory. Write those lines back to the point of coherency first: on this SoC the boot CPU's
// dirty cache lines are not guaranteed to be visible to a core with caches off (XNU only flushes the per-CPU data).
static void cleanToMemory (const void *start, size_t length)
{
  uint64_t ctr;
  __asm__ volatile ("mrs %0, ctr_el0" : "=r" (ctr));
  uintptr_t line = static_cast<uintptr_t> (4) << ((ctr >> 16) & 15);
  uintptr_t address = reinterpret_cast<uintptr_t> (start) & ~(line - 1), end = reinterpret_cast<uintptr_t> (start) + length;
  for (; address < end; address += line) { __asm__ volatile ("dc civac, %0" :: "r" (address) : "memory"); }
  __asm__ volatile ("dsb sy\n\tisb" ::: "memory");
}

kern_return_t ArmCpu::startCPU (vm_offset_t, vm_offset_t)
{
  if (!secondary) { return KERN_NOT_SUPPORTED; }
  bool hvc = false;
  if (!psciConduit (&hvc)) { armcpu_smp_psci_rc[logicalId] = -1001; return KERN_NOT_SUPPORTED; }
  armcpu_smp_conduit = hvc ? 2 : 1;
  static volatile uint32_t asked = 0;
  if ((gStats || gPsciIdleInstalled) && __atomic_exchange_n (&asked, 1U, __ATOMIC_ACQ_REL) == 0) {
    // What the firmware offers for idle. These calls change no state: PSCI_VERSION, then from PSCI 1.0 on PSCI_FEATURES of the SMC64
    // CPU_SUSPEND and of PSCI_SET_SUSPEND_MODE.
    // PSCI_VERSION is a 32-bit call: its answer is the low half of x0, and a negative one is an error.
    const int32_t version = static_cast<int32_t> (psciCall (hvc, 0x84000000ULL, 0, 0, 0));
    armcpu_psci[1] = version;
    armcpu_psci[0] = 1;
    if (version >= 0x10000) {
      armcpu_psci[2] = static_cast<int32_t> (psciCall (hvc, 0x8400000aULL, 0xc4000001ULL, 0, 0));
      armcpu_psci[3] = static_cast<int32_t> (psciCall (hvc, 0x8400000aULL, 0x8400000fULL, 0, 0));
      armcpu_psci[0] = 2;
    }
  }
  // PSCI 0.2 CPU_ON (SMC64 function id); the entry point is the kernel's physical reset vector page, whose reset
  // code selects this core's cpu_data entry by MPIDR affinity. The context id is unused by that code.
  uint64_t entry = static_cast<uint64_t> (ml_static_vtop (reinterpret_cast<vm_offset_t> (LowResetVectorBase)));
  cleanToMemory (LowResetVectorBase, 0x10000);   // reset vector, start_cpu and the code up to the MMU enable
  cleanToMemory (ResetHandlerData, 0x1000);
  cleanToMemory (const_boot_args, 0x1000);
  armcpu_smp_step[logicalId] = 4;
  int64_t result = psciCall (hvc, 0xc4000003ULL, affinity & 0xff00ffffffULL, entry, 0);
  armcpu_smp_psci_rc[logicalId] = static_cast<int32_t> (result);
  if (result != 0) {
    printf ("ArmCpu: PSCI CPU_ON failed for CPU %u (MPIDR 0x%llx): rc=%lld\n",
            logicalId, static_cast<unsigned long long> (affinity & 0xff00ffffffULL), static_cast<long long> (result));
  }
  return result == 0 ? KERN_SUCCESS : KERN_FAILURE;
}

const OSSymbol *ArmCpu::getCPUName (void)
{
  return cpuName;
}

// Readback after configuration: bit 0 group 1, bit 1 enabled, bit 2 edge, bits 8..15 priority; IROUTER separately.
static IOReturn spiAttachUnlocked (uint32_t intid, bool edge, void (*handler) (void *), void *context,
                                   uint32_t *readback, uint64_t *router)
{
  if (gDist == 0 || armcpu_gic_ready == 0 || handler == nullptr) { return kIOReturnNotReady; }
  const unsigned interrupts = ((read32 (gDist, 4) & 31) + 1) * 32;
  if (intid < 32 || intid >= 1020 || intid >= interrupts) { return kIOReturnBadArgument; }
  const uint32_t used = __atomic_load_n (&gSpiUsed, __ATOMIC_ACQUIRE);
  for (uint32_t slot = 0; slot < used; slot++) {
    if (gSpi[slot].id == intid) { return kIOReturnExclusiveAccess; }
  }
  if (used >= ARMCPU_SPI_SLOTS) { return kIOReturnNoResources; }
  const uint32_t word = (intid / 32) * 4, bit = 1U << (intid % 32);
  write32 (gDist, 0x180 + word, bit); // ICENABLER while it is reconfigured
  if (!waitClear (gDist, 0, 1U << 31)) { return kIOReturnTimeout; }
  write32 (gDist, 0x80 + word, read32 (gDist, 0x80 + word) | bit); // IGROUPR: group 1 (RAZ/WI if secure owns it)
  write8 (gDist, 0x400 + intid, 0xa0);
  const unsigned cfg = 0xc00 + (intid / 16) * 4, shift = (intid % 16) * 2 + 1;
  write32 (gDist, cfg, (read32 (gDist, cfg) & ~(1U << shift)) | ((edge ? 1U : 0U) << shift));
  const uint64_t targetAffinity = (__atomic_load_n (&gSmpSpiReady, __ATOMIC_ACQUIRE) != 0 && gSpiCpuArg != 0)
                                    ? spiSelectAffinity (gSpiRrCursor++, nullptr)
                                    : gBootAffinity;
  const uint64_t liveAffinity = __atomic_load_n (&gSpiParkedToBoot, __ATOMIC_ACQUIRE) != 0 ? gBootAffinity : targetAffinity;
  write64 (gDist, 0x6000 + 8 * intid, liveAffinity);
  gSpi[used] = {intid, handler, context, 0, targetAffinity};
  __atomic_store_n (&gSpiUsed, used + 1, __ATOMIC_RELEASE);
  __atomic_fetch_or (&gSpiRoutes[intid], 1U << used, __ATOMIC_RELEASE);
  if (targetAffinity != gBootAffinity) { armcpu_spi_retargeted = armcpu_spi_retargeted + 1; }
  __asm__ volatile ("dsb sy" ::: "memory");
  write32 (gDist, 0x100 + word, bit); // ISENABLER
  if (readback != nullptr) {
    *readback = ((read32 (gDist, 0x80 + word) & bit) ? 1U : 0U) | ((read32 (gDist, 0x100 + word) & bit) ? 2U : 0U) |
                (((read32 (gDist, cfg) >> shift) & 1U) << 2) |
                (static_cast<uint32_t> (read8 (gDist, 0x400 + intid)) << 8);
  }
  if (router != nullptr) { *router = read64 (gDist, 0x6000 + 8 * intid); }
  return kIOReturnSuccess;
}

extern "C" IOReturn armcpu_spi_attach (uint32_t intid, bool edge, void (*handler) (void *), void *context,
                                       uint32_t *readback, uint64_t *router)
{
  IOLock *lock = spiRegistrationLock ();
  if (lock == nullptr) { return kIOReturnNoResources; }
  IOLockLock (lock);
  IOReturn result = spiAttachUnlocked (intid, edge, handler, context, readback, router);
  IOLockUnlock (lock); return result;
}

// Level summary sources acknowledge their own pin/peripheral status. Keep all
// handlers until platform shutdown, so IRQ dispatch needs no locks or allocation.
extern "C" IOReturn armcpu_spi_share (uint32_t intid, void (*handler) (void *), void *context)
{
  if (gDist == 0 || !armcpu_gic_ready || handler == nullptr || intid < 32 || intid >= 1020) { return kIOReturnBadArgument; }
  IOLock *lock = spiRegistrationLock ();
  if (lock == nullptr) { return kIOReturnNoResources; }
  IOLockLock (lock);
  const uint32_t used = __atomic_load_n (&gSpiUsed, __ATOMIC_ACQUIRE);
  bool found = false; IOReturn result = kIOReturnSuccess;
  for (uint32_t slot = 0; slot < used; ++slot) {
    if (gSpi[slot].id != intid) { continue; }
    found = true;
    if (gSpi[slot].handler == handler && gSpi[slot].context == context) { IOLockUnlock (lock); return kIOReturnSuccess; }
  }
  if (!found) { result = spiAttachUnlocked (intid, false, handler, context, nullptr, nullptr); }
  else if (read32 (gDist, 0xc00 + (intid / 16) * 4) & (2U << ((intid % 16) * 2))) { result = kIOReturnBadArgument; }
  else if (used >= ARMCPU_SPI_SLOTS) { result = kIOReturnNoResources; }
  else {
    uint64_t existingTarget = gBootAffinity;
    for (uint32_t slot = 0; slot < used; ++slot) {
      if (gSpi[slot].id == intid) { existingTarget = gSpi[slot].targetAffinity; break; }
    }
    gSpi[used] = {intid, handler, context, 0, existingTarget};
    __atomic_store_n (&gSpiUsed, used + 1, __ATOMIC_RELEASE);
    __atomic_fetch_or (&gSpiRoutes[intid], 1U << used, __ATOMIC_RELEASE);
  }
  IOLockUnlock (lock); return result;
}

// Usable from primary IRQ context; no lock, allocation or serial-engine access.
extern "C" IOReturn armcpu_spi_mask (uint32_t intid, bool masked)
{
  if (!gDist || !armcpu_gic_ready || intid < 32 || intid >= 1020) { return kIOReturnNotReady; }
  if (!__atomic_load_n (&gSpiRoutes[intid], __ATOMIC_ACQUIRE)) { return kIOReturnNotFound; }
  write32 (gDist, (masked ? 0x180U : 0x100U) + (intid / 32) * 4, 1U << (intid % 32));
  __asm__ volatile ("dsb sy" ::: "memory");
  return kIOReturnSuccess;
}

extern "C" uint64_t armcpu_spi_count (uint32_t intid)
{
  const uint32_t used = __atomic_load_n (&gSpiUsed, __ATOMIC_ACQUIRE);
  for (uint32_t slot = 0; slot < used; slot++) {
    if (gSpi[slot].id == intid) { return gSpi[slot].count; }
  }
  return 0;
}

// One text row of the statistics for a board log. Row 0, always there: the IPI totals, whether the scheduler got
// ml_cpu_init_completed, the idle latency the cores are registered with, and the firmware's PSCI answers. With diag=1 one more row
// per registered core follows, each list in the order of the ranges of ArmCpuCoreStats:
//   idle n= periods, ms= time in them | woken by timer, IPI, device interrupt, none
//   ipi out= sent, def= asked deferred, can= cancel requests, ns= mean and longest send
//   in awake / in idle: IPIs by the delay from the send to the handler, us= the longest
// and after those one row per registered core with its timer interrupts by the delay after their deadline, us= the longest.
// Returns the row's length, 0 past the last row.
extern "C" unsigned armcpu_stats_row (unsigned index, char *row, unsigned size)
{
  if (row == nullptr || size == 0) { return 0; }
  const uint32_t seen = __atomic_load_n (&gCoreSeen, __ATOMIC_ACQUIRE);
  if (index == 0) {
    // Sums of the per-core counters, each written by its own core only. armcpu_ipi_sent and armcpu_ipi_interrupts are shared by
    // all cores without a lock and lose counts.
    uint64_t sent = 0, taken = 0, deferred = 0, cancelled = 0;
    for (unsigned c = 0; c < ARMCPU_SMP_SLOTS; c++) {
      sent += gCore[c].sent; taken += armcpu_core_sgi[c]; deferred += gCore[c].sentDeferred; cancelled += gCore[c].cancelled;
    }
    snprintf (row, size, "[cpu wake] ipi sent=%llu taken=%llu deferred=%llu cancel=%llu | sched init completed=%u | idle latency us=%u | spi_mask=0x%x moved=%u | psci ",
              static_cast<unsigned long long> (sent), static_cast<unsigned long long> (taken),
              static_cast<unsigned long long> (deferred), static_cast<unsigned long long> (cancelled), armcpu_cpu_init_completed,
              gIdleLatencyNs / 1000U, armcpu_spi_target_mask, armcpu_spi_retargeted);
    const unsigned n = static_cast<unsigned> (strnlen (row, size));
    if (n + 1 < size) {
      if (armcpu_psci[0] == 0) {
        snprintf (row + n, size - n, "not asked");
      } else if (armcpu_psci[0] == 1) {
        snprintf (row + n, size - n, "version=%x", static_cast<uint32_t> (armcpu_psci[1]));
      } else {
        snprintf (row + n, size - n, "version=%x suspend=%d mode=%d", static_cast<uint32_t> (armcpu_psci[1]), armcpu_psci[2], armcpu_psci[3]);
      }
    }
    const uint64_t storms = __atomic_load_n (&armcpu_spi_storm_count, __ATOMIC_ACQUIRE);
    if (storms != 0) {
      const unsigned m = static_cast<unsigned> (strnlen (row, size));
      if (m + 1 < size) {
        snprintf (row + m, size - m, " | spi_storm=%llu(id=%u)",
                  static_cast<unsigned long long> (storms),
                  __atomic_load_n (&armcpu_spi_storm_id, __ATOMIC_RELAXED));
      }
    }
    return static_cast<unsigned> (strnlen (row, size));
  }
  if (index == 1) {
    uint64_t att = 0, pd = 0, inl = 0, err = 0, mig = 0, skt = 0, sks = 0, gicr = 0, lpm[4] = {};
    uint64_t pdCpu[ARMCPU_SMP_SLOTS] = {};
    uint64_t dbgWakes = 0, dbgTimeouts = 0, dbgSkips = 0, dbgMost = 0;
    int32_t lastErr = 0;
    if (gPsciCore != nullptr) {
      for (unsigned c = 0; c < ARMCPU_SMP_SLOTS; c++) {
        dbgWakes += __atomic_load_n (&gPsciCore[c].dbg_wakes, __ATOMIC_RELAXED);
        dbgTimeouts += __atomic_load_n (&gPsciCore[c].dbg_timeouts, __ATOMIC_RELAXED);
        dbgSkips += gPsciCore[c].dbg_skips;
        const uint64_t most = __atomic_load_n (&gPsciCore[c].dbg_wait_most, __ATOMIC_RELAXED);
        if (most > dbgMost) { dbgMost = most; }
        att += gPsciCore[c].attempts;
        pd += gPsciCore[c].powerdowns;
        pdCpu[c] = gPsciCore[c].powerdowns;
        inl += gPsciCore[c].inline_ret;
        err += gPsciCore[c].errors;
        mig += gPsciCore[c].migrated;
        skt += gPsciCore[c].skip_timer;
        sks += gPsciCore[c].skip_short;
        lpm[0] += gPsciCore[c].lpm.periods;
        lpm[1] += gPsciCore[c].lpm.busy;
        lpm[2] += gPsciCore[c].lpm.residency;
        lpm[3] += gPsciCore[c].lpm.predicted;
        gicr += gPsciCore[c].gicr_rewakes;
        if (gPsciCore[c].last_err != 0) { lastErr = gPsciCore[c].last_err; }
      }
    }
    unsigned pdCount = 8;
    for (unsigned c = 8; c < ARMCPU_SMP_SLOTS; c++) {
      if ((seen & (1U << c)) != 0 || pdCpu[c] != 0) { pdCount = c + 1; }
    }
    snprintf (row, size,
              "[cpu psci] mode=%u ready=%u park=0x%x entry=0x%llx att=%llu pd=%llu inl=%llu err=%llu last=%d mig=%llu skt=%llu sks=%llu gicr=%llu | pd_cpu=",
              __atomic_load_n (&gPsciIdleMode, __ATOMIC_RELAXED),
              __atomic_load_n (&gPsciIdleReady, __ATOMIC_RELAXED),
              __atomic_load_n (&gPsciParkedMask, __ATOMIC_RELAXED),
              static_cast<unsigned long long> (gPsciResetEntry),
              static_cast<unsigned long long> (att), static_cast<unsigned long long> (pd),
              static_cast<unsigned long long> (inl), static_cast<unsigned long long> (err), lastErr,
              static_cast<unsigned long long> (mig), static_cast<unsigned long long> (skt),
              static_cast<unsigned long long> (sks), static_cast<unsigned long long> (gicr));
    unsigned n = static_cast<unsigned> (strnlen (row, size));
    for (unsigned c = 0; c < pdCount && n + 1 < size; c++) {
      snprintf (row + n, size - n, "%s%llu", c != 0 ? "/" : "", static_cast<unsigned long long> (pdCpu[c]));
      n = static_cast<unsigned> (strnlen (row, size));
    }
    if (n + 1 < size) {
      snprintf (row + n, size - n, " | dbg wake=%llu to=%llu skip=%llu most_us=%llu",
                static_cast<unsigned long long> (dbgWakes), static_cast<unsigned long long> (dbgTimeouts),
                static_cast<unsigned long long> (dbgSkips),
                static_cast<unsigned long long> (gCounterHz != 0 ? dbgMost * 1000000ULL / gCounterHz : 0));
    }
    n = static_cast<unsigned> (strnlen (row, size));
    if (lpm[0] != 0 && n + 1 < size) {
      snprintf (row + n, size - n, " | lpm n=%llu busy=%llu timer=%llu pred=%llu", static_cast<unsigned long long> (lpm[0]),
                static_cast<unsigned long long> (lpm[1]), static_cast<unsigned long long> (lpm[2]),
                static_cast<unsigned long long> (lpm[3]));
    }
    return static_cast<unsigned> (strnlen (row, size));
  }
  if (!gStats) { return 0; }
  --index;
  const unsigned cores = static_cast<unsigned> (__builtin_popcount (seen));
  const bool timerRow = index > cores;
  if (timerRow) { index -= cores; }
  unsigned cpu = ARMCPU_SMP_SLOTS;
  for (unsigned c = 0, at = 0; c < ARMCPU_SMP_SLOTS; c++) {
    if ((seen & (1U << c)) != 0 && ++at == index) { cpu = c; break; }
  }
  if (cpu == ARMCPU_SMP_SLOTS) { return 0; }
  const ArmCpuCoreStats &core = gCore[cpu];
  const uint64_t hz = gCounterHz;
  if (timerRow) {
    snprintf (row, size, "[cpu%u timer] late awake %u/%u/%u/%u us=%llu | late in idle %u/%u/%u/%u us=%llu", cpu,
              core.timerLate[0][0], core.timerLate[0][1], core.timerLate[0][2], core.timerLate[0][3],
              static_cast<unsigned long long> (core.timerLateMost[0] * 1000000ULL / hz),
              core.timerLate[1][0], core.timerLate[1][1], core.timerLate[1][2], core.timerLate[1][3],
              static_cast<unsigned long long> (core.timerLateMost[1] * 1000000ULL / hz));
    return static_cast<unsigned> (strnlen (row, size));
  }
  const uint32_t sent = core.sent, timed = core.sendsTimed;
  snprintf (row, size, "[cpu%u] idle n=%u/%u/%u/%u ms=%llu/%llu/%llu/%llu woke t=%u i=%u d=%u n=%u | irq t=%u i=%u d=%u | ipi out=%u def=%u can=%u "
            "ns=%llu/%llu | in awake %u/%u/%u/%u us=%llu | in idle %u/%u/%u/%u us=%llu",
            cpu, core.idlePeriods[0], core.idlePeriods[1], core.idlePeriods[2], core.idlePeriods[3],
            static_cast<unsigned long long> (core.idleTicks[0] * 1000 / hz), static_cast<unsigned long long> (core.idleTicks[1] * 1000 / hz),
            static_cast<unsigned long long> (core.idleTicks[2] * 1000 / hz), static_cast<unsigned long long> (core.idleTicks[3] * 1000 / hz),
            core.wokenBy[0], core.wokenBy[1], core.wokenBy[2], core.wokenBy[3],
            armcpu_core_timer[cpu], armcpu_core_sgi[cpu], core.deviceInterrupts, sent, core.sentDeferred, core.cancelled,
            static_cast<unsigned long long> (timed != 0 ? core.sendTicks * 1000ULL / timed * 1000000ULL / hz : 0),
            static_cast<unsigned long long> (core.sendMost * 1000000000ULL / hz),
            core.taken[0][0], core.taken[0][1], core.taken[0][2], core.taken[0][3],
            static_cast<unsigned long long> (core.takenMost[0] * 1000000ULL / hz),
            core.taken[1][0], core.taken[1][1], core.taken[1][2], core.taken[1][3],
            static_cast<unsigned long long> (core.takenMost[1] * 1000000ULL / hz));
  return static_cast<unsigned> (strnlen (row, size));
}
