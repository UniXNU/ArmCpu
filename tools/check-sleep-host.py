#!/usr/bin/env python3
"""Host tests of the platform sleep logic (tests/armcpu_sleep_host.c, ArmCpuSleep.h)."""
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

with tempfile.TemporaryDirectory() as tmp:
    exe = Path(tmp) / 'armcpu-sleep-host'
    build = subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-O1', '-g', '-fsanitize=address,undefined',
                            str(ROOT / 'tests/armcpu_sleep_host.c'), '-o', str(exe)], capture_output=True, text=True)
    if build.returncode != 0:
        sys.stderr.write(build.stderr)
        raise SystemExit('FAIL: platform sleep host tests (build)')
    result = subprocess.run([str(exe)], capture_output=True, text=True)
sys.stderr.write(result.stderr)
if result.returncode != 0:
    raise SystemExit('FAIL: platform sleep host tests')
print(result.stdout.strip())
armcpu = (ROOT / 'ArmCpu.cpp').read_text()
wait_fn = armcpu[armcpu.index('static void sleepBootWait (void)'):armcpu.index('void ArmCpu::sleepDeepFinish (void)')]
suspend_at = wait_fn.index('ARMCPU_PSCI_FN_CPU_SUSPEND')
before_suspend = wait_fn[:suspend_at]
for req in ('cleanToMemory (LowResetVectorBase, 0x10000);',
            'cleanToMemory (ResetHandlerData, 0x1000);',
            'cleanToMemory (const_boot_args, 0x1000);',
            'cleanToMemory (gSleepDeep, sizeof (*gSleepDeep));',
            'cleanToMemory (const_cast<const uint32_t *> (&gSleepDeepPending), sizeof (gSleepDeepPending));',
            'cleanToMemory (const_cast<const uint32_t *> (armcpu_sleep_deep), sizeof (armcpu_sleep_deep));'):
    if req not in before_suspend:
        raise SystemExit(f'FAIL: sleepBootWait missing PoC clean before CPU_SUSPEND: {req!r}')
print('PASS: platform sleep host tests')
