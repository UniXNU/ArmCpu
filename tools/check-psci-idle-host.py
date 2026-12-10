#!/usr/bin/env python3
"""Host tests of the PSCI CPU_SUSPEND idle policy (tests/armcpu_psci_idle_host.c, ArmCpuPsciIdle.h)."""
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

with tempfile.TemporaryDirectory() as tmp:
    exe_c = Path(tmp) / 'armcpu-psci-idle-host-c'
    exe_cxx = Path(tmp) / 'armcpu-psci-idle-host-cxx'
    for compiler, extra_flags, exe in (
        ('cc', ['-std=c11'], exe_c),
        ('c++', ['-x', 'c++', '-std=c++17'], exe_cxx),
    ):
        build = subprocess.run(
            [compiler, *extra_flags, '-Wall', '-Wextra', '-Werror', '-O1', '-g', '-fsanitize=address,undefined',
             str(ROOT / 'tests/armcpu_psci_idle_host.c'), '-o', str(exe)],
            capture_output=True, text=True)
        if build.returncode != 0:
            sys.stderr.write(build.stderr)
            raise SystemExit(f'FAIL: psci idle host tests ({compiler} build)')
        result = subprocess.run([str(exe)], capture_output=True, text=True)
        sys.stderr.write(result.stderr)
        if result.returncode != 0:
            raise SystemExit(f'FAIL: psci idle host tests ({compiler} run)')
        print(f'{compiler}: {result.stdout.strip()}')
print('PASS: PSCI idle host tests')
