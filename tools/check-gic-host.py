#!/usr/bin/env python3
"""Host tests of the interrupt number arithmetic (tests/armcpu_gic_host.c, ArmCpuGic.h)."""
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

with tempfile.TemporaryDirectory() as tmp:
    exe = Path(tmp) / 'armcpu-gic-host'
    build = subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-O1', '-g', '-fsanitize=address,undefined',
                            '-fno-sanitize-recover=undefined', str(ROOT / 'tests/armcpu_gic_host.c'), '-o', str(exe)],
                           capture_output=True, text=True)
    if build.returncode != 0:
        sys.stderr.write(build.stderr)
        raise SystemExit('FAIL: interrupt number host tests (build)')
    result = subprocess.run([str(exe)], capture_output=True, text=True)
sys.stderr.write(result.stderr)
if result.returncode != 0:
    raise SystemExit('FAIL: interrupt number host tests')
print(result.stdout.strip())

# The registers of an interrupt come from armcpu_gicd; the only literal offsets are GICD_CTLR (0), GICD_TYPER (4) and GICD_PIDR2.
for number, line in enumerate((ROOT / 'ArmCpu.cpp').read_text().splitlines(), 1):
    for match in re.finditer(r'\b(?:read|write)(?:8|32|64) \((?:gDist|dist), (?!0\b|4\b|0xffe8\b)([^,)]*)', line):
        if not re.fullmatch(r'armcpu_gicd \(.*|group|enable|priority|cfg|route', match.group(1)):
            raise SystemExit(f'FAIL: ArmCpu.cpp:{number}: a distributor register without armcpu_gicd: {line.strip()}')
print('PASS: interrupt number host tests')
