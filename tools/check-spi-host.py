#!/usr/bin/env python3
"""Host tests of the shared interrupt paths of ArmCpu.cpp on a simulated distributor (tests/armcpu_spi_host.cpp).

The functions named below are taken from ArmCpu.cpp as they are. Only their inline assembly is replaced: a system register read or
write becomes simMrs or simMsr, a wait becomes simWait, a dsb of its own becomes simBarrier, and an isb or a write of daifset becomes
nothing. Any other instruction fails the check.
"""
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SOURCE = (ROOT / 'ArmCpu.cpp').read_text()

# First line of a piece and, for a piece of several definitions, the first line of its last one.
PIECES = [
    ('struct ArmcpuSleepDeepContext {', 'static volatile uint32_t gSleepDeepPending = 0;'),
    ('static const uint32_t kIpiSpiBase = 1004;', None),
    ('static void spiIpiConfigure (', None),
    ('static void configureBootSpiIpis (', None),
    ('static void spiIpiSend (', None),
    ('#define ARMCPU_SPI_SLOTS ', 'volatile uint32_t armcpu_spi_storm_id = 0;'),
    ('bool ArmCpu::initDistributor (void)', None),
    ('static void retargetSpisAfterSmp (void)', None),
    ('static void restoreSpisAfterSleep (void)', None),
    ('extern "C" int armcpu_spi_park_to_boot (', None),
    ('void ArmCpu::interrupt (void)', None),
    ('static bool sleepIsWakeSource (', 'void ArmCpu::sleepDeepFinish (void)'),
    ('static IOReturn spiAttachUnlocked (', 'extern "C" uint64_t armcpu_spi_count ('),
]


def piece(first, last):
    start = SOURCE.index('\n' + first) + 1
    at = SOURCE.index('\n' + (last or first), start - 1) + 1
    line = SOURCE.index('\n', at) + 1
    if last and last.endswith(';'):
        closed = SOURCE[line:].startswith('}\n')
        return SOURCE[start:line + (2 if closed else 0)]
    return SOURCE[start:line] if SOURCE[at:line].split('//')[0].rstrip().endswith(';') else SOURCE[start:SOURCE.index('\n}\n', at) + 3]


def assembly(match):
    text = match.group(1)
    read = re.match(r'"(?:isb\\n\\t)?mrs %0, (\w+)" : "=r" \((\w+)\)$', text)
    if read:
        return f'{read.group(2)} = simMrs ("{read.group(1)}");'
    write = re.match(r'"msr (\w+), %0(?:\\n\\t(?:dsb sy|isb))*" :: "r" \((\w+)\)(?: : "memory")?$', text)
    if write:
        return f'simMsr ("{write.group(1)}", {write.group(2)});'
    code = re.match(r'"([^"]*)" ::: "memory"$', text)
    steps = code.group(1).split('\\n\\t') if code else []
    if 'wfi' in steps:
        return 'simWait ();'
    if steps and all(re.match(r'(dsb|isb|msr daifset)\b', step) for step in steps):
        return 'simBarrier ();' if any(step.startswith('dsb') for step in steps) else ';'
    raise SystemExit(f'FAIL: shared interrupt host tests: no stand-in for the instruction {text}')


code = '\n'.join(piece(*names) for names in PIECES)
code = re.sub(r'__asm__ volatile \((.*?)\);', assembly, code, flags=re.S)
if '__asm__' in code:
    raise SystemExit('FAIL: shared interrupt host tests: assembly left in the extracted functions')

with tempfile.TemporaryDirectory() as tmp:
    (Path(tmp) / 'armcpu_spi_functions.inc').write_text(code)
    exe = Path(tmp) / 'armcpu-spi-host'
    build = subprocess.run(['c++', '-std=c++17', '-Wall', '-Wextra', '-Werror', '-O1', '-g', '-fsanitize=address,undefined',
                            '-fno-sanitize-recover=undefined', '-I', tmp, str(ROOT / 'tests/armcpu_spi_host.cpp'), '-o', str(exe)],
                           capture_output=True, text=True)
    if build.returncode != 0:
        sys.stderr.write(build.stderr)
        raise SystemExit('FAIL: shared interrupt host tests (build)')
    result = subprocess.run([str(exe)], capture_output=True, text=True)
sys.stderr.write(result.stderr)
if result.returncode != 0:
    raise SystemExit('FAIL: shared interrupt host tests')
print(result.stdout.strip())
print('PASS: shared interrupt host tests')
