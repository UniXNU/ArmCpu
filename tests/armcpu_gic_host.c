// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests of the interrupt number arithmetic (ArmCpuGic.h): which INTIDs are shared interrupts, their lines, and their registers.
#include <stdio.h>
#include <stdlib.h>
#include "../ArmCpuGic.h"

static unsigned checks;
#define CHECK(x) do {if (!(x)) {fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #x); exit(1);} ++checks;} while (0)

// Arm IHI 0069, the distributor register map: the first register for INTID 0 and for INTID 4096, and the bits per interrupt.
static const struct {enum armcpu_gicd_file file; unsigned normal, extended, bits;} files[] = {
    {ArmcpuGicdIgroupr, 0x0080, 0x1000, 1},    {ArmcpuGicdIsenabler, 0x0100, 0x1200, 1}, {ArmcpuGicdIcenabler, 0x0180, 0x1400, 1},
    {ArmcpuGicdIspendr, 0x0200, 0x1600, 1},    {ArmcpuGicdIcpendr, 0x0280, 0x1800, 1},   {ArmcpuGicdIpriorityr, 0x0400, 0x2000, 8},
    {ArmcpuGicdIcfgr, 0x0c00, 0x3000, 2},      {ArmcpuGicdIrouter, 0x6000, 0x8000, 64},
};
#define FILES (sizeof files / sizeof *files)

static int shared(uint32_t intid) {return (intid >= 32 && intid <= 1019) || (intid >= 4096 && intid <= 5119);}

// Lines: every shared interrupt has one of its own, no other INTID has any, and the way back gives the INTID again.
static void lines(void)
{
    static uint32_t owner[ARMCPU_GIC_LINES];
    for (uint32_t i = 0; i < 8192; ++i) {
        const uint32_t line = armcpu_gic_line(i);
        CHECK((line != 0) == shared(i) && line < ARMCPU_GIC_LINES);
        CHECK(armcpu_gic_taken(i) == (i < 32 || shared(i)));
        if (!line) continue;
        CHECK(owner[line] == 0 && armcpu_gic_intid(line) == i && line % 32 == i % 32);
        owner[line] = i;
    }
    CHECK(!armcpu_gic_line(8192) && !armcpu_gic_line(0xffffff) && !armcpu_gic_line(UINT32_MAX) && !armcpu_gic_taken(0xffffff));
    CHECK(owner[32] == 32 && owner[1019] == 1019 && owner[1024] == 4096 && owner[2047] == 5119);
}

// Registers: the bits of a file follow each other without a gap, so an interrupt's place, counted in bits, grows by the file's width.
static void registers(void)
{
    static unsigned char used[0x10000];
    for (unsigned f = 0; f < FILES; ++f) {
        for (int extended = 0; extended < 2; ++extended) {
            const unsigned first = extended ? 4096 : 0, base = extended ? files[f].extended : files[f].normal;
            unsigned place = base * 8;
            for (uint32_t i = first; i < first + 1024; ++i, place += files[f].bits) {
                if (!shared(i)) continue;
                const unsigned offset = armcpu_gicd(files[f].file, i);
                unsigned bit = 0;
                if (files[f].bits == 1) bit = (unsigned)__builtin_ctz(armcpu_gic_bit(i));
                if (files[f].bits == 2) bit = (unsigned)__builtin_ctz(armcpu_gic_edge(i)) - 1;
                CHECK(offset * 8 + bit == place && (files[f].bits == 8 || offset % (files[f].bits == 64 ? 8 : 4) == 0));
                CHECK(offset + files[f].bits / 8 <= sizeof used);
                CHECK(used[offset] == 0 || used[offset] == f + 1);   // files do not run into each other
                used[offset] = (unsigned char)(f + 1);
            }
        }
    }
    for (uint32_t i = 0; i < 8192; ++i) {
        CHECK(armcpu_gic_bit(i) == 1ull << i % 32 && armcpu_gic_edge(i) == 1ull << (i % 16 * 2 + 1));
    }
}

// Registers written out: the ends of the ranges, an SPI, and extended SPIs 0xc4, 0x110 and 329 (USB, the TLMM summary and UFS on SM8975).
static void examples(void)
{
    static const struct {uint32_t intid; unsigned enable, disable, config, priority, router; uint32_t bit, edge;} rows[] = {
        {240, 0x11c, 0x19c, 0xc3c, 0x4f0, 0x6780, 1u << 16, 1u << 1},
        {1019, 0x17c, 0x1fc, 0xcfc, 0x7fb, 0x7fd8, 1u << 27, 1u << 23},
        {4096, 0x1200, 0x1400, 0x3000, 0x2000, 0x8000, 1u << 0, 1u << 1},
        {4292, 0x1218, 0x1418, 0x3030, 0x20c4, 0x8620, 1u << 4, 1u << 9},
        {4368, 0x1220, 0x1420, 0x3044, 0x2110, 0x8880, 1u << 16, 1u << 1},
        {4425, 0x1228, 0x1428, 0x3050, 0x2149, 0x8a48, 1u << 9, 1u << 19},
        {5119, 0x127c, 0x147c, 0x30fc, 0x23ff, 0x9ff8, 1u << 31, 1u << 31},
    };
    for (unsigned n = 0; n < sizeof rows / sizeof *rows; ++n) {
        const uint32_t i = rows[n].intid;
        CHECK(armcpu_gicd(ArmcpuGicdIsenabler, i) == rows[n].enable && armcpu_gicd(ArmcpuGicdIcenabler, i) == rows[n].disable);
        CHECK(armcpu_gicd(ArmcpuGicdIcfgr, i) == rows[n].config && armcpu_gicd(ArmcpuGicdIpriorityr, i) == rows[n].priority);
        CHECK(armcpu_gicd(ArmcpuGicdIrouter, i) == rows[n].router);
        CHECK(armcpu_gic_bit(i) == rows[n].bit && armcpu_gic_edge(i) == rows[n].edge);
    }
}

// Every value of ITLinesNumber, ESPI and ESPI_range, with the other fields of GICD_TYPER clear and set.
static void implemented(void)
{
    for (uint32_t n = 0; n < 32 * 32 * 4; ++n) {
        const uint32_t itlines = n % 32, range = n / 32 % 32, espi = n / 1024 % 2, rest = n / 2048 ? 0x07fffee0u : 0;
        const uint32_t typer = range << 27 | rest | espi << 8 | itlines;
        const uint32_t last = 32 * (itlines + 1) - 1, last_extended = espi ? 32 * (range + 1) + 4095 : 0;
        unsigned wrong = 0;
        for (uint32_t i = 0; i < 8192; ++i) {
            wrong += armcpu_gic_has(typer, i) != (shared(i) && (i < 4096 ? i <= last : i <= last_extended));
        }
        CHECK(wrong == 0);
        CHECK(!armcpu_gic_has(typer, UINT32_MAX));
    }
}

int main(void)
{
    lines();
    registers();
    examples();
    implemented();
    printf("checks %u\n", checks);
    return 0;
}
