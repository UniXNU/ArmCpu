// SPDX-License-Identifier: BSD-2-Clause-Patent
// The shared interrupts of a GICv3 distributor: their numbers, and the distributor registers that belong to them. Interrupt numbers are
// GIC INTIDs. SPI n is INTID 32 + n (32 to 1019). A GICv3.1 distributor can also have extended SPIs, type cell 2 of an interrupts
// property: extended SPI n is INTID 4096 + n (4096 to 5119), with register files of their own (GICD_<name>R<n>E). 1020 to 1023 are the
// special INTIDs; 1024 to 4095 and everything from 5120 up are no SPIs. Host-tested by tests/armcpu_gic_host.c.
#ifndef ARMCPU_GIC_H
#define ARMCPU_GIC_H
#include <stdint.h>

#define ARMCPU_GIC_SPI_FIRST 32u
#define ARMCPU_GIC_SPI_END 1020u
#define ARMCPU_GIC_ESPI_FIRST 4096u
#define ARMCPU_GIC_ESPI_END 5120u

// Tables and bitmaps are indexed by line: an SPI's line is its INTID, the extended SPIs follow from line 1024 on. Both ranges start at a
// multiple of 32, so a bitmap word (word w: lines 32 * w to 32 * w + 31) is one register of a distributor file with a bit per interrupt.
#define ARMCPU_GIC_ESPI_LINE 1024u
#define ARMCPU_GIC_LINES 2048u
#define ARMCPU_GIC_WORDS (ARMCPU_GIC_LINES / 32u)

// The line of a shared interrupt, 0 for every other INTID (line 0 is SGI 0, which is none).
static inline uint32_t armcpu_gic_line(uint32_t intid)
{
    if (intid >= ARMCPU_GIC_SPI_FIRST && intid < ARMCPU_GIC_SPI_END) return intid;
    if (intid >= ARMCPU_GIC_ESPI_FIRST && intid < ARMCPU_GIC_ESPI_END) return intid - ARMCPU_GIC_ESPI_FIRST + ARMCPU_GIC_ESPI_LINE;
    return 0;
}

static inline uint32_t armcpu_gic_intid(uint32_t line)
{
    return line < ARMCPU_GIC_ESPI_LINE ? line : line - ARMCPU_GIC_ESPI_LINE + ARMCPU_GIC_ESPI_FIRST;
}

// Whether the distributor with this GICD_TYPER has the shared interrupt: ITLinesNumber (bits 4:0) counts the registers of 32 SPIs less
// one, and with ESPI (bit 8) set ESPI_range (bits 31:27) those of the extended SPIs.
static inline int armcpu_gic_has(uint32_t typer, uint32_t intid)
{
    const uint32_t line = armcpu_gic_line(intid);
    if (line < ARMCPU_GIC_ESPI_LINE) return line != 0 && line / 32 <= (typer & 31u);
    return (typer & (1u << 8)) != 0 && (line - ARMCPU_GIC_ESPI_LINE) / 32 <= typer >> 27;
}

// Whether an INTID read from the CPU interface is an interrupt to handle and to end. The special INTIDs are not; extended PPIs and LPIs,
// which the driver never enables, count as none either.
static inline int armcpu_gic_taken(uint32_t intid)
{
    return intid < ARMCPU_GIC_SPI_FIRST || armcpu_gic_line(intid) != 0;
}

// The distributor register files the driver uses for shared interrupts.
enum armcpu_gicd_file {
    ArmcpuGicdIgroupr, ArmcpuGicdIsenabler, ArmcpuGicdIcenabler, ArmcpuGicdIspendr, ArmcpuGicdIcpendr,   // a bit per interrupt
    ArmcpuGicdIpriorityr,   // a byte per interrupt
    ArmcpuGicdIcfgr,        // two bits per interrupt, the upper one set for an edge
    ArmcpuGicdIrouter       // 64 bits per interrupt
};

// The offset of a shared interrupt's register in a file (for a priority, of its byte). The only place that derives one from an INTID.
static inline unsigned armcpu_gicd(enum armcpu_gicd_file file, uint32_t intid)
{
    const int extended = intid >= ARMCPU_GIC_ESPI_FIRST;
    const uint32_t n = extended ? intid - ARMCPU_GIC_ESPI_FIRST : intid;
    switch (file) {
    case ArmcpuGicdIgroupr:    return (extended ? 0x1000u : 0x80u) + n / 32 * 4;
    case ArmcpuGicdIsenabler:  return (extended ? 0x1200u : 0x100u) + n / 32 * 4;
    case ArmcpuGicdIcenabler:  return (extended ? 0x1400u : 0x180u) + n / 32 * 4;
    case ArmcpuGicdIspendr:    return (extended ? 0x1600u : 0x200u) + n / 32 * 4;
    case ArmcpuGicdIcpendr:    return (extended ? 0x1800u : 0x280u) + n / 32 * 4;
    case ArmcpuGicdIpriorityr: return (extended ? 0x2000u : 0x400u) + n;
    case ArmcpuGicdIcfgr:      return (extended ? 0x3000u : 0xc00u) + n / 16 * 4;
    case ArmcpuGicdIrouter:    return (extended ? 0x8000u : 0x6000u) + n * 8;
    }
    return 0;
}

// The interrupt's bit in a file with a bit per interrupt, and its edge bit in ICFGR.
static inline uint32_t armcpu_gic_bit(uint32_t intid) {return 1u << (intid % 32);}
static inline uint32_t armcpu_gic_edge(uint32_t intid) {return 2u << (intid % 16 * 2);}

#endif
