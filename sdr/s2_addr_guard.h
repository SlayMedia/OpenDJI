/*
 * s2_addr_guard.h — Sparrow2 AP/agent address-safety predicates (OpenDJI, MIT).
 *
 * Shared by the receive-only SDR entry points (s2_ap_hook.c, s2_sdr_agent.c)
 * so the write guard and the read allow-list are defined in exactly one place
 * and can be unit-tested on a host (test_addr_guard.c) — the predicates are
 * pure integer logic with no hardware or libc dependency, so they build in a
 * freestanding Cortex-M7 / aarch64 image and in a plain host test alike.
 *
 * Policy:
 *   - WRITE: forbid the transmit chain and CP/TX core release registers. The
 *     device is receive-only; blocking these registers prevents RF TX from
 *     ever being initiated over the USB command interface.
 *   - READ : confine CMD_READ_MEM / rd to the memory-mapped windows the SDR
 *     feature legitimately needs (peripheral MMIO incl. RXDFE, the L1C TCM
 *     dump window, and the SHARERAM/HARQRAM I/Q buffer). Reads outside these
 *     windows are rejected so the command cannot be used to dump arbitrary
 *     M7-addressable memory.
 */
#ifndef S2_ADDR_GUARD_H
#define S2_ADDR_GUARD_H

#include <stdint.h>

/* --- write guard -------------------------------------------------------- */
#define S2_TXDFE_LO   0x52080000u   /* TXDFETOP / TXDFE / TXSRP / TXBRP      */
#define S2_TXDFE_HI   0x520a0000u
#define S2_CPTX_LO    0x50013150u   /* CP/TX core reset/release registers    */
#define S2_CPTX_HI    0x50013160u

static inline int s2_is_write_forbidden(uint32_t addr)
{
    if (addr >= S2_TXDFE_LO && addr < S2_TXDFE_HI) return 1;
    if (addr >= S2_CPTX_LO  && addr < S2_CPTX_HI)  return 1;
    return 0;
}

/* Overlap of [addr, addr+len) with [lo, hi). */
static inline int s2_overlaps(uint32_t addr, uint32_t len,
                              uint32_t lo, uint32_t hi)
{
    return addr < hi && (addr >= lo || lo - addr < len);
}

/* Guard for a register block written at several offsets from one base
 * (e.g. the RXDFE dump block, base+0x20..base+0x5c). Checking only the
 * endpoints is not enough: the 16-byte CP/TX window fits between them.
 * Forbids any overlap with either TX window; a 32-bit wrap is forbidden. */
static inline int s2_is_write_range_forbidden(uint32_t addr, uint32_t len)
{
    if (len == 0u) return 0;
    if (addr + len < addr) return 1;
    if (s2_overlaps(addr, len, S2_TXDFE_LO, S2_TXDFE_HI)) return 1;
    if (s2_overlaps(addr, len, S2_CPTX_LO,  S2_CPTX_HI))  return 1;
    return 0;
}

/* --- read allow-list ---------------------------------------------------- */
/* Peripheral MMIO window: RXDFE (0x5204xxxx), L1C scan regs, dump engine
 * base (0x50020000), status/ID regs read by CMD_R32. TX registers fall inside
 * this window too, but reading them is harmless (read-only). */
#define S2_MMIO_LO     0x50000000u
#define S2_MMIO_HI     0x53000000u
/* L1C DTCM/ITCM dump window: live dump-base pointer (0x71201ddc),
 * RXDFE_DUMP_CTL (0x71202e64), G3 scan slots (0x712860xx). */
#define S2_L1C_LO      0x71200000u
#define S2_L1C_HI      0x71300000u
/* SHARERAM / HARQRAM mapped RW via MPU R12: I/Q DMA buffer (0x731d8000),
 * shminfo (0x731b6850). */
#define S2_SHARERAM_LO 0x73000000u
#define S2_SHARERAM_HI 0x73400000u

static inline int s2_range_in(uint32_t addr, uint32_t len,
                              uint32_t lo, uint32_t hi)
{
    /* whole [addr, addr+len) must sit inside [lo, hi); len>0 assumed */
    return addr >= lo && addr < hi && (hi - addr) >= len;
}

static inline int s2_is_read_allowed(uint32_t addr, uint32_t len)
{
    if (len == 0u) return 0;
    if (addr + len < addr) return 0; /* 32-bit wrap */
    if (s2_range_in(addr, len, S2_MMIO_LO, S2_MMIO_HI)) return 1;
    if (s2_range_in(addr, len, S2_L1C_LO, S2_L1C_HI)) return 1;
    if (s2_range_in(addr, len, S2_SHARERAM_LO, S2_SHARERAM_HI)) return 1;
    return 0;
}

/* --- debug register reads (r32 / CMD_R32) ------------------------------ */
/* Bring-up scripts also read the DSP PLL in the CRG block (0x40004020) and
 * the clock/reset regs at 0x4000504c..0xb4. Anything outside the windows
 * below is refused so a mistyped address cannot bus-fault the M7. */
#define S2_CRG_LO      0x40004000u
#define S2_CRG_HI      0x40006000u
static inline int s2_is_reg_read_allowed(uint32_t addr, uint32_t len)
{
    if (s2_is_read_allowed(addr, len)) return 1;
    if (len == 0u || addr + len < addr) return 0;
    return s2_range_in(addr, len, S2_CRG_LO, S2_CRG_HI);
}

/* --- LK agent bulk reads (odji:rd) -------------------------------------- */
/* Only the LK-stage agent may also read LK SRAM (the s2_live_bringup.py
 * readback benchmark dumps 0x61100000). The AP hook does not use this. */
#define S2_LK_SRAM_LO  0x61100000u
#define S2_LK_SRAM_HI  0x61200000u
static inline int s2_is_lk_read_allowed(uint32_t addr, uint32_t len)
{
    if (s2_is_reg_read_allowed(addr, len)) return 1;
    if (len == 0u || addr + len < addr) return 0;
    return s2_range_in(addr, len, S2_LK_SRAM_LO, S2_LK_SRAM_HI);
}

#endif /* S2_ADDR_GUARD_H */
