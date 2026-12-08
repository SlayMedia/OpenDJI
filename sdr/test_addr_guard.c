/* Host unit test for s2_addr_guard.h — the receive-only write guard and the
 * CMD_READ_MEM / rd allow-list shared by s2_ap_hook.c and s2_sdr_agent.c.
 * Pure integer logic, so it runs on the host with no hardware. MIT. */
#include <stdio.h>
#include "s2_addr_guard.h"

static int fails;
#define CHECK(cond, msg) do { if (!(cond)) { printf("test_addr_guard: FAIL %s\n", msg); fails++; } } while (0)

int main(void)
{
    /* ---- write guard: TXDFE window [0x52080000, 0x520a0000) ---- */
    CHECK(s2_is_write_forbidden(0x52080000u), "TXDFE lo forbidden");
    CHECK(s2_is_write_forbidden(0x5208abcdu), "TXDFE mid forbidden");
    CHECK(s2_is_write_forbidden(0x5209ffffu), "TXDFE hi-1 forbidden");
    CHECK(!s2_is_write_forbidden(0x5207ffffu), "below TXDFE allowed");
    CHECK(!s2_is_write_forbidden(0x520a0000u), "at TXDFE hi allowed");

    /* ---- write guard: CP/TX release window [0x50013150, 0x50013160) ---- */
    CHECK(s2_is_write_forbidden(0x50013150u), "CPTX lo forbidden");
    CHECK(s2_is_write_forbidden(0x5001315fu), "CPTX hi-1 forbidden");
    CHECK(!s2_is_write_forbidden(0x5001314fu), "below CPTX allowed");
    CHECK(!s2_is_write_forbidden(0x50013160u), "at CPTX hi allowed");

    /* ---- write guard: legitimate RX/scan registers must stay writable ---- */
    CHECK(!s2_is_write_forbidden(0x52040000u), "RXDFE writable");
    CHECK(!s2_is_write_forbidden(0x731d8000u), "SHARERAM writable");
    CHECK(!s2_is_write_forbidden(0x71202e64u), "L1C scan reg writable");

    /* ---- iq-command offset regression: base+offset must catch CP/TX ---- */
    CHECK(s2_is_write_forbidden(0x50013128u + 0x28u), "iq base+0x28 hits CPTX");
    CHECK(s2_is_write_forbidden(0x5001312cu + 0x24u), "iq base+0x24 hits CPTX");
    CHECK(!s2_is_write_forbidden(0x50020000u + 0x5cu), "iq dump-engine base+0x5c safe");

    /* ---- read allow-list: legitimate windows ---- */
    CHECK(s2_is_read_allowed(0x73000000u, 0x400000u), "whole SHARERAM allowed");
    CHECK(s2_is_read_allowed(0x731d8000u, 0x1000u), "IQ buffer allowed");
    CHECK(s2_is_read_allowed(0x50020000u, 4u), "dump-base MMIO allowed");
    CHECK(s2_is_read_allowed(0x52040000u, 4u), "RXDFE MMIO read allowed");
    CHECK(s2_is_read_allowed(0x71201ddcu, 4u), "L1C dump ptr allowed");

    /* ---- read allow-list: rejections ---- */
    CHECK(!s2_is_read_allowed(0x00010000u, 0x100u), "ITCM rejected");
    CHECK(!s2_is_read_allowed(0x61128000u, 0x100u), "LK SRAM rejected");
    CHECK(!s2_is_read_allowed(0x80000000u, 4u), "high addr rejected");
    CHECK(!s2_is_read_allowed(0x4ffffffcu, 8u), "just below MMIO rejected");
    CHECK(!s2_is_read_allowed(0x73000000u, 0u), "zero len rejected");
    CHECK(!s2_is_read_allowed(0xffffff00u, 0x200u), "32-bit wrap rejected");

    /* ---- read allow-list: must not straddle a window boundary ---- */
    CHECK(s2_is_read_allowed(0x733ffffcu, 4u), "last word of SHARERAM allowed");
    CHECK(!s2_is_read_allowed(0x733ffffcu, 8u), "read past SHARERAM end rejected");
    CHECK(!s2_is_read_allowed(0x733ff000u, 0x2000u), "span across SHARERAM end rejected");

    if (!fails) printf("test_addr_guard: ALL PASS\n");
    return fails ? 1 : 0;
}
