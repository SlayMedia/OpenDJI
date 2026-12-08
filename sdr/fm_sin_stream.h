/*
 * fm_sin_stream.h - gapless on-radio FM discriminator stream (CMD_FM_SIN_STREAM).
 *
 * Included by s2_ap_hook.c after usb_send_all(), get_live_dump_base() and
 * set_bw_code(). Receive-only: the only registers written are the RXDFE dump
 * engine ones that CMD_IQ_STREAM_RAW / CMD_IQ_DEMOD_S8 already write.
 *
 * Why: word-at-a-time reads of the strongly-ordered SHARERAM ring run at
 * ~38 MB/s on the 624 MHz M7, but 8-word LDM bursts run at ~258 MB/s
 * (MEMBENCH 2026-12-08). The ring produces 15.36 MSPS x 8 B = 123 MB/s, so an
 * LDM loop can keep up with the live ring; word loads never could.
 *
 * Output: one int8 per two input samples (7.68 MS/s, 7.68 MB/s on USB):
 *   s = 127 * (x[n-1] cross x[n] + x[n] cross x[n+1]) / (2 * E)
 * where cross(a,b) = a.i*b.q - a.q*b.i (SMUSDX) and E = mean |x|^2 of the
 * block. That is 127 * mean(sin(dphi)); the host maps it back to phase with
 * an asin table. -128 is never produced by the math path except as a marker:
 * the producer writes FMS_GAP (-128) when the ring lapped or a buffer was
 * dropped, so the host can reset its discriminator state.
 *
 * Two tasks: the command task (producer) demodulates into FMS_NQ slot
 * buffers; odji_fms_tx (sender, created at boot) ships full slots with
 * usb_send_all(). If DEV_WRITE sleeps while the transfer runs, demod and USB
 * overlap; if it spins, they time-share - either way nothing blocks forever.
 */
#ifndef ODJI_FM_SIN_STREAM_H
#define ODJI_FM_SIN_STREAM_H

#define CMD_FM_SIN_STATS    21u  /* -> 8 words g_fms_stats + wr, rd, err */
#define CMD_FM_SIN_STREAM   20u  /* a0=total out bytes, a1=ant_mask(4/8), a2=bw(0=keep), a3=flags (bit0 invert, bit1 limiter/pseudo-angle) */
#define FMS_NQ              4u
#define FMS_SLOT            32768u
#define FMS_GAP             (-128)
#define CMD_FM_SIN_TRACE    22u  /* -> u32 n, then n x {out_offset, RF_CUR_NF, link ctx +0x10, E} */
#define FMS_TRACE_N         64u

static uint8_t           g_fms_q[FMS_NQ][FMS_SLOT];
static volatile uint32_t g_fms_len[FMS_NQ];
static volatile uint32_t g_fms_wr;      /* slots published by producer */
static volatile uint32_t g_fms_rd;      /* slots finished by sender */
static volatile uint32_t g_fms_err;     /* sender: usb_send_all failed */
static void *volatile    g_fms_dev;
static volatile uint32_t g_fms_stats[8];
/* Read-only RF state trace of the last stream: one entry each time the RF
 * current-nf word or the link-context gain word changes, tagged with the
 * output byte offset, so the host can line windows up with the video. */
static uint32_t g_fms_trace[FMS_TRACE_N][4];
static volatile uint32_t g_fms_trace_n;/* laps, drops, gaps, blocks, max_avail, tx_busy_waits, last_E, last_R */

/* Demodulate `quads` groups of 4 ring samples (8 words, lane 0 = even words).
 * r0=src (32 B aligned), r1=quads, r2=dst, r3=&state{prev word, R}. Returns
 * nothing; state.prev updated. ~23 cycles per input sample incl. the LDM. */
__attribute__((naked, noinline))
static void fms_block(const uint32_t *src, uint32_t quads, int8_t *dst, uint32_t *state)
{
    __asm__ volatile(
        "push   {r4-r11, lr}\n"
        "mov    lr, r3\n"              /* lr = state */
        "ldr    r3, [lr, #0]\n"        /* r3 = prev */
        "ldr    r12, [lr, #4]\n"       /* r12 = R */
        "1:\n"
        "ldmia  r0!, {r4-r11}\n"       /* lane0: r4 r6 r8 r10 */
        "smusdx r5, r3, r4\n"
        "smlsdx r5, r4, r6, r5\n"
        "smusdx r7, r6, r8\n"
        "smlsdx r7, r8, r10, r7\n"
        "mov    r3, r10\n"
        "smmul  r5, r5, r12\n"
        "smmul  r7, r7, r12\n"
        "ssat   r5, #8, r5\n"
        "ssat   r7, #8, r7\n"
        "cmn    r5, #128\n"            /* -128 is reserved for gap markers */
        "it     eq\n"
        "mvneq  r5, #126\n"
        "cmn    r7, #128\n"
        "it     eq\n"
        "mvneq  r7, #126\n"
        "strb   r5, [r2], #1\n"
        "strb   r7, [r2], #1\n"
        "subs   r1, r1, #1\n"
        "bne    1b\n"
        "str    r3, [lr, #0]\n"
        "pop    {r4-r11, pc}\n");
    (void)src; (void)quads; (void)dst; (void)state;
}

/* Amplitude-invariant variant (flags bit1, "limiter"): per output sample
 *   c = cross(x0,x1) + cross(x1,x2),  d = max(dot(x0,x1) + dot(x1,x2), 0)
 *   q = 127 * c / (|c| + d)          (SDIV, |q| <= 127 by construction)
 * q is a pseudo-angle of the mean per-input-sample phase step: the host maps
 * it back with theta = atan(p / (1 - |p|)), p = q/127, phase = 2*theta.
 * Dividing by |c|+d instead of the block energy makes the output independent
 * of the signal amplitude sample by sample (a limiter-discriminator), so AM
 * from front-end compression or multipath no longer shows up as brightness
 * streaks. state = {prev word, sh}: both c and |c|+d are shifted right by sh
 * (chosen per block from E) so the quotient keeps ~13 bits of divisor. */
__attribute__((naked, noinline))
static void fms_block_pa(const uint32_t *src, uint32_t quads, int8_t *dst, uint32_t *state)
{
    __asm__ volatile(
        "push   {r4-r11, lr}\n"
        "push   {r3}\n"                /* state ptr */
        "ldr    r12, [r3, #4]\n"       /* r12 = sh */
        "ldr    r3, [r3, #0]\n"        /* r3 = prev */
        "1:\n"
        "ldmia  r0!, {r4-r11}\n"       /* lane0: r4 r6 r8 r10 */
        /* output 0: (r3,r4) (r4,r6) */
        "smusdx r5, r3, r4\n"
        "smlsdx r5, r4, r6, r5\n"      /* c */
        "smuad  r7, r3, r4\n"
        "smlad  r7, r4, r6, r7\n"      /* d */
        "bic    r7, r7, r7, asr #31\n" /* d = max(d, 0) */
        "eor    lr, r5, r5, asr #31\n"
        "sub    lr, lr, r5, asr #31\n" /* |c| */
        "add    lr, lr, r7\n"
        "lsr    lr, lr, r12\n"
        "add    lr, lr, #1\n"            /* >= |c >> sh| even for negative c */
        "asr    r5, r5, r12\n"
        "rsb    r5, r5, r5, lsl #7\n"  /* 127 * c */
        "sdiv   r5, r5, lr\n"
        /* output 1: (r6,r8) (r8,r10) */
        "smusdx r9, r6, r8\n"
        "smlsdx r9, r8, r10, r9\n"
        "smuad  r11, r6, r8\n"
        "smlad  r11, r8, r10, r11\n"
        "bic    r11, r11, r11, asr #31\n"
        "eor    lr, r9, r9, asr #31\n"
        "sub    lr, lr, r9, asr #31\n"
        "add    lr, lr, r11\n"
        "lsr    lr, lr, r12\n"
        "add    lr, lr, #1\n"            /* >= |c >> sh| even for negative c */
        "asr    r9, r9, r12\n"
        "rsb    r9, r9, r9, lsl #7\n"
        "sdiv   r9, r9, lr\n"
        "mov    r3, r10\n"
        "strb   r5, [r2], #1\n"
        "strb   r9, [r2], #1\n"
        "subs   r1, r1, #1\n"
        "bne    1b\n"
        "pop    {r12}\n"
        "str    r3, [r12, #0]\n"
        "pop    {r4-r11, pc}\n");
    (void)src; (void)quads; (void)dst; (void)state;
}

/* Shift for fms_block_pa: |c|+d ~ 2E, keep it in [2^13, 2^14). */
static uint32_t fms_pa_shift(uint32_t e)
{
    uint32_t msb = 31u - (uint32_t)__builtin_clz(e | 1u);
    return (msb + 1u > 13u) ? msb + 1u - 13u : 0u;
}

/* Gain for the next block: mean |x|^2 over 32 lane-0 samples -> R so that
 * smmul(acc, R) = acc * 127 / (2E). Strongly-ordered reads, 32 of them. */
static uint32_t fms_gain(const volatile uint32_t *p, uint32_t quads, uint32_t *out_e)
{
    uint32_t step = quads / 32u;
    if (step == 0u) step = 1u;
    uint32_t e = 0u, n = 0u;
    for (uint32_t k = 0; k < quads && n < 32u; k += step, n++) {
        uint32_t w = p[k * 8u];
        int32_t i = (int16_t)(w & 0xffffu), q = (int16_t)(w >> 16);
        e += ((uint32_t)(i * i) + (uint32_t)(q * q)) >> 5;   /* /32 per term, no overflow */
    }
    if (n < 32u && n > 0u) e = (e * 32u) / n;
    *out_e = e;
    if (e < 256u) return 0x7fffffffu;
    uint32_t r = (127u << 24) / (e >> 7);
    return (r > 0x7fffffffu) ? 0x7fffffffu : r;
}

static void odji_fms_tx_task(void *arg)
{
    (void)arg;
    for (;;) {
        if (g_fms_rd != g_fms_wr) {
            uint32_t s = g_fms_rd % FMS_NQ;
            void *dev = g_fms_dev;
            if (!g_fms_err && dev) {
                if (usb_send_all(dev, g_fms_q[s], g_fms_len[s]) < 0) g_fms_err = 1u;
            }
            __asm__ volatile("dmb sy" ::: "memory");
            g_fms_rd = g_fms_rd + 1u;
        } else {
            VTASK_DELAY(1);
        }
    }
}

static uint32_t g_fms_ring_live;   /* DUMP_CTL value of a ring left running, 0 = none */
static volatile uint32_t g_fms_reuse; /* streams that reused a running ring */
static void run_fm_sin_stream(void *dev, uint32_t total, uint32_t ant_mask,
                              uint32_t bw_code, uint32_t flags)
{
    uint32_t base = get_live_dump_base();
    if (total == 0u) total = 7680000u;                /* 1 s */
    if (total > 0x10000000u) total = 0x10000000u;
    total &= ~0x3ffu;                                 /* whole 1 KiB USB packets only */
    if (total == 0u) total = 0x400u;
    if (ant_mask != 0x08u) ant_mask = 0x04u;
    if (bw_code >= 1u && bw_code <= 6u) (void)set_bw_code(bw_code);
    for (uint32_t i = 0; i < 8u; i++) g_fms_stats[i] = 0u;
    g_fms_trace_n = 0u;
    uint32_t tr_nf = 0xffffffffu, tr_gain = 0xffffffffu;
    g_fms_err = 0u;
    g_fms_rd = 0u;
    g_fms_wr = 0u;

    const uint32_t ring_base = IQ_DUMP_DST;
    const uint32_t ring_len  = 0x001e0000u;          /* 245760 samples, 16 ms */

    /* flags bit2: keep the ring running across streams.  Re-arming the dump
     * engine for every 0.5 s host burst (and resetting it in between) races
     * the stock L1C's own periodic RX capture; after ~10 min of that the L1C
     * asserts and RX is dead until the radio is rebooted.  With bit2 the ring
     * is armed once and left running; a later stream only re-arms when the
     * engine no longer holds exactly our configuration. */
    const uint32_t ctl_want = 1u | (1u << 8) | (ant_mask << 16);
    int keep = (flags & 4u) != 0u;
    int armed = keep && g_fms_ring_live == ctl_want &&
                REG32(L1C_RXDFE_DUMP_CTL + 0x00u) == ctl_want &&
                REG32(base + 0x24u) == 0x00103100u &&
                REG32(base + 0x28u) == ring_len &&
                REG32(base + 0x2cu) == ring_base;
    g_fms_ring_live = 0u;
    if (!armed) {
        /* Arm the continuous ring: same sequence as CMD_IQ_DEMOD_S8 / STREAM_RAW. */
        REG32(L1C_RXDFE_DUMP_CTL + 0x00u) = 0u;
        REG32(base + 0x38u) = 1u;
        __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
        REG32(base + 0x38u) = 0u;
        REG32(base + 0x20u) = 0x55aau;
        REG32(base + 0x24u) = 0x00103100u;               /* post-filter tap */
        REG32(base + 0x28u) = ring_len;
        REG32(base + 0x2cu) = ring_base;
        (void)REG32(base + 0x5cu);
        REG32(base + 0x5cu) = 0u;
        REG32(base + 0x30u) = 1u;
        __asm__ volatile("isb sy\n\tdsb sy\n\t" ::: "memory");
        REG32(base + 0x30u) = 0u;
        REG32(L1C_RXDFE_DUMP_CTL + 0x04u) = 0u;
        REG32(L1C_RXDFE_DUMP_CTL + 0x08u) = 0xffffu;
        REG32(L1C_RXDFE_DUMP_CTL + 0x0cu) = 0u;
        REG32(L1C_RXDFE_DUMP_CTL + 0x10u) = 0u;
        REG32(L1C_RXDFE_DUMP_CTL + 0x14u) = 0u;
        REG32(L1C_RXDFE_DUMP_CTL + 0x20u) = 0u;
        __asm__ volatile("dsb sy\n\t" ::: "memory");
        REG32(L1C_RXDFE_DUMP_CTL + 0x00u) = 1u | (1u << 8) | (ant_mask << 16);
    }
    if (armed) g_fms_reuse++;

    struct odji_rsp hdr = { ODJI_MAGIC, CMD_FM_SIN_STREAM, XTASK_GET_TICK(), total };
    if (usb_send_all(dev, (const uint8_t *)&hdr, sizeof(hdr)) < 0) goto stop;
    g_fms_dev = dev;

    for (uint32_t w = 0; w < 100u; w++) {
        uint32_t cur = REG32(base + 0x5cu);
        if (cur >= ring_base && cur < ring_base + ring_len) break;
        VTASK_DELAY(1);
    }

    uint32_t state[2];                                /* prev word, R */
    uint32_t rd_off, queued = 0u, fill = 0u, stalls = 0u, need_gap = 0u;
    {
        uint32_t wr = REG32(base + 0x5cu);
        if (wr < ring_base || wr >= ring_base + ring_len) wr = ring_base;
        rd_off = (wr - ring_base) & ~31u;
    }
    state[0] = REG32(ring_base + rd_off);
    state[1] = 0x7fffffffu;

    while (queued + fill < total && !g_fms_err) {
        uint32_t wr = REG32(base + 0x5cu);
        if (wr < ring_base || wr >= ring_base + ring_len) {
            VTASK_DELAY(1);
            if (++stalls > 500u) break;
            continue;
        }
        uint32_t wr_off = (wr - ring_base) & ~31u;
        uint32_t avail = (wr_off >= rd_off) ? (wr_off - rd_off) : (ring_len - rd_off + wr_off);
        if (avail > g_fms_stats[4]) g_fms_stats[4] = avail;
        if (avail > (ring_len * 3u) / 4u) {           /* producer lapped us */
            rd_off = (wr_off + ring_len - ring_len / 4u) % ring_len;
            rd_off &= ~31u;
            state[0] = REG32(ring_base + rd_off);
            g_fms_stats[0]++;
            need_gap = 1u;
            continue;
        }
        if (avail < 32u * 256u) {                     /* < 1024 samples ready */
            VTASK_DELAY(1);
            if (++stalls > 2000u) break;
            continue;
        }
        stalls = 0u;

        /* Need a slot to fill. */
        uint32_t slot = g_fms_wr % FMS_NQ;
        if (g_fms_wr - g_fms_rd >= FMS_NQ) {          /* sender behind: wait, then drop */
            g_fms_stats[5]++;
            VTASK_DELAY(1);
            if (g_fms_wr - g_fms_rd >= FMS_NQ && avail > ring_len / 2u) {
                rd_off = wr_off;                      /* skip what we cannot ship */
                state[0] = REG32(ring_base + rd_off);
                g_fms_stats[1]++;
                need_gap = 1u;
            }
            continue;
        }
        int8_t *dst = (int8_t *)g_fms_q[slot] + fill;

        if (need_gap) {                               /* two bytes: keeps slots even-sized */
            *dst++ = (int8_t)FMS_GAP;
            *dst++ = (int8_t)FMS_GAP;
            fill += 2u;
            g_fms_stats[2]++;
            need_gap = 0u;
        }

        /* Block: up to 2048 quads (8192 samples, 4096 out bytes), bounded by
         * the ring end, the slot space and what is still owed. */
        uint32_t quads = avail / 32u;
        if (quads > 2048u) quads = 2048u;
        uint32_t to_end = (ring_len - rd_off) / 32u;
        if (quads > to_end) quads = to_end;
        uint32_t room = (FMS_SLOT - fill) / 2u;
        if (quads > room) quads = room;
        uint32_t owed = (total - queued - fill) / 2u;
        if (quads > owed) quads = owed;
        if (quads == 0u) {
            /* slot full (or 1 byte owed): publish below */
        } else {
            const uint32_t *src = (const uint32_t *)(uintptr_t)(ring_base + rd_off);
            uint32_t e = 0u;
            uint32_t r = fms_gain((const volatile uint32_t *)src, quads, &e);
            g_fms_stats[6] = e;
            if (flags & 2u) {
                state[1] = fms_pa_shift(e);
                g_fms_stats[7] = state[1];
                fms_block_pa(src, quads, dst, state);
            } else {
                state[1] = r;
                g_fms_stats[7] = r;
                fms_block(src, quads, dst, state);
            }
            if (flags & 1u) {
                for (uint32_t k = 0; k < quads * 2u; k++) dst[k] = (int8_t)(-dst[k]);
            }
            fill += quads * 2u;
            rd_off += quads * 32u;
            if (rd_off >= ring_len) rd_off = 0u;
            g_fms_stats[3]++;
            {
                uint32_t nfw = REG32(L1C_RF_CUR_NF);
                uint32_t gw  = REG32(G_LINK_CTX_BASE + 0x10u);
                if ((nfw != tr_nf || gw != tr_gain) && g_fms_trace_n < FMS_TRACE_N) {
                    uint32_t i = g_fms_trace_n;
                    g_fms_trace[i][0] = queued + fill;
                    g_fms_trace[i][1] = nfw;
                    g_fms_trace[i][2] = gw;
                    g_fms_trace[i][3] = e;
                    g_fms_trace_n = i + 1u;
                }
                tr_nf = nfw;
                tr_gain = gw;
            }
        }

        if (fill >= FMS_SLOT || queued + fill >= total || quads == 0u) {
            if (queued + fill > total) fill = total - queued;
            if (fill) {
                g_fms_len[slot] = fill;
                __asm__ volatile("dmb sy" ::: "memory");
                g_fms_wr = g_fms_wr + 1u;
                queued += fill;
                fill = 0u;
            }
        }
    }
    /* Pad if we stopped early so the host's exact read completes. */
    while (queued < total && !g_fms_err) {
        uint32_t slot = g_fms_wr % FMS_NQ;
        if (g_fms_wr - g_fms_rd >= FMS_NQ) { VTASK_DELAY(1); continue; }
        uint32_t n = total - queued;
        if (n > FMS_SLOT) n = FMS_SLOT;
        for (uint32_t k = 0; k < n; k++) g_fms_q[slot][k] = (uint8_t)FMS_GAP;
        g_fms_len[slot] = n;
        __asm__ volatile("dmb sy" ::: "memory");
        g_fms_wr = g_fms_wr + 1u;
        queued += n;
    }
    /* Drain the sender (bounded). */
    for (uint32_t w = 0; w < 3000u && g_fms_rd != g_fms_wr; w++) VTASK_DELAY(1);

stop:
    if (keep && !g_fms_err) {
        g_fms_ring_live = ctl_want;                 /* leave it running */
    } else {
        REG32(L1C_RXDFE_DUMP_CTL + 0x00u) = 0u;
        REG32(base + 0x38u) = 1u;
        __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
    }
    g_fms_dev = NULL;
}

#endif /* ODJI_FM_SIN_STREAM_H */
