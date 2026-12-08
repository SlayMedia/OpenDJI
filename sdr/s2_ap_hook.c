/*
 * s2_ap_hook.c — Volatile Sparrow2 AP Cortex-M7 SDR hook for DJI Goggles N3 (fw 01.00.0900).
 *
 * Installed strictly in volatile AP ITCM at 0x00051000 (MPU R0 RX) by patching 1 word
 * in AP's do_system_init table (0x00000890: omc_init 0x00028781 -> 0x00051001).
 * Writable .bss lives at 0x61180000 (former LK SRAM, already RW in stock AP MPU R4).
 *
 * Programs unused MPU region R12 to map 0x73000000..0x733fffff (4 MiB SHARERAM/HARQRAM)
 * full RW so AP can directly read the 0x731d8000 Hardware I/Q DMA buffer and 0x731b6850 shminfo.
 *
 * Incorporates adv25 static verification findings F1-F6:
 *  - F1: reads live dump engine base pointer from L1C DTCM *(0x71201ddc) (fallback 0x50020000)
 *  - F2/F3: uses verified stock clock/reset sequence (base+0x34=1, 0x4000504c..0xb4=0x40060)
 *           and stock Mode A default cfg=0x00130001 (bit8=0)
 *  - F4: bounds CMD_BENCH_TX reads strictly within 0x1e8000 (no OOB past I/Q buffer)
 *  - F5: opens usb0bulk10 cleanly with stock pool settings (zero unverified struct pokes)
 *  - F6: receive-only write guard blocks TXDFE (0x52080000..0x5209ffff) and CP/TX release regs
 *  - F7: on-AP FM-S8 discriminator (CMD_IQ_DEMOD_S8) streams phase bytes; 127 codes == pi rad
 */

#include <stdint.h>
#include <stddef.h>
#include "s2_addr_guard.h"
#include "fm_s8_ap.h"

typedef int      (*omc_init_fn)(void);
typedef void     (*ap_log_fn)(int level, const char *fmt, ...);
typedef int      (*kal_task_create_fn)(void **handle, const void *attr);
typedef void     (*vtask_delay_fn)(uint32_t ticks);
typedef uint32_t (*xtask_tick_fn)(void);
typedef void    *(*dev_find_name_fn)(const char *name);
typedef void    *(*dev_open_id_fn)(uint32_t dev_id, uint16_t flags);
typedef int      (*dev_read_fn)(void *dev, uint32_t off, void *buf, uint32_t len);
typedef int      (*dev_write_fn)(void *dev, uint32_t off, const void *buf, uint32_t len);

#ifdef TARGET_G3_1400
/* ---- Verified G3 (e3t_zv902, fw 01.00.1400) AP Thumb-2 symbols (bit0 = 1) ---- */
#define STOCK_OMC_INIT   ((omc_init_fn)0x0000a625u)
#define AP_LOG           ((ap_log_fn)0x00006409u)
#define KAL_TASK_CREATE  ((kal_task_create_fn)0x0001e3d1u)
#define VTASK_DELAY      ((vtask_delay_fn)0x00031809u)
#define XTASK_GET_TICK   ((xtask_tick_fn)0x000350edu)
#define DEV_FIND_NAME    ((dev_find_name_fn)0x0000e311u)
#define DEV_OPEN_ID      ((dev_open_id_fn)0x0000e36du)
#define DEV_READ         ((dev_read_fn)0x0000e399u)
#define DEV_WRITE        ((dev_write_fn)0x0000e425u)
#else
/* ---- Verified N3 01.00.0900 AP Thumb-2 symbols (bit0 = 1) ---- */
#define STOCK_OMC_INIT   ((omc_init_fn)0x00028781u)
#define AP_LOG           ((ap_log_fn)0x0000587du)
#define KAL_TASK_CREATE  ((kal_task_create_fn)0x00023391u)
#define VTASK_DELAY      ((vtask_delay_fn)0x0003a7d9u)
#define XTASK_GET_TICK   ((xtask_tick_fn)0x0003f6e9u)
#define DEV_FIND_NAME    ((dev_find_name_fn)0x0000e4cdu)
#define DEV_OPEN_ID      ((dev_open_id_fn)0x0000e529u)
#define DEV_READ         ((dev_read_fn)0x0000e555u)
#define DEV_WRITE        ((dev_write_fn)0x0000e5e1u)
#endif

#define REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))

/* Cortex-M7 MPU registers */
#define MPU_RNR   0xe000ed98u
#define MPU_RBAR  0xe000ed9cu
#define MPU_RASR  0xe000eda0u

#ifdef TARGET_G3_1400
/* Live L1C dump base pointer (AP view of L1C DTCM 0x20002780), RXDFE_DUMP_CTRL & I/Q DMA buffer */
#define L1C_DUMP_BASE_PTR  0x71202780u
#define L1C_RXDFE_DUMP_CTL 0x71203634u
#else
/* Live L1C dump base pointer (AP view of L1C DTCM 0x20001ddc), RXDFE_DUMP_CTRL & I/Q DMA buffer */
#define L1C_DUMP_BASE_PTR  0x71201ddcu
#define L1C_RXDFE_DUMP_CTL 0x71202e64u
#endif
#define IQ_DUMP_FALLBACK   0x50020000u
#define IQ_DUMP_DST        0x731d8000u
#define IQ_DUMP_MAX        0x001e8000u  /* ~1.95 MiB (verified via shminfo @ 0x731b6850) */

/* Binary USB 3.0 protocol */
#define ODJI_MAGIC        0x494a444fu  /* "ODJI" little-endian */
#define CMD_PING          1u
#define CMD_R32           2u
#define CMD_W32           3u
#define CMD_READ_MEM      4u
#define CMD_IQ_CAPTURE    5u
#define CMD_BENCH_TX      6u
#define CMD_IQ_ARM_ONLY   7u
#define CMD_W32_BATCH     8u
#define CMD_TUNE_5G       9u
#define CMD_SET_BW        10u
#define CMD_SCAN_CH       11u
#define CMD_IQ_STREAM_I8     12u
#define CMD_IQ_STREAM_RAW    13u  /* a0=bytes, a1=ant_mask(4/8/0xc), a2=bw(0=keep,3=7.68M,4=15.36M), a3=tap(0/1=post,2=adc) */
#define CMD_RESTORE_DIGITAL  14u
#define CMD_GAIN_CTL         15u  /* a0=sub: 0=probe, 1=write_byte, 2=lock, 3=unlock */
#define CMD_FM_DEMOD         16u  /* a0=cap_bytes, a1=ant_mask(4/8), a2=decim(1/2), a3=rsvd */
#define CMD_FM_DEMOD_STREAM  17u  /* a0=total_out, a1=ant_mask(4/8), a2=bw(3/4), a3=decim(1/2) */
#define CMD_GAIN_TABLE_HOLD  18u  /* a0=sub: 0=enable, 1=disable, 2=status */

/* g_link_ctx base (AP view of L1C DTCM). Gain bytes at +0x11..+0x18, +0x2f..+0x30. */
#ifdef TARGET_G3_1400
#define G_LINK_CTX_BASE      0x712861acu
#else
#define G_LINK_CTX_BASE      0x71252a18u
#endif
#define G_LINK_CTX_PROBE_LEN 80u  /* bytes to read on probe */
#define CMD_IQ_DEMOD_S8      19u  /* a0=bytes, a1=ant_mask, a2=bw(0=keep), a3=word|tap<<8 */

#ifdef TARGET_G3_1400
#define G3_SCAN_SLOT0_A      0x71286ab0u  /* bw0 << 16 | nf0 (stock 0x00040a00) */
#define G3_SCAN_SLOT1_A      0x71286ab8u  /* nf1 << 16 | flag (stock 0x08560001) */
#define G3_SCAN_SLOT1_BW     0x71286abcu  /* bw1 (stock 0x00000005) */
#define G3_SCAN_SLOT0_B      0x71286ac4u  /* bw0 << 16 | nf0 mirror (stock 0x00040a00) */
#define G3_SCAN_SLOT1_B      0x71286ac8u  /* bw1 << 16 | nf1 mirror (stock 0x00050856) */
#define L1C_SCAN_BW          G3_SCAN_SLOT0_A
#define L1C_RF_CUR_NF        0x71248f7cu  /* cur_bw << 16 | cur_nf */
/* Gain table: 88 records × 56 bytes, step label at byte 3 of each record.
 * Firmware cycles steps 0x0a (clean) → 0x2d → 0xec on a 530 ms loop. */
#define GAIN_TABLE_ADDR      0x712161a4u
#define GAIN_TABLE_RECS      88u
#define GAIN_TABLE_REC_WORDS 14u           /* 0x38 bytes / 4 */
#define GAIN_STEP_CLEAN      0x0au
#else
#define L1C_SCAN_BW          0x7125331cu
#define L1C_SCAN_SLOT0       0x71253324u
#define L1C_SCAN_SLOT1       0x71253328u
#define L1C_RF_CUR_NF        0x71238dacu
#endif

struct __attribute__((packed)) odji_req {
    uint32_t magic;
    uint32_t cmd;
    uint32_t a0;
    uint32_t a1;
    uint32_t a2;
    uint32_t a3;
};

struct __attribute__((packed)) odji_rsp {
    uint32_t magic;
    uint32_t cmd;
    uint32_t status;
    uint32_t len;
};

/* kal_task_attr_t (40 bytes, verified at 0x00048790 & kal_task_create 0x23390) */
struct kal_task_attr {
    const char *name;
    void       *stack_buf;
    uint32_t    stack_size;
    uint32_t    priority;
    uint32_t    flags;
    void      (*entry)(void *);
    void       *arg;
    uint32_t    rsv[3];
};

static void    *g_task_handle;
static void    *g_fms_task_handle;
static void    *g_agc_task_handle;
static uint32_t g_mmio_buf[512];   /* 2 KiB scratch for safe 32-bit MMIO reads */
static uint8_t  g_rx_buf[2048];
static uint8_t  g_stream_buf[65536]; /* 64 KiB TX packing buffer in former LK SRAM 0x61180000 */

/* AGC override state: when g_agc_locked != 0, the main loop periodically writes
 * g_agc_gain_val to g_link_ctx gain bytes to override L1C stock AGC. */
static volatile uint32_t g_agc_locked;
static volatile uint8_t  g_agc_gain_val;    /* gain byte to write (0x00=max atten, 0xff=max gain) */
static volatile uint8_t  g_agc_gain_off;    /* offset within g_link_ctx to write (default 0x11) */
static volatile uint8_t  g_agc_gain_cnt;    /* number of consecutive bytes to write (default 1) */

/* Gain table hold: continuously write the clean step byte (0x0a) into
 * byte 3 of each gain record so the firmware's cycling has no effect.
 * Step-byte-only: 88 byte writes per tick, not the full 4.9 KB table
 * (full-table overwrites crashed the M7 USB link on hardware). */
#ifdef TARGET_G3_1400
static volatile uint32_t g_gain_hold_active;
static volatile uint32_t g_gain_hold_ready;
static uint32_t g_gain_hold_w0_snap;   /* word 0 of first record when step was clean */
#endif

/* FM discriminator state for on-radio demodulation */
static int16_t g_fm_prev_i, g_fm_prev_q;

static int usb_send_all(void *dev, const uint8_t *src, uint32_t len);

/* Map 0x73000000..0x733fffff (4 MiB SHARERAM/HARQRAM) RW via unused MPU region R12 */
static void map_shareram_mpu_r12(void)
{
    REG32(MPU_RNR)  = 12u;
    REG32(MPU_RBAR) = 0x73000000u | 0x10u | 12u;
    /* XN=1 (bit28), AP=3 full RW (bits26:24), TEX=0 C=0 B=0 S=0, SIZE=21 (4 MiB -> 0x2a), EN=1 */
    REG32(MPU_RASR) = 0x1308002bu;
    __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
}

/* Receive-only address write guard (adv25 F6): forbid TXDFE and CP/TX
 * reset/release regs. Shared with s2_sdr_agent.c via s2_addr_guard.h. */
static int is_write_forbidden(uint32_t addr)
{
    return s2_is_write_forbidden(addr);
}

static uint32_t get_live_dump_base(void)
{
    uint32_t base = REG32(L1C_DUMP_BASE_PTR);
    if (base < 0x50000000u || base > 0x53000000u || (base & 0xfffu) != 0u ||
        s2_is_write_range_forbidden(base, 0x60u)) {   /* writes +0x20..+0x5c */
        base = IQ_DUMP_FALLBACK;
    }
    return base;
}

/* Receive-only 5 GHz NF band validator (5.13-5.249 GHz & expanded Band 4: 5.4705-5.9695 GHz) */
static int is_valid_n3_5g_nf(uint32_t nf)
{
    if (nf >= 0x0810u && nf <= 0x0887u) return 1; /* 5130.0 .. 5249.0 MHz */
    if (nf >= 0x08ecu && nf <= 0x0adfu) return 1; /* 5470.5 .. 5969.5 MHz (all 48 analog FPV ch) */
    return 0;
}

static uint32_t set_bw_code(uint32_t bw)
{
#ifdef TARGET_G3_1400
    uint32_t w_ab0 = (REG32(G3_SCAN_SLOT0_A) & 0x0000ffffu) | (bw << 16);
    uint32_t w_ac4 = (REG32(G3_SCAN_SLOT0_B) & 0x0000ffffu) | (bw << 16);
    uint32_t w_ac8 = (REG32(G3_SCAN_SLOT1_B) & 0x0000ffffu) | (bw << 16);
    REG32(G3_SCAN_SLOT0_A)  = w_ab0;
    REG32(G3_SCAN_SLOT1_BW) = bw;
    REG32(G3_SCAN_SLOT0_B)  = w_ac4;
    REG32(G3_SCAN_SLOT1_B)  = w_ac8;
#else
    uint32_t cur = REG32(L1C_SCAN_BW);
    REG32(L1C_SCAN_BW) = (cur & 0x0000ffffu) | (bw << 16);
#endif
    __asm__ volatile("dsb sy\n\t" ::: "memory");
    return REG32(L1C_SCAN_BW);
}

static void restore_digital_stock(void)
{
#ifdef TARGET_G3_1400
    REG32(G3_SCAN_SLOT0_A)  = 0x00040a00u;
    REG32(G3_SCAN_SLOT1_A)  = 0x08560001u;
    REG32(G3_SCAN_SLOT1_BW) = 0x00000005u;
    REG32(G3_SCAN_SLOT0_B)  = 0x00040a00u;
    REG32(G3_SCAN_SLOT1_B)  = 0x00050856u;
#else
    set_bw_code(5u);
    REG32(L1C_SCAN_SLOT0) = 0x0a000200u;
    REG32(L1C_SCAN_SLOT1) = 0x00010856u;
#endif
    __asm__ volatile("dsb sy\n\t" ::: "memory");
}

static uint32_t tune_5g_sync(uint32_t nf, uint32_t *out_ms)
{
#ifdef TARGET_G3_1400
    uint32_t bw0 = REG32(G3_SCAN_SLOT0_A) & 0xffff0000u;
    uint32_t bw1 = REG32(G3_SCAN_SLOT1_B) & 0xffff0000u;
    uint32_t flg = REG32(G3_SCAN_SLOT1_A) & 0x0000ffffu;
    REG32(G3_SCAN_SLOT0_A) = bw0 | nf;
    REG32(G3_SCAN_SLOT1_A) = flg | (nf << 16);
    REG32(G3_SCAN_SLOT0_B) = bw0 | nf;
    REG32(G3_SCAN_SLOT1_B) = bw1 | nf;
#else
    uint32_t w0 = (REG32(L1C_SCAN_SLOT0) & 0x0000ffffu) | (nf << 16);
    uint32_t w1 = (REG32(L1C_SCAN_SLOT1) & 0xffff0000u) | nf;
    REG32(L1C_SCAN_SLOT0) = w0;
    REG32(L1C_SCAN_SLOT1) = w1;
#endif
    __asm__ volatile("dsb sy\n\t" ::: "memory");
    uint32_t cur = 0u;
    uint32_t ms = 0u;
    for (; ms < 800u; ms++) {
#ifdef TARGET_G3_1400
        cur = REG32(L1C_RF_CUR_NF) & 0xffffu;
#else
        cur = (REG32(L1C_RF_CUR_NF) >> 16) & 0xffffu;
#endif
        if (cur == nf) break;
        VTASK_DELAY(1);
    }
    if (cur == nf && ms > 0u) {
        VTASK_DELAY(35); /* RFIC PLL/AGC stays muted ~15-30 ms after CUR_NF updates */
    }
    if (out_ms) *out_ms = ms;
    return cur;
}

/* Fast 32-bit integer sqrt (no libgcc 64-bit helpers needed in -nostdlib Cortex-M7) */
static uint32_t isqrt32(uint32_t x)
{
    uint32_t r = 0u;
    uint32_t bit = 1u << 30;
    while (bit > x) bit >>= 2;
    while (bit != 0u) {
        if (x >= r + bit) {
            x -= r + bit;
            r = (r >> 1) + bit;
        } else {
            r >>= 1;
        }
        bit >>= 2;
    }
    return r;
}

/* Continuous gapless real-time int8 I/Q streamer from live SHARERAM ring (0x731d8000) */
static void run_iq_stream_i8(void *dev, uint32_t ant_sel, uint32_t decim,
                             uint32_t total_out_bytes, uint32_t shift)
{
    uint32_t base = get_live_dump_base();
    const uint32_t ring_base = IQ_DUMP_DST;
    const uint32_t ring_len  = 0x001e0000u; /* 1,966,080 B (16 x 122,880 B = 16 ms @ 10 MHz) */
    if (decim < 1u) decim = 1u;
    if (decim > 4u) decim = 4u;
    if (total_out_bytes == 0u) total_out_bytes = 0x00400000u; /* 4 MiB default */
    uint32_t ant_mask;
    uint32_t word_off;
    if (ant_sel <= 1u) {
        ant_mask = (ant_sel == 1u) ? 0x08u : 0x04u; /* legacy 0=ANT2, 1=ANT3 */
        word_off = 0u;
    } else {
        ant_mask = ant_sel & 0xffu;        /* extended: low byte = ant_mask */
        word_off = (ant_sel >> 8) & 1u;    /* bit8 = lane (0/1) */
    }

    /* Arm continuous circular DMA ring (post-filter tap=1) */
    REG32(L1C_RXDFE_DUMP_CTL + 0x00u) = 0u;
    REG32(base + 0x38u) = 1u;
    __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
    REG32(base + 0x38u) = 0u;
    REG32(base + 0x20u) = 0x55aau;
    REG32(base + 0x24u) = 0x00103100u;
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

    uint32_t t0 = XTASK_GET_TICK();
    struct odji_rsp hdr = { ODJI_MAGIC, CMD_IQ_STREAM_I8, t0, total_out_bytes };
    if (usb_send_all(dev, (const uint8_t *)&hdr, sizeof(hdr)) < 0) goto stop;

    /* Wait for DMA to start */
    for (uint32_t w = 0; w < 100u; w++) {
        uint32_t cur = REG32(base + 0x5cu);
        if (cur >= ring_base && cur < ring_base + ring_len) break;
        VTASK_DELAY(1);
    }

    uint32_t rd_off = 0u;
    uint32_t out_sent = 0u;
    uint32_t in_stride_bytes = 8u * decim; /* 8 B per 2-slot hardware word pair */
    uint32_t stalls = 0u;

    while (out_sent < total_out_bytes) {
        uint32_t wr = REG32(base + 0x5cu);
        if (wr < ring_base || wr >= ring_base + ring_len) {
            VTASK_DELAY(1);
            if (++stalls > 500u) break;
            continue;
        }
        uint32_t wr_off = (wr - ring_base) & ~7u;
        uint32_t avail = (wr_off >= rd_off) ? (wr_off - rd_off) : (ring_len - rd_off + wr_off);
        /* If producer lapped > 75% of ring, jump forward to avoid stale overwrite */
        if (avail > (ring_len * 3u) / 4u) {
            rd_off = (wr_off + ring_len - (ring_len / 4u)) % ring_len;
            rd_off &= ~7u;
            avail = ring_len / 4u;
        }
        /* Wait without sleeping an entire 1 ms tick unless ring is nearly empty */
        if (avail < in_stride_bytes * 256u) {
            if (avail < in_stride_bytes * 64u) VTASK_DELAY(1);
            if (++stalls > 2000u) break;
            continue;
        }
        stalls = 0u;

        /* Pack up to 65536 output bytes (32768 int8 IQ pairs) per USB bulk burst */
        uint32_t max_pairs = (total_out_bytes - out_sent) / 2u;
        if (max_pairs > 32768u) max_pairs = 32768u;
        uint32_t avail_pairs = avail / in_stride_bytes;
        if (max_pairs > avail_pairs) max_pairs = avail_pairs;
        if (max_pairs == 0u) continue;

        int8_t *dst = (int8_t *)g_stream_buf;
        if (decim == 2u && shift == 0u) {
            /* Fast unrolled path for 10 MHz -> 7.68 MSPS int8 streaming */
            for (uint32_t k = 0; k < max_pairs; k++) {
                uint32_t off0 = rd_off + word_off * 4u;
                uint32_t w0 = *(const volatile uint32_t *)(uintptr_t)(ring_base + off0);
                rd_off += 8u;
                if (rd_off >= ring_len) rd_off = 0u;
                uint32_t off1 = rd_off + word_off * 4u;
                uint32_t w1 = *(const volatile uint32_t *)(uintptr_t)(ring_base + off1);
                rd_off += 8u;
                if (rd_off >= ring_len) rd_off = 0u;
                int32_t ai = ((int32_t)(int16_t)(w0 & 0xffffu) + (int32_t)(int16_t)(w1 & 0xffffu)) >> 1;
                int32_t aq = ((int32_t)(int16_t)(w0 >> 16)     + (int32_t)(int16_t)(w1 >> 16))     >> 1;
                if (ai > 127) ai = 127; else if (ai < -128) ai = -128;
                if (aq > 127) aq = 127; else if (aq < -128) aq = -128;
                dst[2u * k]      = (int8_t)ai;
                dst[2u * k + 1u] = (int8_t)aq;
            }
        } else {
            for (uint32_t k = 0; k < max_pairs; k++) {
                int32_t acc_i = 0, acc_q = 0;
                for (uint32_t d = 0; d < decim; d++) {
                    uint32_t w = *(const volatile uint32_t *)(uintptr_t)(ring_base + rd_off + word_off * 4u);
                    acc_i += (int16_t)(w & 0xffffu);
                    acc_q += (int16_t)(w >> 16);
                    rd_off += 8u;
                    if (rd_off >= ring_len) rd_off = 0u;
                }
                if (decim == 2u) { acc_i >>= 1; acc_q >>= 1; }
                else if (decim == 4u) { acc_i >>= 2; acc_q >>= 2; }
                if (shift > 0u) { acc_i >>= shift; acc_q >>= shift; }
                if (acc_i > 127) acc_i = 127; else if (acc_i < -128) acc_i = -128;
                if (acc_q > 127) acc_q = 127; else if (acc_q < -128) acc_q = -128;
                dst[2u * k]      = (int8_t)acc_i;
                dst[2u * k + 1u] = (int8_t)acc_q;
            }
        }
        uint32_t nbytes = max_pairs * 2u;
        if (usb_send_all(dev, g_stream_buf, nbytes) < 0) break;
        out_sent += nbytes;
    }

stop:
    REG32(L1C_RXDFE_DUMP_CTL + 0x00u) = 0u;
    REG32(base + 0x38u) = 1u;
    __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
}

/* On-AP FM-S8 discriminator: phase-difference bytes from the live DMA ring.
 * a0=total bytes, a1=ant_mask, a2=bw_code (0=keep), a3=word | tap<<8 | invert<<16.
 * tap 0 = post-filter (default), 1 = raw ADC. 127 codes == pi radians; the E3T runs sync/colour/frame assembly. */
static void run_iq_demod_s8(void *dev, uint32_t total_out_bytes, uint32_t ant_mask,
                            uint32_t bw_code, uint32_t word_tap_inv)
{
    uint32_t base = get_live_dump_base();
    if (total_out_bytes == 0u) total_out_bytes = 0x00400000u; /* 4 MiB default */
    if (ant_mask == 0u) ant_mask = 0x04u;
    uint32_t word_off = word_tap_inv & 1u;
    uint32_t tap = ((word_tap_inv >> 8) & 1u) ? 0u : 1u; /* default post-filter */
    uint32_t invert = (word_tap_inv >> 16) & 1u;
    if (bw_code >= 1u && bw_code <= 6u) (void)set_bw_code(bw_code);

    const uint32_t ring_base = IQ_DUMP_DST;
    const uint32_t ring_len  = 0x001e0000u; /* 1,966,080 B (16 ms @ 10 MHz) */

    /* Arm continuous circular DMA ring. */
    REG32(L1C_RXDFE_DUMP_CTL + 0x00u) = 0u;
    REG32(base + 0x38u) = 1u;
    __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
    REG32(base + 0x38u) = 0u;
    REG32(base + 0x20u) = 0x55aau;
    REG32(base + 0x24u) = (tap ? 0x00103100u : 0x00123100u);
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
    REG32(L1C_RXDFE_DUMP_CTL + 0x00u) = 1u | (tap << 8) | ((ant_mask & 0xffu) << 16);

    uint32_t t0 = XTASK_GET_TICK();
    struct odji_rsp hdr = { ODJI_MAGIC, CMD_IQ_DEMOD_S8, t0, total_out_bytes };
    if (usb_send_all(dev, (const uint8_t *)&hdr, sizeof(hdr)) < 0) goto stop_s8;

    for (uint32_t w = 0; w < 100u; w++) {
        uint32_t cur = REG32(base + 0x5cu);
        if (cur >= ring_base && cur < ring_base + ring_len) break;
        VTASK_DELAY(1);
    }

    uint32_t rd_off = 0u, out_sent = 0u, stalls = 0u;
    int32_t pi = 0, pq = 0;
    int have_prev = 0;

    while (out_sent < total_out_bytes) {
        uint32_t wr = REG32(base + 0x5cu);
        if (wr < ring_base || wr >= ring_base + ring_len) {
            VTASK_DELAY(1);
            if (++stalls > 500u) break;
            continue;
        }
        uint32_t wr_off = (wr - ring_base) & ~7u;
        uint32_t avail = (wr_off >= rd_off) ? (wr_off - rd_off) : (ring_len - rd_off + wr_off);
        if (avail > (ring_len * 3u) / 4u) {
            rd_off = (wr_off + ring_len - (ring_len / 4u)) % ring_len;
            rd_off &= ~7u;
            avail = ring_len / 4u;
            have_prev = 0; /* producer lapped us: restart the discriminator */
        }
        if (avail < 8u * 256u) {
            if (avail < 8u * 64u) VTASK_DELAY(1);
            if (++stalls > 2000u) break;
            continue;
        }
        stalls = 0u;

        uint32_t max_samples = total_out_bytes - out_sent;
        if (max_samples > 65536u) max_samples = 65536u;
        uint32_t avail_samples = avail / 8u;
        if (max_samples > avail_samples) max_samples = avail_samples;
        if (max_samples == 0u) continue;

        int8_t *dst = (int8_t *)g_stream_buf;
        for (uint32_t k = 0; k < max_samples; k++) {
            uint32_t w = *(const volatile uint32_t *)(uintptr_t)(ring_base + rd_off + word_off * 4u);
            int16_t ci = (int16_t)(w & 0xffffu);
            int16_t cq = (int16_t)(w >> 16);
            int8_t ph;
            if (!have_prev) {
                ph = 0;
                have_prev = 1;
            } else {
                ph = odji_fm_s8_phase((int16_t)pi, (int16_t)pq, ci, cq);
                if (invert) ph = (int8_t)(-ph);
            }
            pi = ci;
            pq = cq;
            dst[k] = ph;
            rd_off += 8u;
            if (rd_off >= ring_len) rd_off = 0u;
        }
        if (usb_send_all(dev, g_stream_buf, max_samples) < 0) break;
        out_sent += max_samples;
    }

stop_s8:
    REG32(L1C_RXDFE_DUMP_CTL + 0x00u) = 0u;
    REG32(base + 0x38u) = 1u;
    __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
}

/* Zero-copy continuous raw 16-bit I/Q DMA streamer (CMD_IQ_STREAM_RAW):
 * Hands 64 KiB SHARERAM ring slices directly to CherryUSB DWC3 DMA without
 * Cortex-M7 CPU copying, bypassing the ~8.2 MB/s uncached AXI packing ceiling.
 * Designed for 7.68 MSPS (bw=3, 30.72 MB/s 1-ant) & 15.36 MSPS (bw=4, 61.44 MB/s 1-ant).
 */
static void run_iq_stream_raw(void *dev, uint32_t total_out_bytes, uint32_t ant_mask,
                              uint32_t bw_code, uint32_t tap_sel)
{
    uint32_t base = get_live_dump_base();
    if (total_out_bytes == 0u) total_out_bytes = 0x00400000u; /* 4 MiB default */
    if (ant_mask == 0u)        ant_mask        = 0x04u;       /* ANT2 single-ant default */
    uint32_t tap = (tap_sel == 2u) ? 0u : 1u;

    if (bw_code >= 1u && bw_code <= 6u) {
        (void)set_bw_code(bw_code);
    }

    const uint32_t ring_base = IQ_DUMP_DST;
    const uint32_t ring_len  = 0x00180000u; /* 1.5 MiB = 24 x 64 KiB aligned */

    REG32(L1C_RXDFE_DUMP_CTL + 0x00u) = 0u;
    REG32(base + 0x38u) = 1u;
    __asm__ volatile("dsb sy\n\t" ::: "memory");
    VTASK_DELAY(2);

    REG32(base + 0x38u) = 0u;
    REG32(base + 0x20u) = 0x55aau;
    REG32(base + 0x24u) = (tap ? 0x00103100u : 0x00123100u);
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
    REG32(L1C_RXDFE_DUMP_CTL + 0x00u) = 1u | (tap << 8) | (ant_mask << 16);

    uint32_t t0 = XTASK_GET_TICK();
    struct odji_rsp hdr = { ODJI_MAGIC, CMD_IQ_STREAM_RAW, t0, total_out_bytes };
    if (usb_send_all(dev, (const uint8_t *)&hdr, sizeof(hdr)) < 0) goto stop_raw;

    for (uint32_t w = 0; w < 100u; w++) {
        uint32_t cur = REG32(base + 0x5cu);
        if (cur >= ring_base && cur < ring_base + ring_len) break;
        VTASK_DELAY(1);
    }

    uint32_t rd_off = 0u;
    uint32_t out_sent = 0u;
    uint32_t stalls = 0u;

    while (out_sent < total_out_bytes) {
        uint32_t wr = REG32(base + 0x5cu);
        if (wr < ring_base || wr >= ring_base + ring_len) {
            VTASK_DELAY(1);
            if (++stalls > 500u) break;
            continue;
        }
        uint32_t wr_off = (wr - ring_base) & ~63u;
        uint32_t avail = (wr_off >= rd_off) ? (wr_off - rd_off) : (ring_len - rd_off + wr_off);
        if (avail > (ring_len * 3u) / 4u) {
            rd_off = ((wr_off + ring_len - (ring_len / 4u)) % ring_len) & ~63u;
            avail  = ring_len / 4u;
        }
        uint32_t rem = total_out_bytes - out_sent;
        uint32_t need = rem < 65536u ? rem : 65536u;
        if (avail < need) {
            if (avail < 16384u) VTASK_DELAY(1);
            if (++stalls > 2000u) break;
            continue;
        }
        stalls = 0u;

        /* Cap contiguous DMA slice at end of ring so zero-copy pointer never wraps */
        uint32_t contig = ring_len - rd_off;
        uint32_t chunk  = need;
        if (chunk > contig) chunk = contig;

        if (usb_send_all(dev, (const uint8_t *)(uintptr_t)(ring_base + rd_off), chunk) < 0) {
            break;
        }
        rd_off += chunk;
        if (rd_off >= ring_len) rd_off = 0u;
        out_sent += chunk;
    }

stop_raw:
    REG32(L1C_RXDFE_DUMP_CTL + 0x00u) = 0u;
    REG32(base + 0x38u) = 1u;
    __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
}

static int usb_send_all(void *dev, const uint8_t *src, uint32_t len)
{
    uint32_t sent = 0;
    uint32_t retries = 0;
    uint32_t spins = 0;
    while (sent < len) {
        uint32_t chunk = len - sent;
        if (chunk > 65536u) chunk = 65536u;
        int n = DEV_WRITE(dev, 0, src + sent, chunk);
        if (n > 0) {
            sent += (uint32_t)n;
            retries = 0;
            spins = 0;
        } else {
            /* Driver queue full. Sleeping a whole 1 ms tick on every "busy"
             * capped throughput at ~one queue-full per tick (~16-20 MB/s,
             * ~100 ms per 2 MB dump). Retry immediately for a while first:
             * the queue drains in tens of microseconds at USB speed. Only
             * after ~4096 busy spins do we yield a tick (as before), so the
             * 500-tick give-up still bounds a stalled host. */
            if (++spins < 4096u) continue;
            spins = 0;
            if (++retries > 500u) return -1;
            VTASK_DELAY(1);
        }
    }
    return (int)sent;
}

static void send_rsp(void *dev, uint32_t cmd, uint32_t status,
                     const void *payload, uint32_t len)
{
    struct odji_rsp hdr;
    hdr.magic  = ODJI_MAGIC;
    hdr.cmd    = cmd;
    hdr.status = status;
    hdr.len    = len;
    if (usb_send_all(dev, (const uint8_t *)&hdr, sizeof(hdr)) < 0) return;
    if (len > 0 && payload != NULL) {
        usb_send_all(dev, (const uint8_t *)payload, len);
    }
}

/* Trigger Hardware I/Q Dump Engine (via live base *(0x71201ddc)) + L1C RXDFE_DUMP_CTRL
 * (0x71202e64) into SHARERAM 0x731d8000.
 *
 * Live-verified on DJI Goggles N3 (01.00.0900):
 *  - RXDFE post-filter (30.72 MSPS/ant, DC-removed): cfg = 0x00103100, tap = 1
 *  - RXDFE raw ADC     (61.44 MSPS/ant):             cfg = 0x00123100, tap = 0
 *  - ant_mask (a2): 0x0c = ANT2+ANT3 (2x2 MIMO, 245,760 B/ms @ tap=1),
 *                   0x04 = ANT2 only (122,880 B/ms @ tap=1),
 *                   0x08 = ANT3 only (122,880 B/ms @ tap=1)
 *  - sf_count (a3): subframe count to capture (0 = auto from len, 0xffff = continuous)
 */
static uint32_t run_iq_capture(uint32_t cfg, uint32_t len, uint32_t ant_mask, uint32_t sf_count,
                               uint32_t timeout_ms, uint32_t *out_st)
{
    uint32_t base = get_live_dump_base();
    if (cfg == 0u)      cfg      = 0x00103100u; /* RXDFE post-filter (30.72 MSPS, DC-removed) */
    if (len == 0u)      len      = 0x00078000u; /* 491,520 B = 2 ms x 2 antennas @ 30.72 MSPS */
    if (len > IQ_DUMP_MAX) len   = IQ_DUMP_MAX;
    if (ant_mask == 0u) ant_mask = 0x0cu;       /* ANT2 + ANT3 (N3 active 2x2 MIMO chains) */
    if (sf_count == 0u) sf_count = 0xffffu;
    if (timeout_ms == 0u) timeout_ms = 250u;

    uint32_t tap = ((cfg & 0x00020000u) == 0u) ? 1u : 0u; /* bit17=0 -> post-filter, bit17=1 -> raw ADC */

    /* 1. Stop any previous RXDFE dump and release latched stop bit (+0x38) */
    REG32(L1C_RXDFE_DUMP_CTL + 0x00u) = 0u;
    REG32(base + 0x38u) = 1u;
    __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
    REG32(base + 0x38u) = 0u;

    /* 2. Arm Channel 1 hardware DMA ring (keep Channel 0 +0x08/+0x14/+0x18 untouched!) */
    REG32(base + 0x20u) = 0x55aau;
    REG32(base + 0x24u) = cfg;
    REG32(base + 0x28u) = len;
    REG32(base + 0x2cu) = IQ_DUMP_DST;
    (void)REG32(base + 0x5cu);
    REG32(base + 0x5cu) = 0u;
    REG32(base + 0x30u) = 1u;
    __asm__ volatile("isb sy\n\tdsb sy\n\t" ::: "memory");
    REG32(base + 0x30u) = 0u;

    /* 3. Enable L1C RXDFE_DUMP_CTRL so L1C sets descriptor +0x9c bit 5 on active RXDFE2/3 */
    REG32(L1C_RXDFE_DUMP_CTL + 0x04u) = 0u;
    REG32(L1C_RXDFE_DUMP_CTL + 0x08u) = (sf_count & 0xffffu);
    REG32(L1C_RXDFE_DUMP_CTL + 0x0cu) = 0u;
    REG32(L1C_RXDFE_DUMP_CTL + 0x10u) = 0u; /* countdown=0, dumped_sf=0 */
    REG32(L1C_RXDFE_DUMP_CTL + 0x14u) = 0u;
    REG32(L1C_RXDFE_DUMP_CTL + 0x20u) = 0u;
    __asm__ volatile("dsb sy\n\t" ::: "memory");
    REG32(L1C_RXDFE_DUMP_CTL + 0x00u) = 1u | (tap << 8) | ((ant_mask & 0xffu) << 16);

    /* 4. Wait until hardware DMA fills full len (wrap or end) or sf_count completes & settles */
    uint32_t st = 0u;
    uint32_t prev_st = 0u;
    uint32_t wrapped = 0u;
    uint32_t settle = 0u;
    for (uint32_t t = 0; t < timeout_ms; t++) {
        st = REG32(base + 0x5cu);
        if (st >= IQ_DUMP_DST) {
            if (prev_st > st) {
                wrapped = 1u;
                break;
            }
            if (st >= IQ_DUMP_DST + len) break;
            if (sf_count != 0xffffu) {
                uint32_t done_sf = (REG32(L1C_RXDFE_DUMP_CTL + 0x10u) >> 16) & 0xffu;
                if (done_sf >= sf_count && st > IQ_DUMP_DST) {
                    if (st == prev_st) {
                        if (++settle >= 3u) break;
                    } else {
                        settle = 0u;
                    }
                }
            }
            prev_st = st;
        }
        VTASK_DELAY(1);
    }

    /* 5. Clean freeze so SHARERAM snapshot is 100% coherent during USB3 readout */
    REG32(L1C_RXDFE_DUMP_CTL + 0x00u) = 0u;
    REG32(base + 0x38u) = 1u;
    __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");

    if (out_st) *out_st = wrapped ? (st | 1u) : st;
    return len;
}

#ifdef ODJI_PROBE
/* ======================================================================
 * Stage 1 read-only probe (findings/sdr/streaming-redesign-plan.md, section 4).
 * Built only with -DODJI_PROBE (-> s2_ap_hook_g3_probe.bin); the default
 * build does not contain any of this and stays byte-identical.
 *
 * Everything here reads. The only writes are
 *   - the probe's own scratch in hook RAM (g_stream_buf / g_mmio_buf / g_pr_*),
 *   - the two architectural selector registers MPU_RNR and CSSELR, which must
 *     be written to read the MPU region table and the cache geometry. Both
 *     are saved, used with interrupts masked for a few instructions, and put
 *     back. No MPU region, cache, clock, debug or radio register is changed.
 * No probe command takes a host-supplied address: memory is picked by index
 * and every firmware-specific address comes from s2_fw_profile.h.
 * Before a region is read it is checked against the live MPU table, so a
 * wrong profile address gives an error reply instead of a fault.
 * ====================================================================== */
#include "s2_fw_profile.h"

_Static_assert(FW_IQ_DUMP_DST == IQ_DUMP_DST && FW_IQ_DUMP_MAX == IQ_DUMP_MAX &&
               FW_L1C_RF_CUR_NF == L1C_RF_CUR_NF && FW_L1C_RXDFE_DUMP_CTL == L1C_RXDFE_DUMP_CTL &&
               FW_L1C_DUMP_BASE_PTR == L1C_DUMP_BASE_PTR,
               "s2_fw_profile.h does not match the constants this hook was built with");

#define CMD_SYSINFO     0x30u  /* a0 = page: 0 identity/CPU/clock/DEV_READ stats, 1 MPU region table */
#define CMD_MEMBENCH    0x31u  /* a0 = region index, a1 = method, a2 = blocks */
#define CMD_USBBENCH    0x32u  /* a0 = total bytes (0 = result of the last run), a1 = bytes per DEV_WRITE, a2 = flags */
#define CMD_AGC_SNAP    0x33u  /* a0 = snapshots, a1 = ticks between snapshots, a2 = 0 full records / 1 compact */
#define PROBE_VERSION   0x00010001u
#define PROBE_ERR_UNPRIV 0xe0000005u /* task is unprivileged: system registers not readable */
#define PROBE_ERR_MPU    0xe0000006u /* region not readable under the live MPU table */

/* Architectural Cortex-M7 system registers (identical on every firmware, so not profiled) */
#define SCS_ACTLR     0xe000e008u
#define SYST_CSR      0xe000e010u
#define SYST_RVR      0xe000e014u
#define SYST_CVR      0xe000e018u
#define SYST_CALIB    0xe000e01cu
#define SCB_CPUID     0xe000ed00u
#define SCB_CCR       0xe000ed14u
#define SCB_CLIDR     0xe000ed78u
#define SCB_CTR       0xe000ed7cu
#define SCB_CCSIDR    0xe000ed80u
#define SCB_CSSELR    0xe000ed84u
#define MPU_TYPE      0xe000ed90u
#define MPU_CTRL      0xe000ed94u
#define DCB_DEMCR     0xe000edfcu
#define DWT_CTRL      0xe0001000u
#define DWT_CYCCNT    0xe0001004u
#define SCB_ITCMCR    0xe000ef90u
#define SCB_DTCMCR    0xe000ef94u
#define SCB_CACR      0xe000ef9cu

static struct {
    uint32_t calls, neg, zero, runt, ok, max_ticks, sum_ticks, last_n;
} g_pr_rd;                        /* how DEV_READ behaves (blocking or polling) */
static uint32_t g_pr_mpu[35];     /* MPU_TYPE, MPU_CTRL, 16 x (RBAR, RASR), RNR as found */
static uint32_t g_pr_ub[24];      /* result of the last USBBENCH */
static uint32_t g_pr_rvr1;        /* SysTick reload + 1 = core cycles per OS tick (0 = unknown) */

static uint32_t pr_control(void)
{
    uint32_t v;
    __asm__ volatile("mrs %0, CONTROL" : "=r"(v));
    return v;
}
static uint32_t pr_irq_save(void)
{
    uint32_t v;
    __asm__ volatile("mrs %0, PRIMASK\n\tcpsid i" : "=r"(v) : : "memory");
    return v;
}
static void pr_irq_restore(uint32_t v)
{
    __asm__ volatile("msr PRIMASK, %0" : : "r"(v) : "memory");
}

/* Read the MPU region table. RNR is a selector only; it is restored. */
static void pr_read_mpu(void)
{
    uint32_t n = (REG32(MPU_TYPE) >> 8) & 0xffu;
    if (n > 16u) n = 16u;
    g_pr_mpu[0] = REG32(MPU_TYPE);
    g_pr_mpu[1] = REG32(MPU_CTRL);
    uint32_t pm = pr_irq_save();
    uint32_t rnr = REG32(MPU_RNR);
    for (uint32_t i = 0; i < n; i++) {
        REG32(MPU_RNR) = i;
        g_pr_mpu[2u + 2u * i] = REG32(MPU_RBAR);
        g_pr_mpu[3u + 2u * i] = REG32(MPU_RASR);
    }
    REG32(MPU_RNR) = rnr;
    pr_irq_restore(pm);
    g_pr_mpu[34] = rnr;
}

/* 1 if privileged code may read address a under the table in g_pr_mpu */
static int pr_addr_readable(uint32_t a)
{
    uint32_t n = (g_pr_mpu[0] >> 8) & 0xffu;
    if (n > 16u) n = 16u;
    if ((g_pr_mpu[1] & 1u) == 0u) return 1;               /* MPU off: default map */
    for (uint32_t i = n; i-- > 0u; ) {                     /* highest region number wins */
        uint32_t rbar = g_pr_mpu[2u + 2u * i], rasr = g_pr_mpu[3u + 2u * i];
        if ((rasr & 1u) == 0u) continue;
        uint32_t sz = (rasr >> 1) & 0x1fu;                 /* region is 2^(sz+1) bytes */
        if (sz < 4u) continue;
        uint32_t base = 0u, sub;
        if (sz < 31u) {
            uint32_t mask = (2u << sz) - 1u;
            base = rbar & ~0x1fu & ~mask;
            if ((a & ~mask) != base) continue;
        }
        if (sz >= 7u) {                                    /* 8 sub-regions from 256 bytes up */
            sub = ((a - base) >> (sz - 2u)) & 7u;
            if ((rasr >> (8u + sub)) & 1u) continue;       /* disabled: next lower region decides */
        }
        uint32_t ap = (rasr >> 24) & 7u;
        return ap != 0u && ap != 4u;
    }
    return (g_pr_mpu[1] & 4u) != 0u;                       /* background map needs PRIVDEFENA */
}
static int pr_range_readable(uint32_t addr, uint32_t len)
{
    if (len == 0u || addr + len < addr) return 0;
    for (uint32_t a = addr & ~31u; a < addr + len; a += 32u)
        if (!pr_addr_readable(a)) return 0;
    return 1;
}

/* Common entry for every probe command: 0 = system registers are readable */
static int pr_enter(void)
{
    if (pr_control() & 1u) { g_pr_rvr1 = 0u; return -1; }
    pr_read_mpu();
    g_pr_rvr1 = (REG32(SYST_RVR) & 0x00ffffffu) + 1u;
    return 0;
}

/* Free-running core-cycle time (mod 2^32). The OS tick is SysTick on the
 * processor clock, so: tick * (RVR+1) + cycles into the current tick. */
static uint32_t pr_cyc(void)
{
    uint32_t c, t;
    if (g_pr_rvr1 == 0u) return XTASK_GET_TICK();
    do {
        c = REG32(SYST_CVR);
        t = XTASK_GET_TICK();
    } while (REG32(SYST_CVR) > c);       /* a tick boundary passed in between: retry */
    return t * g_pr_rvr1 + (g_pr_rvr1 - 1u - c);
}

static void pr_note_dev_read(int n, uint32_t ticks)
{
    g_pr_rd.calls++;
    if (n < 0) g_pr_rd.neg++;
    else if (n == 0) g_pr_rd.zero++;
    else if (n < (int)sizeof(struct odji_req)) g_pr_rd.runt++;
    else g_pr_rd.ok++;
    if (ticks > g_pr_rd.max_ticks) g_pr_rd.max_ticks = ticks;
    g_pr_rd.sum_ticks += ticks;
    g_pr_rd.last_n = (uint32_t)n;
}

/* SYSINFO page 0 -> 64 words (layout mirrored in sdr/s2_probe_report.py) */
static void pr_sysinfo0(uint32_t *w, int priv)
{
    static const char id[] = FW_PROFILE_ID;
    extern uint32_t __bss_start, __bss_end;
    uint32_t i;
    for (i = 0; i < 64u; i++) w[i] = 0u;
    w[0] = PROBE_VERSION;
    for (i = 0; i < 16u && i < sizeof(id); i++) ((uint8_t *)&w[1])[i] = (uint8_t)id[i];
    w[5] = pr_control();
    w[7] = XTASK_GET_TICK();
    if (priv) {
        w[6] |= 1u;
        w[8]  = REG32(SCB_CPUID);
        w[9]  = REG32(SCB_CCR);
        w[10] = REG32(SCB_CTR);
        w[11] = REG32(SCB_CLIDR);
        {   /* cache geometry: CSSELR is a selector only; it is restored */
            uint32_t pm = pr_irq_save();
            uint32_t sel = REG32(SCB_CSSELR);
            w[12] = sel;
            w[13] = REG32(SCB_CCSIDR);
            REG32(SCB_CSSELR) = 0u;
            __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
            w[14] = REG32(SCB_CCSIDR);          /* L1 data cache */
            REG32(SCB_CSSELR) = 1u;
            __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
            w[15] = REG32(SCB_CCSIDR);          /* L1 instruction cache */
            REG32(SCB_CSSELR) = sel;
            __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
            pr_irq_restore(pm);
        }
        w[16] = g_pr_mpu[0];
        w[17] = g_pr_mpu[1];
        w[18] = g_pr_mpu[34];
        w[19] = REG32(SYST_CSR);
        w[20] = REG32(SYST_RVR);
        w[21] = REG32(SYST_CVR);
        w[22] = REG32(SYST_CALIB);
        w[23] = REG32(DCB_DEMCR);
        if (w[23] & (1u << 24)) {               /* DWT only when trace is already on */
            w[6] |= 2u;
            w[24] = REG32(DWT_CTRL);
            w[25] = REG32(DWT_CYCCNT);
        }
        w[26] = REG32(SCB_ITCMCR);
        w[27] = REG32(SCB_DTCMCR);
        w[28] = REG32(SCB_CACR);
        w[29] = REG32(SCS_ACTLR);
        if (pr_range_readable(FW_CRG_CLK_SRC, 4u) && pr_range_readable(FW_CRG_CLK_DIV_CORE, 4u) &&
            pr_range_readable(FW_CRG_CLK_DIV_AUX, 4u)) {
            w[6] |= 4u;
            w[30] = REG32(FW_CRG_CLK_SRC);
            w[31] = REG32(FW_CRG_CLK_DIV_CORE);
            w[32] = REG32(FW_CRG_CLK_DIV_AUX);
        }
        {   /* core clock against the OS tick: SysTick wraps and cycles over 8 ticks */
            VTASK_DELAY(1);
            uint32_t t0 = XTASK_GET_TICK();
            uint32_t c0 = REG32(SYST_CVR), prev = c0, wraps = 0u, iters = 0u;
            while ((XTASK_GET_TICK() - t0) < 8u && iters < 20000000u) {
                uint32_t c = REG32(SYST_CVR);
                if (c > prev) wraps++;
                prev = c;
                iters++;
            }
            uint32_t c1 = REG32(SYST_CVR);
            if (c1 > prev) wraps++;
            w[33] = XTASK_GET_TICK() - t0;
            w[34] = wraps;
            w[35] = wraps * g_pr_rvr1 + c0 - c1;
            w[36] = iters;
        }
    }
    w[40] = g_pr_rd.calls;
    w[41] = g_pr_rd.neg;
    w[42] = g_pr_rd.zero;
    w[43] = g_pr_rd.runt;
    w[44] = g_pr_rd.ok;
    w[45] = g_pr_rd.max_ticks;
    w[46] = g_pr_rd.sum_ticks;
    w[47] = g_pr_rd.last_n;
    w[48] = (uint32_t)(uintptr_t)&__bss_start;
    w[49] = (uint32_t)(uintptr_t)&__bss_end;
    w[50] = (uint32_t)(uintptr_t)&i;            /* task stack */
    w[51] = (uint32_t)(uintptr_t)g_stream_buf;
    w[52] = get_live_dump_base();
    w[53] = XTASK_GET_TICK();
}

/* ---- MEMBENCH read loops: 8 words per pass, xor-folded so every method does
 * the same arithmetic; r0 = address, r1 = passes (> 0) ---- */
__attribute__((naked, noinline)) static uint32_t pr_rd_ldr8(const void *p, uint32_t passes)
{
    __asm__("movs r2, #0\n"
            "1:\n"
            "ldr r3, [r0], #4\n eors r2, r3\n ldr r3, [r0], #4\n eors r2, r3\n"
            "ldr r3, [r0], #4\n eors r2, r3\n ldr r3, [r0], #4\n eors r2, r3\n"
            "ldr r3, [r0], #4\n eors r2, r3\n ldr r3, [r0], #4\n eors r2, r3\n"
            "ldr r3, [r0], #4\n eors r2, r3\n ldr r3, [r0], #4\n eors r2, r3\n"
            "subs r1, #1\n bne 1b\n"
            "mov r0, r2\n bx lr\n");
}
__attribute__((naked, noinline)) static uint32_t pr_rd_ldm8(const void *p, uint32_t passes)
{
    __asm__("push {r4-r11}\n movs r2, #0\n"
            "1:\n"
            "ldmia r0!, {r4-r11}\n"
            "eors r2, r4\n eors r2, r5\n eors r2, r6\n eors r2, r7\n"
            "eor r2, r2, r8\n eor r2, r2, r9\n eor r2, r2, r10\n eor r2, r2, r11\n"
            "subs r1, #1\n bne 1b\n"
            "mov r0, r2\n pop {r4-r11}\n bx lr\n");
}
__attribute__((naked, noinline)) static uint32_t pr_rd_none8(const void *p, uint32_t passes)
{
    __asm__("movs r2, #0\n mov r3, r0\n"      /* same loop, no loads: the overhead to subtract */
            "1:\n"
            "eors r2, r3\n eors r2, r3\n eors r2, r3\n eors r2, r3\n"
            "eors r2, r3\n eors r2, r3\n eors r2, r3\n eors r2, r3\n"
            "subs r1, #1\n bne 1b\n"
            "mov r0, r2\n bx lr\n");
}
__attribute__((naked, noinline)) static uint32_t pr_copy8(const void *src, uint32_t passes, void *dst)
{
    __asm__("push {r4-r11}\n"
            "1:\n"
            "ldmia r0!, {r4-r11}\n stmia r2!, {r4-r11}\n"
            "subs r1, #1\n bne 1b\n"
            "mov r0, r4\n pop {r4-r11}\n bx lr\n");
}
static uint32_t pr_rd_c(const volatile uint32_t *p, uint32_t words)
{
    uint32_t acc = 0u;                    /* the loop shape the stream packers use today */
    for (uint32_t k = 0; k < words; k++) acc ^= p[k];
    return acc;
}

/* MEMBENCH -> 16 words. Regions: 0 SHARERAM clean ring window (MPU R12),
 * 1 hook RAM (former LK SRAM), 2 AP ITCM (hook code window), 3 L1C DTCM (AGC
 * records, AP view). Methods: 0 C word loop, 1 LDR x8, 2 LDM 8 words,
 * 3 LDM+STM copy into hook RAM, 4 no loads (loop overhead). */
static uint32_t pr_membench(uint32_t region, uint32_t method, uint32_t blocks, uint32_t *w)
{
    uint32_t base, words;
    for (uint32_t i = 0; i < 16u; i++) w[i] = 0u;
    switch (region) {
    case 0: base = FW_IQ_DUMP_DST + FW_IQ_JUNK_HI; words = 2048u; break;
    case 1: base = (uint32_t)(uintptr_t)g_stream_buf; words = 2048u; break;
    case 2: base = FW_HOOK_LOAD_ADDR; words = 1024u; break;
    case 3: base = FW_AGC_RF_RECORDS;
            words = ((FW_AGC_RF_RECORD_STRIDE * FW_AGC_RF_RECORD_COUNT) / 4u) & ~7u; break;
    default: return 0xe0000002u;
    }
    if (method > 4u) return 0xe0000002u;
    if (region == 0u && !s2_range_in(base, words * 4u, IQ_DUMP_DST, IQ_DUMP_DST + IQ_DUMP_MAX))
        return 0xe0000002u;
    if (region == 3u && !s2_is_read_allowed(base, words * 4u)) return 0xe0000002u;
    if (!pr_range_readable(base, words * 4u)) return PROBE_ERR_MPU;
    if (blocks == 0u) blocks = 16u;
    if (blocks > 64u) blocks = 64u;
    uint32_t mn = 0xffffffffu, mx = 0u, sum = 0u, fold = 0u;
    uint32_t ovh = pr_cyc();
    ovh = pr_cyc() - ovh;
    uint32_t t0 = XTASK_GET_TICK();
    for (uint32_t b = 0; b < blocks; b++) {
        uint32_t c0 = pr_cyc();
        switch (method) {
        case 0: fold ^= pr_rd_c((const volatile uint32_t *)(uintptr_t)base, words); break;
        case 1: fold ^= pr_rd_ldr8((const void *)(uintptr_t)base, words / 8u); break;
        case 2: fold ^= pr_rd_ldm8((const void *)(uintptr_t)base, words / 8u); break;
        case 3: fold ^= pr_copy8((const void *)(uintptr_t)base, words / 8u, g_stream_buf + 32768u); break;
        default: fold ^= pr_rd_none8((const void *)(uintptr_t)base, words / 8u); break;
        }
        uint32_t d = pr_cyc() - c0;
        if (d < mn) mn = d;
        if (d > mx) mx = d;
        sum += d;
    }
    w[0] = region; w[1] = method; w[2] = words; w[3] = blocks;
    w[4] = mn; w[5] = mx; w[6] = sum; w[7] = fold;
    w[8] = XTASK_GET_TICK() - t0; w[9] = g_pr_rvr1; w[10] = base; w[11] = ovh;
    return 0u;
}

/* USBBENCH: stream `total` bytes from hook RAM (not SHARERAM), `chunk` bytes
 * offered per DEV_WRITE, and record what DEV_WRITE accepts and how long it
 * takes. Every DEV_WRITE piece starts with {seq, ~seq}; with flags bit0 the
 * two words are overwritten right after DEV_WRITE returns, so the host can
 * tell whether the driver copied the data or kept a reference to the buffer. */
static void pr_usbbench(void *dev, uint32_t total, uint32_t chunk, uint32_t flags)
{
    uint32_t *buf = (uint32_t *)(void *)g_stream_buf;
    uint32_t *r = g_pr_ub;
    if (total > 0x01000000u) total = 0x01000000u;          /* 16 MiB */
    if (chunk == 0u || chunk > sizeof(g_stream_buf)) chunk = sizeof(g_stream_buf);
    chunk &= ~3u;
    if (chunk < 64u) chunk = 64u;
    for (uint32_t i = 0; i < 24u; i++) r[i] = 0u;
    for (uint32_t i = 0; i < sizeof(g_stream_buf) / 4u; i++) buf[i] = 0xb5000000u | i;
    r[0] = total; r[1] = chunk; r[2] = flags; r[9] = 0xffffffffu; r[13] = 0xffffffffu; r[16] = g_pr_rvr1;
    struct odji_rsp hdr = { ODJI_MAGIC, CMD_USBBENCH, XTASK_GET_TICK(), total };
    if (usb_send_all(dev, (const uint8_t *)&hdr, sizeof(hdr)) < 0) { r[17] = 2u; return; }
    uint32_t sent = 0u, seq = 0u, spins = 0u, retries = 0u;
    uint32_t t0 = XTASK_GET_TICK(), cs = pr_cyc();
    while (sent < total) {
        uint32_t want = total - sent;
        if (want > chunk) want = chunk;
        buf[0] = seq; buf[1] = ~seq;
        uint32_t c0 = pr_cyc();
        int n = DEV_WRITE(dev, 0, g_stream_buf, want);
        uint32_t d = pr_cyc() - c0;
        if (n > 0) {
            if (flags & 1u) { buf[0] = 0xdeadbeefu; buf[1] = 0xdeadbeefu; }
            if (r[4] == 0u) r[11] = (uint32_t)n;           /* first accepted size */
            r[4]++;                                        /* calls that took data */
            if ((uint32_t)n < r[9]) r[9] = (uint32_t)n;
            if ((uint32_t)n > r[10]) r[10] = (uint32_t)n;
            if ((uint32_t)n == want) r[7]++;               /* took everything offered */
            if (d < r[13]) r[13] = d;
            if (d > r[14]) r[14] = d;
            r[15] += d;
            sent += (uint32_t)n; seq++; spins = 0u; retries = 0u;
        } else {
            if (r[5] == 0u) r[12] = (uint32_t)n;           /* first refusal code */
            r[5]++;                                        /* busy returns */
            r[18] += d;                                    /* cycles spent in refused calls */
            if (++spins < 4096u) continue;
            spins = 0u;
            if (++retries > 500u) { r[17] = 1u; break; }
            r[6]++;                                        /* 1-tick yields */
            VTASK_DELAY(1);
        }
    }
    r[3] = sent;
    r[8] = XTASK_GET_TICK() - t0;
    r[19] = pr_cyc() - cs;                                 /* whole run, core cycles (mod 2^32) */
}

/* AGC_SNAP: stream timestamped read-only copies of the L1C RF gain records
 * (FW_AGC_RF_RECORDS, the stock L1C rewrites them; never written here).
 * Packet = 8 header words {tick, cycle time, seq, CUR_NF word, scan slot 0,
 * RXDFE_DUMP_CTL word, dump write pointer, 0} + the records (mode 0), or
 * words 0 and 7 of every record (mode 1, small enough for one USB transfer). */
static void pr_agc_snap(void *dev, uint32_t count, uint32_t interval, uint32_t mode)
{
    const uint32_t rec_words = FW_AGC_RF_RECORD_STRIDE / 4u;
    const uint32_t all_words = rec_words * FW_AGC_RF_RECORD_COUNT;
    uint32_t words = mode ? 2u * FW_AGC_RF_RECORD_COUNT : all_words;
    uint32_t pkt = 32u + words * 4u;
    uint32_t base = get_live_dump_base();
    if (count == 0u) count = 256u;
    if (count > 16384u) count = 16384u;
    if (interval > 1000u) interval = 1000u;
    if (pkt > sizeof(g_stream_buf) || (FW_AGC_RF_RECORDS & 3u) != 0u || rec_words < 8u ||
        !s2_is_read_allowed(FW_AGC_RF_RECORDS, all_words * 4u)) {
        uint32_t err = 0xe0000002u;
        send_rsp(dev, CMD_AGC_SNAP, err, &err, 4u);
        return;
    }
    if (!pr_range_readable(FW_AGC_RF_RECORDS, all_words * 4u)) {
        uint32_t err = PROBE_ERR_MPU;
        send_rsp(dev, CMD_AGC_SNAP, err, &err, 4u);
        return;
    }
    struct odji_rsp hdr = { ODJI_MAGIC, CMD_AGC_SNAP, pkt, count * pkt };
    if (usb_send_all(dev, (const uint8_t *)&hdr, sizeof(hdr)) < 0) return;
    uint32_t *out = (uint32_t *)(void *)g_stream_buf;
    const volatile uint32_t *src = (const volatile uint32_t *)(uintptr_t)FW_AGC_RF_RECORDS;
    for (uint32_t seq = 0; seq < count; seq++) {
        out[0] = XTASK_GET_TICK();
        out[1] = pr_cyc();
        out[2] = seq;
        out[3] = REG32(FW_L1C_RF_CUR_NF);
        out[4] = REG32(L1C_SCAN_BW);
        out[5] = REG32(FW_L1C_RXDFE_DUMP_CTL);
        out[6] = REG32(base + 0x5cu);
        out[7] = 0u;
        if (mode) {
            for (uint32_t i = 0; i < FW_AGC_RF_RECORD_COUNT; i++) {
                out[8u + 2u * i]      = src[i * rec_words];
                out[8u + 2u * i + 1u] = src[i * rec_words + 7u];
            }
        } else {
            for (uint32_t i = 0; i < all_words; i++) out[8u + i] = src[i];
        }
        if (usb_send_all(dev, g_stream_buf, pkt) < 0) return;
        if (interval) VTASK_DELAY(interval);
    }
}
#endif /* ODJI_PROBE */
/* Capture I/Q, FM-demodulate on-die, send 8-bit signed baseband over USB.
 * Cuts USB payload to 1/8 of raw I/Q (1 byte/sample vs 8 bytes/sample),
 * dropping transfer time from ~90 ms to ~8 ms per capture.
 *
 * FM discriminator: cross = I[n-1]*Q[n] - Q[n-1]*I[n], normalized by
 * |z[n-1]|² to give amplitude-independent output ∝ sin(dφ).
 * For |dφ| < 1.3 rad (typical FM video deviation at 15.36 MSPS),
 * sin(dφ) ≈ dφ — good enough for the daemon's adaptive sync clamping.
 */
static void run_fm_demod_capture(void *dev, uint32_t cap_bytes, uint32_t ant_mask,
                                 uint32_t decim)
{
    if (cap_bytes == 0u)         cap_bytes = 0x000f0000u;
    if (cap_bytes > IQ_DUMP_MAX) cap_bytes = IQ_DUMP_MAX;
    if (ant_mask == 0u)          ant_mask  = 0x04u;
    if (decim == 0u || decim > 2u) decim   = 2u;

    uint32_t single_mask = (ant_mask == 0x08u) ? 0x08u : 0x04u;
    uint32_t word_off    = (single_mask == 0x08u) ? 1u : 0u;

    uint32_t st = 0u;
    run_iq_capture(0x00103100u, cap_bytes, single_mask, 0xffffu, 500u, &st);

    uint32_t valid = (st > IQ_DUMP_DST && (st & 1u) == 0u)
                   ? ((st - IQ_DUMP_DST) & ~7u) : cap_bytes;
    if (valid > cap_bytes) valid = cap_bytes;
    uint32_t n_samples = valid / 8u;
    uint32_t n_out     = n_samples / decim;

    struct odji_rsp hdr = { ODJI_MAGIC, CMD_FM_DEMOD, st, n_out };
    if (usb_send_all(dev, (const uint8_t *)&hdr, sizeof(hdr)) < 0) return;

    const volatile uint32_t *p = (const volatile uint32_t *)(uintptr_t)IQ_DUMP_DST;
    int16_t pi = g_fm_prev_i, pq = g_fm_prev_q;
    uint32_t si = 0u, sent = 0u;

    while (sent < n_out) {
        uint32_t chunk = n_out - sent;
        if (chunk > sizeof(g_stream_buf)) chunk = sizeof(g_stream_buf);

        int8_t *dst = (int8_t *)g_stream_buf;

        for (uint32_t k = 0; k < chunk; k++) {
            int32_t sum_cross = 0;
            uint32_t sum_e = 0u;

            for (uint32_t d = 0; d < decim; d++) {
                uint32_t w = p[2u * si + word_off];
                si++;
                int16_t ci = (int16_t)(w & 0xffffu);
                int16_t cq = (int16_t)(w >> 16);

                sum_cross += (int32_t)pi * cq - (int32_t)pq * ci;
                sum_e     += ((uint32_t)((int32_t)pi * pi) +
                              (uint32_t)((int32_t)pq * pq)) >> 4;
                pi = ci;
                pq = cq;
            }

            uint32_t es = sum_e >> 4;
            int32_t v;
            if (es > 3u) {
                v = ((sum_cross >> 8) * 100) / (int32_t)es;
            } else {
                v = 0;
            }
            if (v > 127) v = 127;
            if (v < -128) v = -128;
            dst[k] = (int8_t)v;
        }

        if (usb_send_all(dev, g_stream_buf, chunk) < 0) break;
        sent += chunk;
    }

    g_fm_prev_i = pi;
    g_fm_prev_q = pq;
}

/* Continuous DMA-ring FM-demodulated streamer (CMD_FM_DEMOD_STREAM):
 * Reads live I/Q from the hardware ring buffer, FM-demodulates on the M7,
 * and sends 8-bit baseband over USB in real time.
 *
 * At bw=4 (15.36 MSPS) with decim=2: output is 7.68 MSPS * 1 B = 7.68 MB/s,
 * which fits comfortably within the ~16 MB/s USB capacity.
 *
 * Uses unnormalized cross-product with adaptive shift for speed:
 * ~8 cycles/sample vs ~24 for the division-based capture version.
 */
static void run_fm_demod_stream(void *dev, uint32_t total_out_bytes, uint32_t ant_mask,
                                uint32_t bw_code, uint32_t decim)
{
    uint32_t base = get_live_dump_base();
    if (total_out_bytes == 0u) total_out_bytes = 0x00400000u;
    if (ant_mask == 0u)        ant_mask        = 0x04u;
    if (decim == 0u || decim > 4u) decim       = 2u;

    uint32_t single_mask = (ant_mask == 0x08u) ? 0x08u : 0x04u;
    uint32_t word_off    = (single_mask == 0x08u) ? 1u : 0u;

    if (bw_code >= 1u && bw_code <= 6u) {
        (void)set_bw_code(bw_code);
    }

    const uint32_t ring_base = IQ_DUMP_DST;
    const uint32_t ring_len  = 0x00180000u;

    REG32(L1C_RXDFE_DUMP_CTL + 0x00u) = 0u;
    REG32(base + 0x38u) = 1u;
    __asm__ volatile("dsb sy\n\t" ::: "memory");
    VTASK_DELAY(2);

    REG32(base + 0x38u) = 0u;
    REG32(base + 0x20u) = 0x55aau;
    REG32(base + 0x24u) = 0x00103100u;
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
    REG32(L1C_RXDFE_DUMP_CTL + 0x00u) = 1u | (1u << 8) | (single_mask << 16);

    uint32_t t0 = XTASK_GET_TICK();
    struct odji_rsp hdr = { ODJI_MAGIC, CMD_FM_DEMOD_STREAM, t0, total_out_bytes };
    if (usb_send_all(dev, (const uint8_t *)&hdr, sizeof(hdr)) < 0) goto stop_fms;

    for (uint32_t w = 0; w < 100u; w++) {
        uint32_t cur = REG32(base + 0x5cu);
        if (cur >= ring_base && cur < ring_base + ring_len) break;
        VTASK_DELAY(1);
    }

    /* Measure initial amplitude from first valid ring data to set output shift.
     * This makes the int8 output fill [-127, 127] regardless of gain level. */
    uint32_t fm_shift = 12u;
    {
        uint32_t wr0 = REG32(base + 0x5cu);
        if (wr0 >= ring_base + 2048u) {
            uint32_t e_acc = 0u;
            const volatile uint32_t *cal = (const volatile uint32_t *)(uintptr_t)ring_base;
            for (uint32_t k = 0; k < 256u; k++) {
                uint32_t cw = cal[2u * k + word_off];
                int16_t ci = (int16_t)(cw & 0xffffu);
                int16_t cq = (int16_t)(cw >> 16);
                e_acc += ((uint32_t)((int32_t)ci * ci) +
                          (uint32_t)((int32_t)cq * cq)) >> 8;
            }
            uint32_t avg_e8 = e_acc >> 8;
            if      (avg_e8 > 200000u) fm_shift = 20u;
            else if (avg_e8 > 50000u)  fm_shift = 18u;
            else if (avg_e8 > 10000u)  fm_shift = 16u;
            else if (avg_e8 > 2000u)   fm_shift = 14u;
            else if (avg_e8 > 500u)    fm_shift = 12u;
            else if (avg_e8 > 100u)    fm_shift = 10u;
            else                       fm_shift = 8u;
        }
    }

    uint32_t rd_off = 0u;
    uint32_t out_sent = 0u;
    uint32_t stalls = 0u;
    uint32_t in_stride = 8u * decim;
    int16_t pi = g_fm_prev_i, pq = g_fm_prev_q;

    while (out_sent < total_out_bytes) {
        uint32_t wr = REG32(base + 0x5cu);
        if (wr < ring_base || wr >= ring_base + ring_len) {
            VTASK_DELAY(1);
            if (++stalls > 500u) break;
            continue;
        }
        uint32_t wr_off = (wr - ring_base) & ~7u;
        uint32_t avail = (wr_off >= rd_off)
                       ? (wr_off - rd_off) : (ring_len - rd_off + wr_off);
        if (avail > (ring_len * 3u) / 4u) {
            rd_off = (wr_off + ring_len - (ring_len / 4u)) % ring_len;
            rd_off &= ~7u;
            avail = ring_len / 4u;
        }
        if (avail < in_stride * 256u) {
            if (avail < in_stride * 64u) VTASK_DELAY(1);
            if (++stalls > 2000u) break;
            continue;
        }
        stalls = 0u;

        uint32_t max_out = (total_out_bytes - out_sent);
        if (max_out > sizeof(g_stream_buf)) max_out = sizeof(g_stream_buf);
        uint32_t avail_out = avail / in_stride;
        if (max_out > avail_out) max_out = avail_out;
        if (max_out == 0u) continue;

        int8_t *dst = (int8_t *)g_stream_buf;

        for (uint32_t k = 0; k < max_out; k++) {
            int32_t acc_cross = 0;
            for (uint32_t d = 0; d < decim; d++) {
                uint32_t w = *(const volatile uint32_t *)(uintptr_t)
                             (ring_base + rd_off + word_off * 4u);
                rd_off += 8u;
                if (rd_off >= ring_len) rd_off = 0u;

                int16_t ci = (int16_t)(w & 0xffffu);
                int16_t cq = (int16_t)(w >> 16);
                acc_cross += (int32_t)pi * cq - (int32_t)pq * ci;
                pi = ci;
                pq = cq;
            }

            int32_t v = acc_cross >> fm_shift;
            if (v > 127) v = 127;
            if (v < -128) v = -128;
            dst[k] = (int8_t)v;
        }

        if (usb_send_all(dev, g_stream_buf, max_out) < 0) break;
        out_sent += max_out;
    }

    g_fm_prev_i = pi;
    g_fm_prev_q = pq;

stop_fms:
    REG32(L1C_RXDFE_DUMP_CTL + 0x00u) = 0u;
    REG32(base + 0x38u) = 1u;
    __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
}

/* Read-modify-write a single byte within a 32-bit aligned L1C DTCM word.
 * Used for g_link_ctx gain bytes which are at non-aligned offsets. */
static void write_byte_at(uint32_t addr, uint8_t val)
{
    uint32_t aligned = addr & ~3u;
    uint32_t shift   = (addr & 3u) * 8u;
    uint32_t w       = REG32(aligned);
    w = (w & ~(0xffu << shift)) | ((uint32_t)val << shift);
    REG32(aligned) = w;
    __asm__ volatile("dsb sy\n\t" ::: "memory");
}

static uint8_t read_byte_at(uint32_t addr)
{
    uint32_t aligned = addr & ~3u;
    uint32_t shift   = (addr & 3u) * 8u;
    return (uint8_t)((REG32(aligned) >> shift) & 0xffu);
}

/* Quick IQ amplitude measurement: capture 2ms, compute RMS for both antennas.
 * Returns via out[0..3]: rms2, rms3, peak2, peak3 (all x100 scaled). */
static void quick_amp_measure(uint32_t *out)
{
    uint32_t base = get_live_dump_base();
    uint32_t st = 0u;
    uint32_t cap_len = 0x0003c000u; /* 2 ms @ 15.36 MSPS dual-ant */
    run_iq_capture(0x00103100u, cap_len, 0x0cu, 2u, 80u, &st);

    uint32_t valid = (st > IQ_DUMP_DST && (st & 1u) == 0u) ? ((st - IQ_DUMP_DST) & ~7u) : cap_len;
    if (valid > cap_len) valid = cap_len;
    uint32_t nsamp = valid / 8u;
    if (nsamp > 8192u) nsamp = 8192u;

    const volatile uint32_t *p = (const volatile uint32_t *)(uintptr_t)IQ_DUMP_DST;
    int32_t si2 = 0, sq2 = 0, si3 = 0, sq3 = 0;
    uint32_t n_dc = nsamp < 4096u ? nsamp : 4096u;
    for (uint32_t k = 0; k < n_dc; k++) {
        uint32_t w2 = p[2u * k], w3 = p[2u * k + 1u];
        si2 += (int16_t)(w2 & 0xffffu); sq2 += (int16_t)(w2 >> 16);
        si3 += (int16_t)(w3 & 0xffffu); sq3 += (int16_t)(w3 >> 16);
    }
    int32_t mi2 = n_dc ? si2 / (int32_t)n_dc : 0;
    int32_t mq2 = n_dc ? sq2 / (int32_t)n_dc : 0;
    int32_t mi3 = n_dc ? si3 / (int32_t)n_dc : 0;
    int32_t mq3 = n_dc ? sq3 / (int32_t)n_dc : 0;

    uint32_t acc2 = 0, acc3 = 0, pk2 = 0, pk3 = 0;
    for (uint32_t k = 0; k < nsamp; k++) {
        uint32_t w2 = p[2u * k], w3 = p[2u * k + 1u];
        int32_t d2i = (int16_t)(w2 & 0xffffu) - mi2;
        int32_t d2q = (int16_t)(w2 >> 16)     - mq2;
        int32_t d3i = (int16_t)(w3 & 0xffffu) - mi3;
        int32_t d3q = (int16_t)(w3 >> 16)     - mq3;
        uint32_t e2 = (uint32_t)(d2i * d2i + d2q * d2q);
        uint32_t e3 = (uint32_t)(d3i * d3i + d3q * d3q);
        acc2 += (e2 + 8u) >> 4;
        acc3 += (e3 + 8u) >> 4;
        if (e2 > pk2) pk2 = e2;
        if (e3 > pk3) pk3 = e3;
    }
    uint32_t m2 = nsamp ? ((acc2 / nsamp) * 10000u) : 0u;
    uint32_t m3 = nsamp ? ((acc3 / nsamp) * 10000u) : 0u;
    out[0] = 4u * isqrt32(m2);  /* rms2 x100 */
    out[1] = 4u * isqrt32(m3);  /* rms3 x100 */
    out[2] = isqrt32(pk2);      /* peak2 */
    out[3] = isqrt32(pk3);      /* peak3 */
}

/* Background AGC enforcement task: continuously overwrites gain state
 * to outpace the L1C's 1 kHz updates. Two modes:
 *   1) gain_hold: stamp clean step byte (0x0a) into byte 3 of all 88 gain
 *      records.  88 read-modify-write ops + 1 DSB per tick — light enough
 *      that USB survives (the full-table 1232-word version crashed it).
 *   2) agc_locked: overwrite g_link_ctx gain bytes (legacy fallback) */
static void odji_agc_task(void *arg)
{
    (void)arg;
    VTASK_DELAY(2000);
    for (;;) {
        int active = 0;
#ifdef TARGET_G3_1400
        if (g_gain_hold_active) {
            if (!g_gain_hold_ready) {
                uint32_t w0 = REG32(GAIN_TABLE_ADDR);
                if (((w0 >> 24) & 0xffu) == GAIN_STEP_CLEAN) {
                    g_gain_hold_w0_snap = w0;
                    g_gain_hold_ready = 1u;
                }
            } else {
                for (uint32_t i = 0; i < GAIN_TABLE_RECS; i++) {
                    uint32_t a = GAIN_TABLE_ADDR + i * (GAIN_TABLE_REC_WORDS * 4u);
                    uint32_t w = REG32(a);
                    REG32(a) = (w & 0x00ffffffu) | ((uint32_t)GAIN_STEP_CLEAN << 24);
                }
                __asm__ volatile("dsb sy\n\t" ::: "memory");
            }
            active = 1;
        }
#endif
        if (g_agc_locked &&
            !s2_is_write_range_forbidden(G_LINK_CTX_BASE + g_agc_gain_off,
                                         (uint32_t)g_agc_gain_cnt)) {
            for (uint8_t i = 0; i < g_agc_gain_cnt && i < 16u; i++)
                write_byte_at(G_LINK_CTX_BASE + g_agc_gain_off + i, g_agc_gain_val);
            active = 1;
        }
        VTASK_DELAY(active ? 2u : 10u);
    }
}

#include "fm_sin_stream.h"

static void odji_sdr_task(void *arg)
{
    (void)arg;
    VTASK_DELAY(1500);
    AP_LOG(4, "[ODJI-AP] task online tick=%u, locating usb0bulk10...\r\n", XTASK_GET_TICK());

    void *dev = NULL;
    for (int i = 0; i < 50 && !dev; i++) {
        dev = DEV_FIND_NAME("usb0bulk10");
        if (!dev) VTASK_DELAY(200);
    }
    if (!dev) {
        AP_LOG(4, "[ODJI-AP] usb0bulk10 not found!\r\n");
        for (;;) VTASK_DELAY(1000);
    }

    uint32_t dev_id = *(uint32_t *)((uint8_t *)dev + 12);
    void *opened = DEV_OPEN_ID(dev_id, 3u);
    if (!opened) {
        AP_LOG(4, "[ODJI-AP] usb0bulk10 open FAILED id=0x%08x\r\n", dev_id);
        for (;;) VTASK_DELAY(1000);
    }
    AP_LOG(4, "[ODJI-AP] usb0bulk10 OPEN OK! dev=%p id=0x%08x base=0x%08x\r\n",
           opened, dev_id, get_live_dump_base());

    for (;;) {
#ifdef ODJI_PROBE
        uint32_t rd_t0 = XTASK_GET_TICK();
#endif
        int n = DEV_READ(opened, 0, g_rx_buf, sizeof(g_rx_buf));
#ifdef ODJI_PROBE
        pr_note_dev_read(n, XTASK_GET_TICK() - rd_t0);
#endif
        if (n < 0) {
            VTASK_DELAY(20);
            continue;
        }
        if (n < (int)sizeof(struct odji_req)) {
            continue;
        }

        const struct odji_req *req = (const struct odji_req *)g_rx_buf;
        if (req->magic != ODJI_MAGIC) {
            continue;
        }

        switch (req->cmd) {
        case CMD_PING: {
            uint32_t base = get_live_dump_base();
            uint32_t info[8];
            info[0] = XTASK_GET_TICK();
            info[1] = REG32(base + 0x00u);
            info[2] = REG32(base + 0x24u);
            info[3] = REG32(base + 0x2cu);
            info[4] = REG32(0x52040000u);
            info[5] = REG32(0x5200c000u);
            info[6] = base;
            info[7] = REG32(0x731b6850u); /* verify MPU R12 SHARERAM read! */
            send_rsp(opened, CMD_PING, 0u, info, sizeof(info));
            break;
        }
        case CMD_R32: {
            uint32_t addr  = req->a0 & ~3u;
            uint32_t count = req->a1;
            if (count == 0u) count = 1u;
            if (count > 512u) count = 512u;
            /* Known register/memory windows only (s2_addr_guard.h): a stray
             * address would otherwise bus-fault the M7 mid-session. */
            if (!s2_is_reg_read_allowed(addr, count * 4u)) {
                uint32_t err = 0xe0000002u;
                send_rsp(opened, CMD_R32, 0xe0000002u, &err, 4u);
                break;
            }
            for (uint32_t i = 0; i < count; i++) {
                g_mmio_buf[i] = REG32(addr + i * 4u);
            }
            send_rsp(opened, CMD_R32, 0u, g_mmio_buf, count * 4u);
            break;
        }
        case CMD_W32: {
            uint32_t addr = req->a0 & ~3u;
            if (is_write_forbidden(addr)) {
                uint32_t err = 0xe0000001u;
                send_rsp(opened, CMD_W32, 0xe0000001u, &err, 4u);
                break;
            }
            REG32(addr) = req->a1;
            uint32_t rb = REG32(addr);
            send_rsp(opened, CMD_W32, 0u, &rb, 4u);
            break;
        }
        case CMD_READ_MEM: {
            uint32_t addr = req->a0;
            uint32_t len  = req->a1;
            if (len > IQ_DUMP_MAX) len = IQ_DUMP_MAX;
            /* Confine reads to the mapped SDR windows (s2_addr_guard.h) so this
             * command cannot dump arbitrary M7-addressable memory. */
            if (!s2_is_read_allowed(addr, len)) {
                uint32_t err = 0xe0000002u;
                send_rsp(opened, CMD_READ_MEM, 0xe0000002u, &err, 4u);
                break;
            }
            send_rsp(opened, CMD_READ_MEM, 0u, (const void *)(uintptr_t)addr, len);
            break;
        }
        case CMD_IQ_CAPTURE: {
            uint32_t st = 0u;
            uint32_t cap_len = run_iq_capture(req->a0, req->a1, req->a2, req->a3, 500u, &st);
            send_rsp(opened, CMD_IQ_CAPTURE, st, (const void *)(uintptr_t)IQ_DUMP_DST, cap_len);
            break;
        }
        case CMD_BENCH_TX: {
            /* Stream a0 total bytes in <=1 MiB chunks strictly inside IQ_DUMP_DST..+IQ_DUMP_MAX (adv25 F4) */
            uint32_t total = req->a0 ? req->a0 : 0x00400000u;
            uint32_t src   = req->a1 ? req->a1 : IQ_DUMP_DST;
            /* Every chunk re-sends [src, src+blk); confine that span to the
             * I/Q DMA buffer so a bad host src cannot bus-fault the M7 or
             * stream arbitrary memory. */
            uint32_t span  = total > 0x00100000u ? 0x00100000u : total;
            if (!s2_range_in(src, span, IQ_DUMP_DST, IQ_DUMP_DST + IQ_DUMP_MAX)) {
                uint32_t err = 0xe0000002u;
                send_rsp(opened, CMD_BENCH_TX, err, &err, 4u);
                break;
            }
            uint32_t t0 = XTASK_GET_TICK();
            struct odji_rsp hdr = { ODJI_MAGIC, CMD_BENCH_TX, t0, total };
            usb_send_all(opened, (const uint8_t *)&hdr, sizeof(hdr));
            uint32_t rem = total;
            while (rem > 0u) {
                uint32_t blk = rem > 0x00100000u ? 0x00100000u : rem;
                if (usb_send_all(opened, (const uint8_t *)(uintptr_t)src, blk) < 0) break;
                rem -= blk;
            }
            break;
        }
        case CMD_IQ_ARM_ONLY: {
            uint32_t st = 0u;
            uint32_t base = get_live_dump_base();
            uint32_t cap_len = run_iq_capture(req->a0, req->a1, req->a2, req->a3, 250u, &st);
            uint32_t res[8];
            res[0] = st;
            res[1] = cap_len;
            res[2] = REG32(base + 0x5cu);
            res[3] = REG32(base + 0x24u);
            res[4] = REG32(IQ_DUMP_DST + 0u);
            res[5] = REG32(IQ_DUMP_DST + 4u);
            res[6] = REG32(IQ_DUMP_DST + 8u);
            res[7] = REG32(IQ_DUMP_DST + 12u);
            send_rsp(opened, CMD_IQ_ARM_ONLY, st, res, sizeof(res));
            break;
        }
        case CMD_W32_BATCH: {
            uint32_t pairs = req->a0;
            if (pairs > 64u) pairs = 64u;
            const uint32_t *kv = (const uint32_t *)(g_rx_buf + sizeof(struct odji_req));
            uint32_t ok = 0u;
            for (uint32_t i = 0; i < pairs; i++) {
                uint32_t a = kv[i * 2u] & ~3u;
                if (is_write_forbidden(a)) continue;
                REG32(a) = kv[i * 2u + 1u];
                ok++;
            }
            send_rsp(opened, CMD_W32_BATCH, ok, NULL, 0u);
            break;
        }
        case CMD_TUNE_5G: {
            uint32_t nf = req->a0 & 0xffffu;
            if (!is_valid_n3_5g_nf(nf)) {
                uint32_t err = 0xe0000002u;
                send_rsp(opened, CMD_TUNE_5G, err, &err, 4u);
                break;
            }
            uint32_t ms = 0u;
            uint32_t cur = tune_5g_sync(nf, &ms);
            uint32_t res[2] = { cur, ms };
            send_rsp(opened, CMD_TUNE_5G, (cur == nf) ? 0u : 0xe0000003u, res, sizeof(res));
            break;
        }
        case CMD_SET_BW: {
            uint32_t bw = req->a0 & 0xffffu;
            if (bw != 4u && bw != 5u) {
                uint32_t err = 0xe0000004u;
                send_rsp(opened, CMD_SET_BW, err, &err, 4u);
                break;
            }
            uint32_t rb = set_bw_code(bw);
            send_rsp(opened, CMD_SET_BW, 0u, &rb, 4u);
            break;
        }
        case CMD_SCAN_CH: {
            /* Fast on-die channel power scan: tune nf (a0) -> capture 2 ms -> compute ANT2 & ANT3 RMS/Peak */
            uint32_t nf = req->a0 & 0xffffu;
            if (!is_valid_n3_5g_nf(nf)) {
                uint32_t err = 0xe0000002u;
                send_rsp(opened, CMD_SCAN_CH, err, &err, 4u);
                break;
            }
            uint32_t lock_ms = 0u;
            uint32_t cur = tune_5g_sync(nf, &lock_ms);
            uint32_t cap_len = req->a1 ? req->a1 : 0x0003c000u; /* 2 ms @ 10 MHz (or 1 ms @ 20 MHz) */
            if (cap_len > 0x000f0000u) cap_len = 0x000f0000u;
            uint32_t st = 0u;
            run_iq_capture(0x00103100u, cap_len, 0x0cu, 2u, 80u, &st);
            uint32_t valid = (st > IQ_DUMP_DST && (st & 1u) == 0u) ? ((st - IQ_DUMP_DST) & ~7u) : cap_len;
            if (valid > cap_len) valid = cap_len;
            uint32_t nsamp = valid / 8u;
            /* Pass 1: mean DC (32-bit safe for up to 16384 samples) */
            if (nsamp > 16384u) nsamp = 16384u;
            int32_t sum_i2 = 0, sum_q2 = 0, sum_i3 = 0, sum_q3 = 0;
            const volatile uint32_t *p = (const volatile uint32_t *)(uintptr_t)IQ_DUMP_DST;
            for (uint32_t k = 0; k < nsamp; k++) {
                uint32_t w2 = p[2u * k];
                uint32_t w3 = p[2u * k + 1u];
                sum_i2 += (int16_t)(w2 & 0xffffu);
                sum_q2 += (int16_t)(w2 >> 16);
                sum_i3 += (int16_t)(w3 & 0xffffu);
                sum_q3 += (int16_t)(w3 >> 16);
            }
            int32_t mi2 = nsamp ? (sum_i2 / (int32_t)nsamp) : 0;
            int32_t mq2 = nsamp ? (sum_q2 / (int32_t)nsamp) : 0;
            int32_t mi3 = nsamp ? (sum_i3 / (int32_t)nsamp) : 0;
            int32_t mq3 = nsamp ? (sum_q3 / (int32_t)nsamp) : 0;
            /* Pass 2: AC power + peak (32-bit scaled to avoid libgcc uldivmod) */
            uint32_t acc2_hi = 0, acc3_hi = 0;
            uint32_t pk2 = 0, pk3 = 0;
            for (uint32_t k = 0; k < nsamp; k++) {
                uint32_t w2 = p[2u * k];
                uint32_t w3 = p[2u * k + 1u];
                int32_t di2 = (int16_t)(w2 & 0xffffu) - mi2;
                int32_t dq2 = (int16_t)(w2 >> 16)     - mq2;
                int32_t di3 = (int16_t)(w3 & 0xffffu) - mi3;
                int32_t dq3 = (int16_t)(w3 >> 16)     - mq3;
                uint32_t e2 = (uint32_t)(di2 * di2 + dq2 * dq2);
                uint32_t e3 = (uint32_t)(di3 * di3 + dq3 * dq3);
                acc2_hi += (e2 + 8u) >> 4; /* scaled by 1/16 -> fits easily in u32 */
                acc3_hi += (e3 + 8u) >> 4;
                if (e2 > pk2) pk2 = e2;
                if (e3 > pk3) pk3 = e3;
            }
            /* rms_x100 = sqrt((mean_e) * 10000) = 4 * sqrt((acc_hi * 10000) / nsamp) */
            uint32_t m2 = nsamp ? ((acc2_hi / nsamp) * 10000u + ((acc2_hi % nsamp) * 10000u) / nsamp) : 0u;
            uint32_t m3 = nsamp ? ((acc3_hi / nsamp) * 10000u + ((acc3_hi % nsamp) * 10000u) / nsamp) : 0u;
            uint32_t rms2_x100 = 4u * isqrt32(m2);
            uint32_t rms3_x100 = 4u * isqrt32(m3);
            uint32_t res[8] = {
                cur, lock_ms, nsamp, st,
                rms2_x100, isqrt32(pk2),
                rms3_x100, isqrt32(pk3)
            };
            send_rsp(opened, CMD_SCAN_CH, (cur == nf) ? 0u : 0xe0000003u, res, sizeof(res));
            break;
        }
        case CMD_IQ_STREAM_I8: {
            run_iq_stream_i8(opened, req->a0, req->a1, req->a2, req->a3);
            break;
        }
        case CMD_IQ_STREAM_RAW: {
            run_iq_stream_raw(opened, req->a0, req->a1, req->a2, req->a3);
            break;
        }
        case CMD_RESTORE_DIGITAL: {
            restore_digital_stock();
            uint32_t ok = REG32(L1C_SCAN_BW);
            send_rsp(opened, CMD_RESTORE_DIGITAL, 0u, &ok, 4u);
            break;
        }
#ifdef ODJI_PROBE
        case CMD_SYSINFO: {
            int priv = pr_enter() == 0;
            if (req->a0 == 1u) {
                if (!priv) {
                    uint32_t err = PROBE_ERR_UNPRIV;
                    send_rsp(opened, CMD_SYSINFO, err, &err, 4u);
                    break;
                }
                send_rsp(opened, CMD_SYSINFO, 0u, g_pr_mpu, sizeof(g_pr_mpu));
                break;
            }
            pr_sysinfo0(g_mmio_buf, priv);
            send_rsp(opened, CMD_SYSINFO, priv ? 0u : PROBE_ERR_UNPRIV, g_mmio_buf, 64u * 4u);
            break;
        }
        case CMD_MEMBENCH: {
            uint32_t st = PROBE_ERR_UNPRIV;
            if (pr_enter() == 0) st = pr_membench(req->a0, req->a1, req->a2, g_mmio_buf);
            if (st != 0u) {
                send_rsp(opened, CMD_MEMBENCH, st, &st, 4u);
                break;
            }
            send_rsp(opened, CMD_MEMBENCH, 0u, g_mmio_buf, 16u * 4u);
            break;
        }
        case CMD_USBBENCH: {
            if (req->a0 != 0u) {
                if (pr_enter() != 0) {
                    uint32_t err = PROBE_ERR_UNPRIV;
                    send_rsp(opened, CMD_USBBENCH, err, &err, 4u);
                    break;
                }
                pr_usbbench(opened, req->a0, req->a1, req->a2);
                break;
            }
            send_rsp(opened, CMD_USBBENCH, 0u, g_pr_ub, sizeof(g_pr_ub));
            break;
        }
        case CMD_AGC_SNAP: {
            if (pr_enter() != 0) {
                uint32_t err = PROBE_ERR_UNPRIV;
                send_rsp(opened, CMD_AGC_SNAP, err, &err, 4u);
                break;
            }
            pr_agc_snap(opened, req->a0, req->a1, req->a2);
            break;
        }
#endif /* ODJI_PROBE */
        case CMD_GAIN_CTL: {
            uint32_t sub = req->a0;
            if (sub == 0u) {
                /* PROBE: read g_link_ctx bytes + quick IQ amplitude */
                uint32_t ctx_base = G_LINK_CTX_BASE;
                if (req->a1 != 0u) ctx_base = req->a1 & ~3u;
                uint32_t probe_len = G_LINK_CTX_PROBE_LEN;
                if (probe_len > sizeof(g_mmio_buf)) probe_len = sizeof(g_mmio_buf);
                if (!s2_is_read_allowed(ctx_base, probe_len)) {
                    send_rsp(opened, CMD_GAIN_CTL, 0xdead0004u, NULL, 0u);
                    break;
                }
                uint32_t nwords = probe_len / 4u;
                for (uint32_t i = 0; i < nwords; i++)
                    g_mmio_buf[i] = REG32(ctx_base + i * 4u);
                uint32_t amp[4];
                quick_amp_measure(amp);
                uint32_t rsp_words = nwords + 6u;
                g_mmio_buf[nwords + 0u] = amp[0];
                g_mmio_buf[nwords + 1u] = amp[1];
                g_mmio_buf[nwords + 2u] = amp[2];
                g_mmio_buf[nwords + 3u] = amp[3];
                g_mmio_buf[nwords + 4u] = ctx_base;
                g_mmio_buf[nwords + 5u] = g_agc_locked | ((uint32_t)g_agc_gain_val << 8)
                                         | ((uint32_t)g_agc_gain_off << 16)
                                         | ((uint32_t)g_agc_gain_cnt << 24);
                send_rsp(opened, CMD_GAIN_CTL, 0u, g_mmio_buf, rsp_words * 4u);
            } else if (sub == 1u) {
                /* WRITE_BYTE: write value a2 to G_LINK_CTX_BASE[a1], measure effect.
                 * No custom base — all writes go through the TX write guard. */
                uint32_t off = req->a1 & 0xffu;
                uint8_t val = (uint8_t)(req->a2 & 0xffu);
                uint32_t addr = G_LINK_CTX_BASE + off;
                if (is_write_forbidden(addr)) {
                    send_rsp(opened, CMD_GAIN_CTL, 0xdead0003u, NULL, 0u);
                    break;
                }
                write_byte_at(addr, val);
                VTASK_DELAY(2);
                uint32_t amp[4];
                quick_amp_measure(amp);
                uint32_t res[8];
                res[0] = off;
                res[1] = (uint32_t)val;
                res[2] = (uint32_t)read_byte_at(addr);
                res[3] = G_LINK_CTX_BASE;
                res[4] = amp[0];
                res[5] = amp[1];
                res[6] = amp[2];
                res[7] = amp[3];
                send_rsp(opened, CMD_GAIN_CTL, 0u, res, sizeof(res));
            } else if (sub == 2u) {
                /* LOCK: set persistent gain override at G_LINK_CTX_BASE only. */
                g_agc_gain_val = (uint8_t)(req->a1 & 0xffu);
                g_agc_gain_off = (uint8_t)((req->a2 & 0xffu) ? (req->a2 & 0xffu) : 0x11u);
                g_agc_gain_cnt = (uint8_t)((req->a3 & 0xffu) ? (req->a3 & 0xffu) : 1u);
                if (g_agc_gain_cnt > 16u) g_agc_gain_cnt = 16u;
                if (s2_is_write_range_forbidden(G_LINK_CTX_BASE + g_agc_gain_off,
                                                (uint32_t)g_agc_gain_cnt)) {
                    send_rsp(opened, CMD_GAIN_CTL, 0xdead0003u, NULL, 0u);
                    break;
                }
                g_agc_locked = 1u;
                for (uint8_t i = 0; i < g_agc_gain_cnt; i++)
                    write_byte_at(G_LINK_CTX_BASE + g_agc_gain_off + i, g_agc_gain_val);
                uint32_t res[4] = {
                    g_agc_locked, (uint32_t)g_agc_gain_val,
                    (uint32_t)g_agc_gain_off, (uint32_t)g_agc_gain_cnt
                };
                send_rsp(opened, CMD_GAIN_CTL, 0u, res, sizeof(res));
            } else if (sub == 3u) {
                /* UNLOCK: restore stock AGC */
                g_agc_locked = 0u;
                uint32_t res[4];
                res[0] = 0u; res[1] = 0u; res[2] = 0u; res[3] = 0u;
                send_rsp(opened, CMD_GAIN_CTL, 0u, res, sizeof(res));
            } else {
                send_rsp(opened, CMD_GAIN_CTL, 0xdead0002u, NULL, 0u);
            }
            break;
        }
        case CMD_FM_DEMOD: {
            run_fm_demod_capture(opened, req->a0, req->a1, req->a2);
            break;
        }
        case CMD_FM_DEMOD_STREAM: {
            run_fm_demod_stream(opened, req->a0, req->a1, req->a2, req->a3);
            break;
        }
#ifdef TARGET_G3_1400
        case CMD_GAIN_TABLE_HOLD: {
            uint32_t sub = req->a0;
            if (sub == 0u) {
                /* ENABLE: stamp clean step byte into all 88 records */
                if (s2_is_write_range_forbidden(GAIN_TABLE_ADDR,
                        GAIN_TABLE_RECS * GAIN_TABLE_REC_WORDS * 4u)) {
                    send_rsp(opened, CMD_GAIN_TABLE_HOLD, 0xdead0003u, NULL, 0u);
                    break;
                }
                g_gain_hold_ready = 0u;
                g_gain_hold_active = 1u;
                uint32_t res[3] = { 1u, 0u, GAIN_TABLE_ADDR };
                send_rsp(opened, CMD_GAIN_TABLE_HOLD, 0u, res, sizeof(res));
            } else if (sub == 1u) {
                /* DISABLE: release gain table */
                g_gain_hold_active = 0u;
                g_gain_hold_ready = 0u;
                uint32_t res[3] = { 0u, 0u, GAIN_TABLE_ADDR };
                send_rsp(opened, CMD_GAIN_TABLE_HOLD, 0u, res, sizeof(res));
            } else if (sub == 2u) {
                /* STATUS */
                uint32_t w0 = REG32(GAIN_TABLE_ADDR);
                uint32_t res[4] = {
                    g_gain_hold_active, g_gain_hold_ready,
                    (w0 >> 24) & 0xffu, GAIN_TABLE_ADDR
                };
                send_rsp(opened, CMD_GAIN_TABLE_HOLD, 0u, res, sizeof(res));
            } else {
                send_rsp(opened, CMD_GAIN_TABLE_HOLD, 0xdead0002u, NULL, 0u);
            }
            break;
        }
#endif
        case CMD_FM_SIN_STATS: {
            uint32_t st[11];
            for (uint32_t i = 0; i < 8u; i++) st[i] = g_fms_stats[i];
            st[8] = g_fms_wr; st[9] = g_fms_rd; st[10] = g_fms_err | (g_fms_reuse << 8);
            send_rsp(opened, CMD_FM_SIN_STATS, 0u, st, sizeof(st));
            break;
        }
        case CMD_FM_SIN_TRACE: {
            uint32_t n = g_fms_trace_n;
            if (n > FMS_TRACE_N) n = FMS_TRACE_N;
            static uint32_t tr[1u + FMS_TRACE_N * 4u];
            tr[0] = n;
            for (uint32_t i = 0; i < n * 4u; i++) tr[1u + i] = (&g_fms_trace[0][0])[i];
            send_rsp(opened, CMD_FM_SIN_TRACE, 0u, tr, (1u + n * 4u) * 4u);
            break;
        }
        case CMD_FM_SIN_STREAM: {
            run_fm_sin_stream(opened, req->a0, req->a1, req->a2, req->a3);
            break;
        }
        case CMD_IQ_DEMOD_S8: {
            run_iq_demod_s8(opened, req->a0, req->a1, req->a2, req->a3);
            break;
        }
        default:
            send_rsp(opened, req->cmd, 0xdead0001u, NULL, 0u);
            break;
        }
    }
}

__attribute__((section(".text.entry")))
int odji_omc_hook(void)
{
    /* Map SHARERAM 0x73000000..0x733fffff RW via unused MPU region R12 */
    map_shareram_mpu_r12();

    /* Zero .bss in already-RW former LK SRAM (0x61180000, MPU R4) */
    extern uint32_t __bss_start, __bss_end;
    for (uint32_t *p = &__bss_start; p < &__bss_end; p++) {
        *p = 0u;
    }

    int ret = STOCK_OMC_INIT();

    struct kal_task_attr attr;
    attr.name       = "odji_sdr";
    attr.stack_buf  = NULL;
    attr.stack_size = 0x1000u;
    attr.priority   = 0x1au;
    attr.flags      = 0u;
    attr.entry      = odji_sdr_task;
    attr.arg        = NULL;
    attr.rsv[0]     = 0u;
    attr.rsv[1]     = 0u;
    attr.rsv[2]     = 0u;

    int rc = KAL_TASK_CREATE(&g_task_handle, &attr);

    struct kal_task_attr agc_attr;
    agc_attr.name       = "odji_agc";
    agc_attr.stack_buf  = NULL;
    agc_attr.stack_size = 0x400u;
    agc_attr.priority   = 0x19u;
    agc_attr.flags      = 0u;
    agc_attr.entry      = odji_agc_task;
    agc_attr.arg        = NULL;
    agc_attr.rsv[0]     = 0u;
    agc_attr.rsv[1]     = 0u;
    agc_attr.rsv[2]     = 0u;

    int agc_rc = KAL_TASK_CREATE(&g_agc_task_handle, &agc_attr);

    struct kal_task_attr fms_attr;
    fms_attr.name       = "odji_fms_tx";
    fms_attr.stack_buf  = NULL;
    fms_attr.stack_size = 0x400u;
    fms_attr.priority   = 0x1au;
    fms_attr.flags      = 0u;
    fms_attr.entry      = odji_fms_tx_task;
    fms_attr.arg        = NULL;
    fms_attr.rsv[0]     = 0u;
    fms_attr.rsv[1]     = 0u;
    fms_attr.rsv[2]     = 0u;
    (void)KAL_TASK_CREATE(&g_fms_task_handle, &fms_attr);
    AP_LOG(4, "[ODJI-AP] omc_hook ret=%d sdr_rc=%d agc_rc=%d\r\n", ret, rc, agc_rc);
    return ret;
}
