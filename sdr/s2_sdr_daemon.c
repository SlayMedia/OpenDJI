/*
 * s2_sdr_daemon.c — Freestanding aarch64 Sparrow2 Internal SDR Engine for DJI Goggles N3.
 *
 * Runs natively on N3 E3T Linux (ARM64 Cortex-A53, zero libc/libusb dependencies).
 * Bridges Sparrow2 USB 3.0 SuperSpeed (2ca3:1020 iface 10 / usb0bulk10, ep 0x0b/0x8b)
 * to the ODJI UI ecosystem:
 *   - /data/local/tmp/odji/menu.cmd       (native "ODJI" sidebar entry via mod_menu_inject)
 *   - /data/local/tmp/odji/analog.cmd     (mode/channel/scan/antenna/gain/capture from analog-menu)
 *   - /data/local/tmp/odji/analog.status  (atomic status: signal_db, scan_mask[88b], temp_c, frames, die)
 *   - /data/local/tmp/odji/scan-results.txt (per-channel live RF RSSI/peak table)
 *   - /data/local/tmp/odji/sdr-canvas.bin (640x360 ARGB live RF spectrum + waterfall + scanner + FM scope)
 *
 * Strictly receive-only on own hardware. Instant <100 ms DIGITAL <-> ANALOG switching
 * without rebooting Sparrow2 (toggles L1C BW 20/10 MHz + scan slots).
 *
 * Build:
 *   clang --target=aarch64-linux-gnu -mcpu=cortex-a53 -O2 -Wall -Wextra \
 *     -fno-stack-protector -nostdlib -nostdinc -fno-builtin -static \
 *     -Wl,--build-id=none -Wl,-z,noseparate-code -Wl,-z,max-page-size=4096 \
 *     -o s2_sdr_daemon s2_sdr_daemon.c
 */

typedef unsigned char      u8;
typedef signed char        s8;
typedef unsigned short     u16;
typedef short              s16;
typedef unsigned int       u32;
typedef int                s32;
typedef unsigned long long u64;
typedef long long          s64;
typedef unsigned long      size_t;
#define NULL ((void *)0)

#include "fm_cvbs_demod_fast.h"
/* Firmware-specific addresses (IQ ring base/length, junk window) for the
 * Phase 0 clean-window read. Generated: python fw/gen_fw_header.py
 * g3_1400_32055 -o s2_fw_profile.h */
#include "s2_fw_profile.h"

/* ---- Linux aarch64 syscall numbers ---- */
#define SYS_unlinkat      35
#define SYS_openat        56
#define SYS_close         57
#define SYS_getdents64    61
#define SYS_lseek         62
#define SYS_read          63
#define SYS_write         64
#define SYS_ioctl         29
#define SYS_nanosleep     101
#define SYS_clock_gettime 113
#define SYS_renameat      38
#define SYS_mkdirat       34
#define SYS_exit_group    94

#define AT_FDCWD          (-100)
#define O_RDONLY          0
#define O_WRONLY          1
#define O_RDWR            2
#define O_CREAT           0100
#define O_TRUNC           01000
#define O_DIRECTORY       040000
#define SEEK_SET          0
#define SEEK_END          2
#define ETIMEDOUT         110
#define CLOCK_MONOTONIC   1

/* usbfs ioctls */
#define USBDEVFS_BULK             0xc0185502UL
#define USBDEVFS_CLAIMINTERFACE   0x8004550fUL
#define USBDEVFS_RELEASEINTERFACE 0x80045510UL

struct usbdevfs_bulktransfer {
    u32 ep;
    u32 len;
    u32 timeout;
    u32 _pad;
    void *data;
};

struct timespec {
    s64 tv_sec;
    s64 tv_nsec;
};

struct linux_dirent64 {
    u64 d_ino;
    s64 d_off;
    u16 d_reclen;
    u8  d_type;
    char d_name[];
};

/* ---- ODJI Sparrow2 USB 3.0 protocol ---- */
#define VID_DJI          0x2ca3u
#define PID_SPARROW2     0x1020u
#define IFACE_BULK10     10u
#define EP_OUT           0x0bu
#define EP_IN            0x8bu

#define ODJI_MAGIC       0x494a444fu
#define CMD_PING         1u
#define CMD_R32          2u
#define CMD_W32          3u
#define CMD_READ_MEM     4u
#define CMD_IQ_CAPTURE   5u
#define CMD_BENCH_TX     6u
#define CMD_IQ_ARM_ONLY  7u
#define CMD_W32_BATCH    8u
#define CMD_TUNE_5G      9u
#define CMD_SET_BW       10u
#define CMD_SCAN_CH      11u
#define CMD_IQ_STREAM_I8     12u
#define CMD_IQ_STREAM_RAW    13u
#define CMD_RESTORE_DIGITAL  14u
#define CMD_GAIN_CTL         15u
#define CMD_FM_DEMOD         16u
#define CMD_FM_DEMOD_STREAM  17u
#define CMD_GAIN_TABLE_HOLD  18u  /* a0=sub: 0=enable, 1=disable, 2=status */
#define CMD_FM_SIN_STREAM    20u  /* a0=total, a1=ant_mask, a2=bw(0=keep), a3=flags */
#define CMD_FM_SIN_STATS     21u

struct __attribute__((packed)) odji_req {
    u32 magic, cmd, a0, a1, a2, a3;
};
struct __attribute__((packed)) odji_rsp {
    u32 magic, cmd, status, len;
};

/* ---- IPC file paths (100% compatible with analog-menu v0.3.0 & menu-inject) ---- */
#define ODJI_DIR         "/data/local/tmp/odji"
#define PATH_ANALOG_ON   ODJI_DIR "/analog-on"
#define PATH_ANALOG_CMD  ODJI_DIR "/analog.cmd"
#define PATH_ANALOG_ST   ODJI_DIR "/analog.status"
#define PATH_ANALOG_TMP  ODJI_DIR "/analog.status.tmp"
#define PATH_MENU_CMD    ODJI_DIR "/menu.cmd"
#define PATH_SCAN_TXT    ODJI_DIR "/scan-results.txt"
#define PATH_CANVAS_BIN  ODJI_DIR "/sdr-canvas.bin"
#define PATH_CANVAS_TMP  ODJI_DIR "/sdr-canvas.bin.tmp"

/* Shared live canvas header (read by mods/mods/sdr-view/mod_sdr_view.so) */
#define SDR_CANVAS_MAGIC 0x5244534fu /* "OSDR" */
#define CANVAS_W         640u
#define CANVAS_H         360u

struct sdr_canvas_hdr {
    u32 magic;
    u32 w;
    u32 h;
    u32 seq;
    u32 mode;        /* 0=digital, 1=analog, 2=scanning */
    u32 freq_mhz;
    s32 signal_db;
    u32 ant_sel;     /* 0=AUTO, 1=ANT2, 2=ANT3 */
    u32 hsync_score; /* 0..100 analog video sync confidence */
    u32 reserved[7];
};

/* ---- Syscall wrappers ---- */
static inline s64 sc6(u64 nr, u64 a0, u64 a1, u64 a2, u64 a3, u64 a4, u64 a5)
{
    register u64 x8 __asm__("x8") = nr;
    register u64 x0 __asm__("x0") = a0;
    register u64 x1 __asm__("x1") = a1;
    register u64 x2 __asm__("x2") = a2;
    register u64 x3 __asm__("x3") = a3;
    register u64 x4 __asm__("x4") = a4;
    register u64 x5 __asm__("x5") = a5;
    __asm__ volatile("svc #0"
                     : "+r"(x0)
                     : "r"(x8), "r"(x1), "r"(x2), "r"(x3), "r"(x4), "r"(x5)
                     : "memory");
    return (s64)x0;
}

static s64 sys_open(const char *p, int f, int m) { return sc6(SYS_openat, (u64)AT_FDCWD, (u64)p, (u64)f, (u64)m, 0, 0); }
static s64 sys_close(int fd) { return sc6(SYS_close, (u64)fd, 0, 0, 0, 0, 0); }
static s64 sys_lseek(int fd, s64 off, int whence) { return sc6(SYS_lseek, (u64)fd, (u64)off, (u64)whence, 0, 0, 0); }
static s64 sys_read(int fd, void *b, size_t n) { return sc6(SYS_read, (u64)fd, (u64)b, (u64)n, 0, 0, 0); }
static s64 sys_write(int fd, const void *b, size_t n) { return sc6(SYS_write, (u64)fd, (u64)b, (u64)n, 0, 0, 0); }
static s64 sys_ioctl(int fd, u64 req, void *a) { return sc6(SYS_ioctl, (u64)fd, req, (u64)a, 0, 0, 0); }
static s64 sys_getdents64(int fd, void *b, size_t n) { return sc6(SYS_getdents64, (u64)fd, (u64)b, (u64)n, 0, 0, 0); }
static s64 sys_rename(const char *o, const char *n) { return sc6(SYS_renameat, (u64)AT_FDCWD, (u64)o, (u64)AT_FDCWD, (u64)n, 0, 0); }
static s64 sys_unlink(const char *p) { return sc6(SYS_unlinkat, (u64)AT_FDCWD, (u64)p, 0, 0, 0, 0); }
static s64 sys_mkdir(const char *p, int m) { return sc6(SYS_mkdirat, (u64)AT_FDCWD, (u64)p, (u64)m, 0, 0, 0); }

static void sleep_ms(u32 ms)
{
    struct timespec ts;
    ts.tv_sec  = (s64)(ms / 1000u);
    ts.tv_nsec = (s64)((ms % 1000u) * 1000000u);
    sc6(SYS_nanosleep, (u64)&ts, 0, 0, 0, 0, 0);
}

static u64 now_us(void)
{
    struct timespec ts = {0, 0};
    sc6(SYS_clock_gettime, CLOCK_MONOTONIC, (u64)&ts, 0, 0, 0, 0);
    return (u64)ts.tv_sec * 1000000ULL + (u64)ts.tv_nsec / 1000ULL;
}

/* ---- Minimal freestanding string/format helpers ---- */
static size_t slen(const char *s) { size_t n = 0; while (s[n]) n++; return n; }
static int streq(const char *a, const char *b) { while (*a && *a == *b) { a++; b++; } return *a == 0 && *b == 0; }
static int starts_with(const char *s, const char *p) { while (*p) { if (*s++ != *p++) return 0; } return 1; }
static int has_char(const char *s, char c) { while (*s) { if (*s++ == c) return 1; } return 0; }
static void scpy(char *d, const char *s) { while ((*d++ = *s++) != 0); }
static void scat(char *d, const char *s) { while (*d) d++; scpy(d, s); }
static void mset(void *d, u8 v, size_t n) { u8 *p = (u8 *)d; while (n--) *p++ = v; }

static void out_str(const char *s) { sys_write(1, s, slen(s)); }
static void err_str(const char *s) { sys_write(2, s, slen(s)); }

static char *buf_str(char *p, const char *s) { while (*s) *p++ = *s++; *p = 0; return p; }
static char *buf_u64(char *p, u64 v)
{
    char t[24]; int i = 0;
    if (v == 0) { *p++ = '0'; *p = 0; return p; }
    while (v) { t[i++] = (char)('0' + (v % 10u)); v /= 10u; }
    while (i--) *p++ = t[i];
    *p = 0;
    return p;
}
static char *buf_s64(char *p, s64 v) { if (v < 0) { *p++ = '-'; v = -v; } return buf_u64(p, (u64)v); }
static char *buf_hex16(char *p, u32 v)
{
    static const char H[] = "0123456789abcdef";
    for (int i = 3; i >= 0; i--) *p++ = H[(v >> (i * 4)) & 0xf];
    *p = 0;
    return p;
}

static char *buf_hex64(char *p, u64 v)
{
    static const char H[] = "0123456789abcdef";
    for (int i = 15; i >= 0; i--) *p++ = H[(v >> (i * 4)) & 0xf];
    *p = 0;
    return p;
}

static u32 parse_hex(const char *s)
{
    u32 v = 0;
    if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) s += 2;
    while (*s) {
        char c = *s++; u32 d;
        if (c >= '0' && c <= '9') d = (u32)(c - '0');
        else if (c >= 'a' && c <= 'f') d = (u32)(c - 'a' + 10);
        else if (c >= 'A' && c <= 'F') d = (u32)(c - 'A' + 10);
        else break;
        v = (v << 4) | d;
    }
    return v;
}

static s32 parse_dec(const char *s)
{
    while (*s == ' ' || *s == '\t') s++;
    int neg = 0;
    if (*s == '-') { neg = 1; s++; }
    if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) return (s32)parse_hex(s);
    s32 v = 0;
    while (*s >= '0' && *s <= '9') v = v * 10 + (*s++ - '0');
    return neg ? -v : v;
}

static u32 isqrt32(u32 x)
{
    u32 r = 0u, bit = 1u << 30;
    while (bit > x) bit >>= 2;
    while (bit != 0u) {
        if (x >= r + bit) { x -= r + bit; r = (r >> 1) + bit; }
        else r >>= 1;
        bit >>= 2;
    }
    return r;
}

/* Approximate 20*log10(x) in dB for x >= 1 using 6.02 dB/bit + linear mantissa interpolation */
static s32 approx_20log10(u32 x)
{
    if (x <= 1u) return 0;
    u32 bit = 0;
    u32 t = x;
    while (t > 1u) { t >>= 1; bit++; }
    /* frac in [0, 1024): (x - (1<<bit)) / (1<<bit) */
    u32 base = 1u << bit;
    u32 frac = (bit >= 10u) ? ((x - base) >> (bit - 10u)) : ((x - base) << (10u - bit));
    /* 20*log10(2) = 6.0206 dB; scaled x10 -> 60.2 */
    u32 db_x10 = bit * 60u + (frac * 60u) / 1024u;
    return (s32)(db_x10 / 10u);
}

/* ---- Standard 11x8 FPV Band Table (exact match with mods/mods/analog-menu/analog_menu.c) ---- */
static const char *const BAND_NAMES[11] = {
    "A", "B", "E", "F", "R", "L", "D", "U", "O", "H", "X"
};

static const u16 BAND_FREQ[11][8] = {
    {5865,5845,5825,5805,5785,5765,5745,5725}, /* 0: A (Boscam A) */
    {5733,5752,5771,5790,5809,5828,5847,5866}, /* 1: B (Boscam B) */
    {5705,5685,5665,5645,5885,5905,5925,5945}, /* 2: E (Boscam E) */
    {5740,5760,5780,5800,5820,5840,5860,5880}, /* 3: F (Fatshark) */
    {5658,5695,5732,5769,5806,5843,5880,5917}, /* 4: R (Raceband) */
    {5333,5373,5413,5453,5493,5533,5573,5613}, /* 5: L (Lowband)  */
    {5362,5399,5436,5473,5510,5547,5584,5621}, /* 6: D */
    {5325,5348,5371,5394,5417,5440,5463,5486}, /* 7: U */
    {5474,5492,5510,5528,5546,5564,5582,5600}, /* 8: O */
    {5653,5703,5753,5803,5853,5903,5953,6003}, /* 9: H */
    {4990,5020,5050,5080,5110,5140,5170,5200}  /* 10: X */
};

/* Map frequency MHz -> Sparrow2 NF channel (returns 0 if outside calibrated N3 5 GHz ranges) */
static u32 mhz_to_nf(u32 mhz)
{
    if (mhz >= 5130u && mhz <= 5249u) return 2064u + (mhz - 5130u); /* Band 1: 0x0810..0x0887 */
    if (mhz >= 5470u && mhz <= 5969u) return 2284u + (mhz - 5470u); /* Expanded Band 4: 0x08ec..0x0adf */
    return 0u;
}

/* ---- USB 3.0 usbfs transport to 2ca3:1020 iface 10 ---- */
static int read_sys_str(const char *path, char *buf, size_t max)
{
    s64 fd = sys_open(path, O_RDONLY, 0);
    if (fd < 0) return -1;
    s64 n = sys_read((int)fd, buf, max - 1);
    sys_close((int)fd);
    if (n <= 0) return -1;
    buf[n] = 0;
    return 0;
}

static void fmt_3dec(char *dst, u32 v)
{
    dst[0] = (char)('0' + (v / 100u) % 10u);
    dst[1] = (char)('0' + (v / 10u) % 10u);
    dst[2] = (char)('0' + v % 10u);
    dst[3] = 0;
}

static int open_sparrow2_bulk10(void)
{
    s64 dfd = sys_open("/sys/bus/usb/devices", O_RDONLY | O_DIRECTORY, 0);
    if (dfd < 0) return -1;
    static u8 dbuf[8192];
    char devpath[64]; devpath[0] = 0;
    for (;;) {
        s64 n = sys_getdents64((int)dfd, dbuf, sizeof(dbuf));
        if (n <= 0) break;
        s64 pos = 0;
        while (pos < n) {
            struct linux_dirent64 *de = (struct linux_dirent64 *)(dbuf + pos);
            pos += de->d_reclen;
            const char *name = de->d_name;
            if (name[0] == '.' || has_char(name, ':')) continue;
            char p[160], tmp[32];
            scpy(p, "/sys/bus/usb/devices/"); scat(p, name); scat(p, "/idVendor");
            if (read_sys_str(p, tmp, sizeof(tmp)) != 0 || parse_hex(tmp) != VID_DJI) continue;
            scpy(p, "/sys/bus/usb/devices/"); scat(p, name); scat(p, "/idProduct");
            if (read_sys_str(p, tmp, sizeof(tmp)) != 0 || parse_hex(tmp) != PID_SPARROW2) continue;
            scpy(p, "/sys/bus/usb/devices/"); scat(p, name); scat(p, "/busnum");
            if (read_sys_str(p, tmp, sizeof(tmp)) != 0) continue;
            u32 bus = (u32)parse_dec(tmp);
            scpy(p, "/sys/bus/usb/devices/"); scat(p, name); scat(p, "/devnum");
            if (read_sys_str(p, tmp, sizeof(tmp)) != 0) continue;
            u32 dev = (u32)parse_dec(tmp);
            char b3[4], d3[4]; fmt_3dec(b3, bus); fmt_3dec(d3, dev);
            scpy(devpath, "/dev/bus/usb/"); scat(devpath, b3); scat(devpath, "/"); scat(devpath, d3);
            break;
        }
        if (devpath[0]) break;
    }
    sys_close((int)dfd);
    if (!devpath[0]) return -1;
    s64 fd = sys_open(devpath, O_RDWR, 0);
    if (fd < 0) return -1;
    u32 iface = IFACE_BULK10;
    if (sys_ioctl((int)fd, USBDEVFS_CLAIMINTERFACE, &iface) < 0) {
        sys_close((int)fd);
        return -1;
    }
    return (int)fd;
}

static void close_sparrow2_bulk10(int fd)
{
    if (fd < 0) return;
    u32 iface = IFACE_BULK10;
    sys_ioctl(fd, USBDEVFS_RELEASEINTERFACE, &iface);
    sys_close(fd);
}

static s64 bulk_xfer(int fd, u32 ep, void *buf, u32 len, u32 timeout_ms)
{
    struct usbdevfs_bulktransfer bt = { ep, len, timeout_ms, 0, buf };
    return sys_ioctl(fd, USBDEVFS_BULK, &bt);
}

static int bulk_read_exact(int fd, u8 *dst, u32 total, u32 timeout_ms)
{
    u32 got = 0;
    u64 empty_deadline = 0;
    while (got < total) {
        u32 rem = total - got;
        u32 chunk = rem > 65536u ? 65536u : rem;
        s64 n = bulk_xfer(fd, EP_IN, dst + got, chunk, timeout_ms);
        if (n < 0) return -1;
        if (n == 0) {
            u64 now = now_us();
            if (!empty_deadline) empty_deadline = now + timeout_ms * 1000ULL;
            if (now >= empty_deadline) return -1;
            continue;
        }
        empty_deadline = 0;
        got += (u32)n;
    }
    return 0;
}

/* ---- Pipelined (async) IQ capture ----
 * The hook pushes the 2 MB capture as ~976 separate 2 KiB USB transfers (the
 * DJI device driver accepts 2 KiB per write). The synchronous reader paid a
 * syscall + resubmit round trip per 2 KiB, which is what held capture at
 * ~16 MB/s (~110 ms). Here the request is sent and ~1100 2 KiB reads are
 * queued at once, so the host never makes the hook wait; and because they are
 * queued before decoding the previous frame, the transfer overlaps decode.
 * Each read lands in its own slot and the slots are stitched together in
 * order, so a short or empty transfer can never shift the data. */
#define USBDEVFS_SUBMITURB        0x8038550aUL
#define USBDEVFS_DISCARDURB       0x0000550bUL
#define USBDEVFS_REAPURBNDELAY    0x4008550dUL
#define USBDEVFS_URB_TYPE_BULK    3u
#define ASYNC_SLOT                2048u
#define ASYNC_SLOTS               2600u   /* transfers are 1-2 KiB: ~1950 needed for 2 MB, plus margin */

struct usbdevfs_urb {
    u8   type;
    u8   endpoint;
    int  status;
    u32  flags;
    void *buffer;
    int  buffer_length;
    int  actual_length;
    int  start_frame;
    int  number_of_packets;
    int  error_count;
    u32  signr;
    void *usercontext;
};

static struct usbdevfs_urb g_aurb[ASYNC_SLOTS];
static u8  g_aslot[ASYNC_SLOTS][ASYNC_SLOT];
static u8  g_adone[ASYNC_SLOTS];
static u32 g_an_urbs;        /* URBs submitted for the in-flight capture */
static u32 g_alen;           /* expected payload length */
static int g_async_pending;  /* a capture is in flight on the bulk pipe */
/* Off by default: measured on fw 01.00.1400, queuing 2600 reads did not beat
 * the synchronous reader (capture wait 153 ms vs ~112 ms). The limit is the
 * hook side (its USB writes go out 1-2 KiB at a time), not host round trips.
 * Kept for when the hook sends larger transfers. */
static int g_async_disabled = 1;
static void sleep_ms(u32 ms);

static void async_log(const char *what, s64 a, s64 b)
{
    static u32 n;
    if (n >= 12u) return;
    n++;
    char m[128], *mp = m;
    mp = buf_str(mp, "async: "); mp = buf_str(mp, what);
    mp = buf_str(mp, " "); mp = buf_s64(mp, a);
    mp = buf_str(mp, " "); mp = buf_s64(mp, b);
    mp = buf_str(mp, "\n");
    out_str(m);
}

/* Discard what is still queued and reap everything, so the pipe is idle. */
static void iq_async_drop_all(int fd)
{
    for (u32 i = 0; i < g_an_urbs; i++)
        if (!g_adone[i]) sys_ioctl(fd, USBDEVFS_DISCARDURB, &g_aurb[i]);
    u32 left = 0;
    for (u32 i = 0; i < g_an_urbs; i++) if (!g_adone[i]) left++;
    for (u32 spin = 0; left > 0u && spin < 3000u; ) {
        void *u = 0;
        if (sys_ioctl(fd, USBDEVFS_REAPURBNDELAY, &u) < 0) { sleep_ms(1); spin++; continue; }
        u32 idx = (u32)((struct usbdevfs_urb *)u - g_aurb);
        if (idx < g_an_urbs && !g_adone[idx]) { g_adone[idx] = 1; left--; }
    }
    g_an_urbs = 0;
    g_async_pending = 0;
}

/* Send the capture request and queue the reads. 0 = in flight. */
static int iq_async_start(int fd, u32 amask, u32 len)
{
    struct odji_req req = { ODJI_MAGIC, CMD_IQ_CAPTURE, 0x00103100u, len, amask, 0xffffu };
    /* Queue the reads first: the hook can then stream as soon as it is asked */
    g_an_urbs = 0;
    g_alen = len;
    mset(g_adone, 0, sizeof(g_adone));
    for (u32 i = 0; i < ASYNC_SLOTS; i++) {
        struct usbdevfs_urb *u = &g_aurb[i];
        mset(u, 0, sizeof(*u));
        u->type = USBDEVFS_URB_TYPE_BULK;
        u->endpoint = EP_IN;
        u->buffer = g_aslot[i];
        u->buffer_length = (int)ASYNC_SLOT;
        s64 rc = sys_ioctl(fd, USBDEVFS_SUBMITURB, u);
        if (rc < 0) {
            async_log("SUBMITURB failed rc/index", rc, i);
            g_async_pending = 1;
            iq_async_drop_all(fd);   /* nothing requested yet: safe to undo */
            g_async_disabled = 1;
            return -1;
        }
        g_an_urbs++;
    }
    g_async_pending = 1;
    if (bulk_xfer(fd, EP_OUT, &req, sizeof(req), 2000) != (s64)sizeof(req)) {
        iq_async_drop_all(fd);
        return -1;
    }
    return 0;
}

/* Wait for the in-flight capture and stitch it into dst. 0 = complete. */
static int iq_async_finish(int fd, struct odji_rsp *rsp, u8 *dst, u32 dst_max, u32 tmo_ms)
{
    if (!g_async_pending) return -1;
    const u32 need = (u32)sizeof(struct odji_rsp) + g_alen;
    u32 next = 0;          /* next slot to stitch, in submit order */
    u32 have = 0;          /* stream bytes stitched so far */
    int bad = 0;
    u64 deadline = now_us() + (u64)tmo_ms * 1000ULL;
    while (have < need && next < g_an_urbs) {
        if (g_adone[next]) {
            struct usbdevfs_urb *ur = &g_aurb[next];
            if (ur->status != 0) { bad = 1; async_log("urb status/index", ur->status, next); break; }
            u32 n = (u32)ur->actual_length;
            for (u32 k = 0; k < n && have < need; k++, have++) {
                u8 b = g_aslot[next][k];
                if (have < sizeof(struct odji_rsp)) ((u8 *)rsp)[have] = b;
                else if (have - sizeof(struct odji_rsp) < dst_max) dst[have - sizeof(struct odji_rsp)] = b;
            }
            next++;
            continue;
        }
        void *u = 0;
        if (sys_ioctl(fd, USBDEVFS_REAPURBNDELAY, &u) < 0) {
            if (now_us() > deadline) { bad = 1; async_log("timeout have/need", have, need); break; }
            sleep_ms(1);
            continue;
        }
        u32 idx = (u32)((struct usbdevfs_urb *)u - g_aurb);
        if (idx < g_an_urbs) g_adone[idx] = 1;
    }
    /* The rest of the queued reads saw no data (nothing else was asked for) */
    iq_async_drop_all(fd);
    if (!bad && have < need) {
        /* Out of slots: finish synchronously so the pipe stays in step */
        async_log("slots short, sync tail have/need", have, need);
        while (have < need) {
            u32 rem = need - have;
            if (rem > 65536u) rem = 65536u;
            s64 n = bulk_xfer(fd, EP_IN, g_aslot[0], rem > ASYNC_SLOT ? ASYNC_SLOT : rem, 3000);
            if (n < 0) { bad = 1; break; }
            for (s64 k = 0; k < n; k++, have++) {
                u8 b = g_aslot[0][k];
                if (have < sizeof(struct odji_rsp)) ((u8 *)rsp)[have] = b;
                else if (have - sizeof(struct odji_rsp) < dst_max) dst[have - sizeof(struct odji_rsp)] = b;
            }
        }
    }
    if (bad) return -1;
    if (rsp->magic != ODJI_MAGIC || rsp->cmd != CMD_IQ_CAPTURE || rsp->len != g_alen) {
        async_log("bad header len/want", rsp->len, g_alen);
        return -1;
    }
    return 0;
}

static int s2_cmd(int fd, u32 cmd, u32 a0, u32 a1, u32 a2, u32 a3,
                  struct odji_rsp *rsp, void *payload, u32 max_len, u32 tmo)
{
    /* Never interleave a command with an in-flight pipelined capture */
    if (g_async_pending) {
        struct odji_rsp drop;
        (void)iq_async_finish(fd, &drop, 0, 0, 3000); /* result dropped */
    }
    struct odji_req req = { ODJI_MAGIC, cmd, a0, a1, a2, a3 };
    if (bulk_xfer(fd, EP_OUT, &req, sizeof(req), 2000) != (s64)sizeof(req)) return -1;
    if (bulk_read_exact(fd, (u8 *)rsp, sizeof(*rsp), tmo) != 0) return -1;
    if (rsp->magic != ODJI_MAGIC || rsp->cmd != cmd) return -1;
    if (rsp->len > 0) {
        if (!payload || rsp->len > max_len) {
            /* Caller's buffer is too small: still read the payload, or it stays
             * in the IN pipe and every later response is misframed. */
            static u8 drain[4096];
            u32 left = rsp->len;
            while (left > 0) {
                u32 n = left > sizeof(drain) ? (u32)sizeof(drain) : left;
                if (bulk_read_exact(fd, drain, n, tmo) != 0) break;
                left -= n;
            }
            return -1;
        }
        if (bulk_read_exact(fd, (u8 *)payload, rsp->len, tmo) != 0) return -1;
    }
    return 0;
}

/* ---- Instrumented synchronous IQ capture (fps investigation) ----
 * Same wire protocol as s2_cmd(CMD_IQ_CAPTURE); records where the time goes:
 * request write, wait for the 16-byte header (= hook acquisition), payload. */
/* IQ_WIN: queued-read window for the capture payload (measured 81 -> 68 ms per
 * 2 MB vs one blocking read per transfer). Build with -DIQ_WIN=0 for the old
 * synchronous reader. */
#ifndef IQ_WIN
#define IQ_WIN 16u
#endif
#ifndef IQ_RD_CHUNK
#define IQ_RD_CHUNK 65536u
#endif
static u64 g_tq_req, g_tq_hdr, g_tq_pay, g_tq_reads, g_tq_zero, g_tq_maxrd, g_tq_slow_us, g_tq_n;
static u64 g_tq_bytes;   /* payload bytes actually transferred */
static u64 g_tq_xcmd;    /* Phase 0: time in the extra READ_MEM request/header round trips */
static u32 g_tq_st, g_tq_wmin = 0xffffffffu, g_tq_wmax, g_tq_nowrap; /* ring status: last, write-offset range, captures without the wrap flag */
static void tq_note_status(u32 st, u32 ring_base)
{
    g_tq_st = st;
    if (!(st & 1u) || st <= ring_base) { g_tq_nowrap++; return; }
    u32 w = st - ring_base;
    if (w < g_tq_wmin) g_tq_wmin = w;
    if (w > g_tq_wmax) g_tq_wmax = w;
}
static u32 g_tq_hist[6]; /* read sizes: <=512, <=1024, <=2048, <=4096, <=16384, >16384 */

/* Read one command's payload (len bytes) into dst. Shared by the full capture
 * and the Phase 0 clean-window reads. 0 = ok, -1 = USB error. */
static int iq_read_payload(int fd, u8 *dst, u32 len)
{
    u32 got = 0;
#if IQ_WIN > 0
    /* Sliding window of queued reads: the hook sends 2048 B + ZLP per write, so
     * each 4 KiB URB completes with one 2 KiB transfer. Keeping IQ_WIN of them
     * queued takes the host syscall round trip out of the per-transfer path. */
    {
        static struct usbdevfs_urb wu[IQ_WIN];
        static u8 wb[IQ_WIN][4096];
        u32 sub = 0, reaped = 0;
        int bad = 0;
        u64 deadline = now_us() + 3000000ULL;
        while (got < len && !bad) {
            /* top up: assume >= 2048 B per outstanding URB so we never over-ask by much */
            while (sub - reaped < IQ_WIN && got + (sub - reaped) * 2048u < len) {
                struct usbdevfs_urb *u = &wu[sub % IQ_WIN];
                mset(u, 0, sizeof(*u));
                u->type = USBDEVFS_URB_TYPE_BULK;
                u->endpoint = EP_IN;
                u->buffer = wb[sub % IQ_WIN];
                u->buffer_length = 4096;
                if (sys_ioctl(fd, USBDEVFS_SUBMITURB, u) < 0) { bad = 1; break; }
                sub++;
            }
            if (bad) break;
            void *r = 0;
            if (sys_ioctl(fd, USBDEVFS_REAPURBNDELAY, &r) < 0) {
                if (now_us() > deadline) { bad = 1; break; }
                struct { int fd; s16 ev, rev; } pf = { fd, 4, 0 };
                struct timespec pt = { 0, 20000000 };
                sc6(73 /* ppoll */, (u64)&pf, 1, (u64)&pt, 0, 0, 0);
                continue;
            }
            struct usbdevfs_urb *u = (struct usbdevfs_urb *)r;
            if (u != &wu[reaped % IQ_WIN] || u->status != 0) { reaped++; bad = 1; break; }
            u32 n = (u32)u->actual_length;
            if (n > len - got) n = len - got;
            const u8 *src = wb[reaped % IQ_WIN];
            for (u32 k = 0; k < n; k++) dst[got + k] = src[k];
            got += n;
            reaped++;
            g_tq_reads++;
            if (n == 0) g_tq_zero++;
            if (n > g_tq_maxrd) g_tq_maxrd = n;
        }
        /* drain anything still queued (only on error or a short over-ask) */
        for (u32 i = reaped; i < sub; i++) sys_ioctl(fd, USBDEVFS_DISCARDURB, &wu[i % IQ_WIN]);
        for (u32 spin = 0; reaped < sub && spin < 2000u; ) {
            void *r = 0;
            if (sys_ioctl(fd, USBDEVFS_REAPURBNDELAY, &r) < 0) { sleep_ms(1); spin++; continue; }
            reaped++;
        }
        if (bad) return -1;
    }
#endif
    while (got < len) {
        u32 rem = len - got;
        u32 chunk = rem > IQ_RD_CHUNK ? IQ_RD_CHUNK : rem;
        u64 r0 = now_us();
        s64 n = bulk_xfer(fd, EP_IN, dst + got, chunk, 3000);
        u64 r1 = now_us();
        if (n < 0) return -1;
        g_tq_reads++;
        if (r1 - r0 > g_tq_slow_us) g_tq_slow_us = r1 - r0;
        if (n == 0) { g_tq_zero++; continue; }
        if ((u64)n > g_tq_maxrd) g_tq_maxrd = (u64)n;
        g_tq_hist[n <= 512 ? 0 : n <= 1024 ? 1 : n <= 2048 ? 2 : n <= 4096 ? 3 : n <= 16384 ? 4 : 5]++;
        got += (u32)n;
    }
    g_tq_bytes += len;
    return 0;
}

static int iq_capture_timed(int fd, u32 len, u32 amask, struct odji_rsp *rsp, u8 *dst, u32 max_len)
{
    struct odji_req req = { ODJI_MAGIC, CMD_IQ_CAPTURE, 0x00103100u, len, amask, 0xffffu };
    u64 a = now_us();
    if (bulk_xfer(fd, EP_OUT, &req, sizeof(req), 2000) != (s64)sizeof(req)) return -1;
    u64 b = now_us();
    if (bulk_read_exact(fd, (u8 *)rsp, sizeof(*rsp), 3000) != 0) return -1;
    u64 c = now_us();
    if (rsp->magic != ODJI_MAGIC || rsp->cmd != CMD_IQ_CAPTURE) return -1;
    if (rsp->len > max_len) return -1;
    if (iq_read_payload(fd, dst, rsp->len) != 0) return -1;
    u64 d = now_us();
    g_tq_req += b - a; g_tq_hdr += c - b; g_tq_pay += d - c; g_tq_n++;
    tq_note_status(rsp->status, 0x731d8000u);
    return 0;
}

/* ---- Phase 0 (findings/sdr/streaming-redesign-plan.md, section 4): arm, then
 * read only the clean ring windows ----
 * CMD_IQ_CAPTURE reads all FW_IQ_DUMP_MAX ring bytes; 480 KiB of them (the
 * junk window) are thrown away by clean_run(). Here the hook arms and freezes
 * the ring exactly as before (CMD_IQ_ARM_ONLY runs the same run_iq_capture()
 * and stops the DMA before it answers, so the reads see a static snapshot),
 * and two CMD_READ_MEM calls fetch only what process_iq_frame() looks at:
 *   upper clean window: raw [FW_IQ_JUNK_HI, FW_IQ_DUMP_MAX)   -> same offset in dst
 *   ring head:          raw [0, max(write pointer, 32 KiB))  -> offset 0
 * The head holds the newest samples (written after the wrap: the tail of the
 * clean run) and the first 4096 pairs, which feed the RMS/FFT/scope. dst keeps
 * the raw ring layout and rsp gets the arm status, so g_cap_raw / g_cap_st /
 * clean_run() see what a full capture would give them; bytes that are not
 * read are never looked at. Both lengths are multiples of 2048, so every
 * transfer has the same 2 KiB + ZLP shape as the full capture.
 * READ_MEM goes through the same send path as the capture payload (hook
 * usb_send_all), is limited to FW_IQ_DUMP_MAX per call and to the hook's read
 * allow-list (SHARERAM 0x73000000..0x73400000 holds the whole ring).
 * Returns 0 ok, -1 USB error, -2 the hook refused (fall back to full capture). */
#ifndef PHASE0_CLEAN_READ
#define PHASE0_CLEAN_READ 1   /* build with -DPHASE0_CLEAN_READ=0 for full captures only */
#endif
#define P0_STATS_BYTES 0x8000u /* first 4096 pairs: RMS/DC, FFT, FM scope */
_Static_assert((FW_IQ_DUMP_MAX - FW_IQ_JUNK_HI) % 2048u == 0u && FW_IQ_JUNK_LO % 2048u == 0u &&
               P0_STATS_BYTES <= FW_IQ_JUNK_LO, "clean windows must be whole 2 KiB transfers");
static int g_p0_enabled = PHASE0_CLEAN_READ; /* runtime: analog.cmd "capmode clean|full" */
static u32 g_p0_fail;                        /* consecutive USB errors in clean mode */

static int p0_read_mem(int fd, u32 addr, u32 len, u8 *dst)
{
    struct odji_req req = { ODJI_MAGIC, CMD_READ_MEM, addr, len, 0u, 0u };
    struct odji_rsp r;
    u64 a = now_us();
    if (bulk_xfer(fd, EP_OUT, &req, sizeof(req), 2000) != (s64)sizeof(req)) return -1;
    if (bulk_read_exact(fd, (u8 *)&r, sizeof(r), 3000) != 0) return -1;
    g_tq_xcmd += now_us() - a;
    if (r.magic != ODJI_MAGIC || r.cmd != CMD_READ_MEM) return -1;
    if (r.status != 0u || r.len != len) {
        /* refused (0xe0000002 + 4-byte code) or an unexpected length: take the
         * small payload off the pipe so the next command stays in step */
        u8 junk[64];
        if (r.len > sizeof(junk)) return -1;
        if (r.len && bulk_read_exact(fd, junk, r.len, 3000) != 0) return -1;
        return -2;
    }
    return iq_read_payload(fd, dst, len);
}

static int iq_capture_clean_timed(int fd, u32 amask, struct odji_rsp *rsp, u8 *dst, u32 max_len)
{
    if (max_len < FW_IQ_DUMP_MAX) return -2;
    struct odji_req req = { ODJI_MAGIC, CMD_IQ_ARM_ONLY, 0x00103100u, FW_IQ_DUMP_MAX, amask, 0xffffu };
    u32 res[8];
    u64 a = now_us();
    if (bulk_xfer(fd, EP_OUT, &req, sizeof(req), 2000) != (s64)sizeof(req)) return -1;
    u64 b = now_us();
    if (bulk_read_exact(fd, (u8 *)rsp, sizeof(*rsp), 3000) != 0) return -1;
    u64 c = now_us();
    if (rsp->magic != ODJI_MAGIC || rsp->cmd != CMD_IQ_ARM_ONLY) return -1;
    if (rsp->len != sizeof(res)) {
        /* a hook without CMD_IQ_ARM_ONLY answers 0xdead0001 with no payload */
        u8 junk[64];
        if (rsp->len > sizeof(junk)) return -1;
        if (rsp->len && bulk_read_exact(fd, junk, rsp->len, 3000) != 0) return -1;
        return -2;
    }
    if (bulk_read_exact(fd, (u8 *)res, sizeof(res), 3000) != 0) return -1;
    /* res[0] = status: write pointer when the wrap was seen, bit0 = wrapped
     * (identical to the status CMD_IQ_CAPTURE returns); res[1] = armed length */
    u32 st = res[0];
    if (res[1] != FW_IQ_DUMP_MAX) return -2;
    u32 head = P0_STATS_BYTES;
    if ((st & 1u) && st > FW_IQ_DUMP_DST) {
        u32 w = st - FW_IQ_DUMP_DST;           /* bytes written after the wrap */
        if (w > head) head = w;
    }
    head = (head + 2047u) & ~2047u;
    if (head > FW_IQ_JUNK_LO) head = FW_IQ_JUNK_LO; /* pointer in/after the junk: whole lower clean piece */
    int rc = p0_read_mem(fd, FW_IQ_DUMP_DST + FW_IQ_JUNK_HI, FW_IQ_DUMP_MAX - FW_IQ_JUNK_HI,
                         dst + FW_IQ_JUNK_HI);
    if (rc != 0) return rc;
    rc = p0_read_mem(fd, FW_IQ_DUMP_DST, head, dst);
    if (rc != 0) return rc;
    u64 d = now_us();
    rsp->cmd = CMD_IQ_CAPTURE;      /* hand the caller a full-capture shaped reply */
    rsp->status = st;
    rsp->len = FW_IQ_DUMP_MAX;
    g_tq_req += b - a; g_tq_hdr += c - b; g_tq_pay += d - c; g_tq_n++;
    tq_note_status(st, FW_IQ_DUMP_DST);
    return 0;
}

/* ---- Read E3T CPU/SoC temperature in Celsius ---- */
static s32 read_soc_temp_c(void)
{
    char tmp[32];
    if (read_sys_str("/sys/class/thermal/thermal_zone0/temp", tmp, sizeof(tmp)) == 0) {
        s32 v = parse_dec(tmp);
        if (v > 1000) v /= 1000;
        if (v >= 0 && v <= 125) return v;
    }
    return 42;
}

/* ---- Atomic file writer ---- */
static int write_file_atomic(const char *tmp_path, const char *final_path, const void *buf, size_t len)
{
    s64 fd = sys_open(tmp_path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0) return -1;
    size_t off = 0;
    const u8 *p = (const u8 *)buf;
    while (off < len) {
        s64 n = sys_write((int)fd, p + off, len - off);
        if (n <= 0) { sys_close((int)fd); return -1; }
        off += (size_t)n;
    }
    sys_close((int)fd);
    sys_rename(tmp_path, final_path);
    return 0;
}

/* ---- Canvas publisher without block reallocation ----
 * write_file_atomic() truncates and re-creates the tmp file every frame; on
 * the goggles' ext4 (nodelalloc) that costs ~16 ms per 900 KiB canvas, most
 * of the canvas thread's time.  Instead overwrite a preallocated back buffer
 * in place and atomically swap it with the canvas (renameat2 RENAME_EXCHANGE):
 * readers only ever open a complete frame, and the blocks are reused.  Hard
 * links are refused on the goggles, so no link-based scheme.  Any failure
 * falls back to write_file_atomic for good. */
#define PATH_CANVAS_BACK ODJI_DIR "/sdr-canvas.back"
static s64 g_cback_fd = -1;
static int g_cback_broken;
static int write_canvas_fast(const void *buf, size_t len)
{
    const char *why = 0;
    if (g_cback_broken)
        return write_file_atomic(PATH_CANVAS_TMP, PATH_CANVAS_BIN, buf, len);
    if (g_cback_fd < 0) {
        /* First frame: publish normally, then create the back buffer. */
        if (write_file_atomic(PATH_CANVAS_TMP, PATH_CANVAS_BIN, buf, len) != 0) return -1;
        g_cback_fd = sys_open(PATH_CANVAS_BACK, O_RDWR | O_CREAT | O_TRUNC, 0644);
        if (g_cback_fd < 0) { why = "open"; goto broken; }
        return 0;
    }
    size_t off = 0;
    const u8 *p = (const u8 *)buf;
    while (off < len) {
        s64 n = sc6(68 /* pwrite64 */, (u64)g_cback_fd, (u64)(p + off), len - off, off, 0, 0);
        if (n <= 0) { why = "pwrite"; goto broken; }
        off += (size_t)n;
    }
    /* renameat2(back, canvas, RENAME_EXCHANGE): canvas <-> back atomically.
     * Our fd keeps pointing at the inode, which is now the canvas; the next
     * frame must go into the other inode, so reopen the back name. */
    if (sc6(276 /* renameat2 */, (u64)AT_FDCWD, (u64)PATH_CANVAS_BACK, (u64)AT_FDCWD,
            (u64)PATH_CANVAS_BIN, 2u /* RENAME_EXCHANGE */, 0) != 0) { why = "renameat2"; goto broken; }
    sys_close((int)g_cback_fd);
    g_cback_fd = sys_open(PATH_CANVAS_BACK, O_RDWR, 0);
    if (g_cback_fd < 0) { why = "reopen"; goto broken; }
    return 0;
broken:
    err_str("canvas: fast publish disabled at ");
    err_str(why);
    err_str("\n");
    g_cback_broken = 1;
    if (g_cback_fd >= 0) { sys_close((int)g_cback_fd); g_cback_fd = -1; }
    return write_file_atomic(PATH_CANVAS_TMP, PATH_CANVAS_BIN, buf, len);
}

/* ---- Fixed-point 256-point Radix-2 FFT + FM Discriminator ---- */
/* Q15 sin table for angles 0..64 (0..pi/2), generated with round(32767*sin(k*pi/128)) */
static const s16 SIN_Q15[65] = {
        0,   804,  1608,  2410,  3212,  4011,  4808,  5602,
     6393,  7179,  7962,  8739,  9512, 10278, 11039, 11793,
    12539, 13279, 14010, 14732, 15446, 16151, 16846, 17530,
    18204, 18868, 19519, 20159, 20787, 21403, 22005, 22594,
    23170, 23731, 24279, 24811, 25329, 25832, 26319, 26790,
    27245, 27683, 28105, 28510, 28898, 29268, 29621, 29956,
    30273, 30571, 30852, 31113, 31356, 31580, 31785, 31971,
    32137, 32285, 32412, 32521, 32609, 32678, 32728, 32757,
    32767
};

static s16 lut_sin(u32 idx256)
{
    idx256 &= 255u;
    if (idx256 <= 64u)  return SIN_Q15[idx256];
    if (idx256 <= 128u) return SIN_Q15[128u - idx256];
    if (idx256 <= 192u) return (s16)(-SIN_Q15[idx256 - 128u]);
    return (s16)(-SIN_Q15[256u - idx256]);
}
static s16 lut_cos(u32 idx256) { return lut_sin(idx256 + 64u); }

static void fft256(s32 *re, s32 *im)
{
    /* Bit-reversal permutation */
    for (u32 i = 1u, j = 0u; i < 256u; i++) {
        u32 bit = 128u;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            s32 tr = re[i]; re[i] = re[j]; re[j] = tr;
            s32 ti = im[i]; im[i] = im[j]; im[j] = ti;
        }
    }
    /* Radix-2 DIT stages */
    for (u32 len = 2u; len <= 256u; len <<= 1) {
        u32 half = len >> 1;
        u32 step = 256u / len;
        for (u32 i = 0u; i < 256u; i += len) {
            u32 ang = 0u;
            for (u32 j = 0u; j < half; j++) {
                s32 wr = lut_cos(ang);
                s32 wi = -lut_sin(ang);
                u32 u = i + j, v = u + half;
                s32 tr = (s32)(((s64)re[v] * wr - (s64)im[v] * wi) >> 15);
                s32 ti = (s32)(((s64)re[v] * wi + (s64)im[v] * wr) >> 15);
                re[v] = (re[u] - tr) >> 1;
                im[v] = (im[u] - ti) >> 1;
                re[u] = (re[u] + tr) >> 1;
                im[u] = (im[u] + ti) >> 1;
                ang += step;
            }
        }
    }
}

/* Fast integer FM phase discriminator: returns instantaneous freq in [-127, +127] */
static inline s32 fast_fm_discrim(s32 i0, s32 q0, s32 i1, s32 q1)
{
    /* z1 * conj(z0) = (i1*i0 + q1*q0) + j*(q1*i0 - i1*q0) */
    s32 dot   = i1 * i0 + q1 * q0;
    s32 cross = q1 * i0 - i1 * q0;
    s32 ad = dot < 0 ? -dot : dot;
    s32 ac = cross < 0 ? -cross : cross;
    s32 denom = ad + ac + 1;
    /* Octant-approximate atan2 scaled to [-127, +127] */
    s32 r;
    if (dot >= 0) {
        r = (cross * 64) / denom;
    } else {
        s32 sgn = (cross >= 0) ? 1 : -1;
        r = sgn * (127 - (ad * 64) / denom);
    }
    return r;
}

/* ---- Global daemon & DSP state (static BSS) ---- */
#define ANALOG_IQ_BYTES  0x001e8000u  /* 1,998,848 B = 16.27 ms @ 15.36 MSPS: hook max (IQ_DUMP_MAX), ~one full video field so each decode sees a vsync */
static u8  g_iq_buf[ANALOG_IQ_BYTES]; /* ~1.9 MiB I/Q capture buffer */
static s16 g_demod_iq[249856 * 2];    /* DC-centered de-interleaved I/Q for FM-CVBS demod */
#define FM_BB_RATE      7680000u
#define FM_STREAM_BYTES (FM_BB_RATE * 60u)
#define FMS_BURST     3840000u  /* 0.5 s of CMD_FM_SIN_STREAM, multiple of 1 KiB */
#define FMS_CHUNK     61440u
#define FMS_MIN_LINES 150u      /* detected H-syncs per field: good ~190-250, off-signal <60 */
static fm_cvbs_demod_t g_demod;
static fm_cvbs_demod_t g_demod_save; /* rollback copy for rejected bursts */
static uint32_t g_pending_rows[(CVBS_OUT_H_MAX + 32) * CVBS_OUT_W]; /* burst lines parked until V-sync */
static int g_demod_inited;
static u32 g_psd_db[256];             /* latest 256-bin FFT PSD (0..100 dB) */
static u32 g_psd_peak[256];       /* peak-hold PSD */
static u8  g_waterfall[120][256]; /* 120-row scrolling waterfall */
static u32 g_wf_row;
static s8  g_fm_scope[512];       /* demodulated FM baseband waveform preview */
static u32 g_last_rms_x10;        /* rms_x10 from most recent process_iq_frame */
static int g_radio_demod;          /* 1 = use CMD_FM_DEMOD (on-radio), 0 = CMD_IQ_CAPTURE (ARM-side) */
static u32 g_fms_flags = 2u;
static int g_fms_keep = 1;             /* CMD_FM_SIN_STREAM a3 bit2: leave the RX ring armed between bursts (re-arming every burst crashes the L1C after ~10 min) */
static int g_no_fms;
static u32 g_fms_bw;                /* CMD_FM_SIN_STREAM a2: RX bw code for both scan slots (0 = keep) */               /* --no-fms: keep the Phase 0 I/Q path */      /* CMD_FM_SIN_STREAM a3: bit1 = limiter mode */
static int g_stream_mode;          /* 1 = CMD_FM_DEMOD_STREAM, 2 = CMD_FM_SIN_STREAM bursts */
static u32 g_scan_rms[11][8];     /* x100 RMS from last channel scan */
static s32 g_scan_db[11][8];      /* estimated dBm from last channel scan */
static u8  g_scan_hit[11][8];     /* 1 = active carrier above noise floor */
static char g_scan_mask_hex[24] = "0000000000000000000000";

static struct {
    struct sdr_canvas_hdr hdr;
    u32 pixels[CANVAS_W * CANVAS_H];
} g_canvas;

/* Tiny 5x7 ASCII bitmap font (uppercase + digits + symbols) for canvas HUD */
static u8 font5x7_row(char c, int r)
{
    if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
    static const u8 DIG[10][7] = {
        {0x0e,0x11,0x13,0x15,0x19,0x11,0x0e}, {0x04,0x0c,0x04,0x04,0x04,0x04,0x0e},
        {0x0e,0x11,0x01,0x06,0x08,0x10,0x1f}, {0x1e,0x01,0x01,0x0e,0x01,0x01,0x1e},
        {0x02,0x06,0x0a,0x12,0x1f,0x02,0x02}, {0x1f,0x10,0x1e,0x01,0x01,0x11,0x0e},
        {0x06,0x08,0x10,0x1e,0x11,0x11,0x0e}, {0x1f,0x01,0x02,0x04,0x08,0x08,0x08},
        {0x0e,0x11,0x11,0x0e,0x11,0x11,0x0e}, {0x0e,0x11,0x11,0x0f,0x01,0x02,0x0c}
    };
    static const u8 LET[26][7] = {
        {0x0e,0x11,0x11,0x1f,0x11,0x11,0x11}, {0x1e,0x11,0x11,0x1e,0x11,0x11,0x1e},
        {0x0e,0x11,0x10,0x10,0x10,0x11,0x0e}, {0x1c,0x12,0x11,0x11,0x11,0x12,0x1c},
        {0x1f,0x10,0x10,0x1e,0x10,0x10,0x1f}, {0x1f,0x10,0x10,0x1e,0x10,0x10,0x10},
        {0x0e,0x11,0x10,0x17,0x11,0x11,0x0f}, {0x11,0x11,0x11,0x1f,0x11,0x11,0x11},
        {0x0e,0x04,0x04,0x04,0x04,0x04,0x0e}, {0x07,0x02,0x02,0x02,0x02,0x12,0x0c},
        {0x11,0x12,0x14,0x18,0x14,0x12,0x11}, {0x10,0x10,0x10,0x10,0x10,0x10,0x1f},
        {0x11,0x1b,0x15,0x15,0x11,0x11,0x11}, {0x11,0x19,0x15,0x13,0x11,0x11,0x11},
        {0x0e,0x11,0x11,0x11,0x11,0x11,0x0e}, {0x1e,0x11,0x11,0x1e,0x10,0x10,0x10},
        {0x0e,0x11,0x11,0x11,0x15,0x12,0x0d}, {0x1e,0x11,0x11,0x1e,0x14,0x12,0x11},
        {0x0f,0x10,0x10,0x0e,0x01,0x01,0x1e}, {0x1f,0x04,0x04,0x04,0x04,0x04,0x04},
        {0x11,0x11,0x11,0x11,0x11,0x11,0x0e}, {0x11,0x11,0x11,0x11,0x11,0x0a,0x04},
        {0x11,0x11,0x11,0x15,0x15,0x1b,0x11}, {0x11,0x11,0x0a,0x04,0x0a,0x11,0x11},
        {0x11,0x11,0x0a,0x04,0x04,0x04,0x04}, {0x1f,0x01,0x02,0x04,0x08,0x10,0x1f}
    };
    if (r < 0 || r >= 7) return 0;
    if (c >= '0' && c <= '9') return DIG[c - '0'][r];
    if (c >= 'A' && c <= 'Z') return LET[c - 'A'][r];
    if (c == '-') return (r == 3) ? 0x1f : 0;
    if (c == '+') return (r == 3) ? 0x1f : (r >= 1 && r <= 5) ? 0x04 : 0;
    if (c == '.') return (r == 6) ? 0x04 : 0;
    if (c == ':') return (r == 2 || r == 5) ? 0x04 : 0;
    if (c == '|') return 0x04;
    if (c == '/') return (r >= 1 && r <= 5) ? (u8)(1u << (r - 1)) : 0;
    return 0;
}

static void px_fill(u32 x, u32 y, u32 w, u32 h, u32 col)
{
    for (u32 j = 0; j < h && (y + j) < CANVAS_H; j++) {
        u32 *row = &g_canvas.pixels[(y + j) * CANVAS_W];
        for (u32 i = 0; i < w && (x + i) < CANVAS_W; i++) row[x + i] = col;
    }
}

static void px_text(u32 x, u32 y, const char *s, u32 col)
{
    while (*s && x + 6 < CANVAS_W) {
        for (int r = 0; r < 7; r++) {
            u8 bits = font5x7_row(*s, r);
            for (int c = 0; c < 5; c++) {
                if (bits & (0x10u >> c)) {
                    if (y + (u32)r < CANVAS_H && x + (u32)c < CANVAS_W)
                        g_canvas.pixels[(y + (u32)r) * CANVAS_W + (x + (u32)c)] = col;
                }
            }
        }
        x += 6;
        s++;
    }
}

static u32 thermal_color(u8 v)
{
    /* Dark blue -> cyan -> green -> yellow -> bright red */
    u32 r, g, b;
    if (v < 64u)       { r = 4; g = v * 2u; b = 32u + v * 3u; }
    else if (v < 128u) { u32 t = v - 64u; r = 4; g = 128u + t * 2u; b = 224u - t * 3u; }
    else if (v < 192u) { u32 t = v - 128u; r = t * 4u; g = 255u; b = 32u - (t >> 1); }
    else               { u32 t = v - 192u; r = 255u; g = 255u - t * 4u; b = t * 2u; }
    return 0xff000000u | (r << 16) | (g << 8) | b;
}

/* Dropout concealment: a line the decoder missed (lost sync for one line)
 * stays near-black in the frame buffer and shows as a thin black stripe.
 * Rows far darker than both nearest good rows (within 4) are rebuilt by
 * linear interpolation between them. Real dark scene content is kept because
 * it is never a 1..4-row band between two much brighter rows. */
static u8 g_row_luma[CVBS_OUT_H_MAX];
static void conceal_dropouts(fm_cvbs_demod_t *d)
{
    int h = d->out_h > 0 && d->out_h <= CVBS_OUT_H_MAX ? d->out_h : 240;
    for (int y = 0; y < h; y++) {
        const u32 *r = &d->fb[y * CVBS_OUT_W];
        u32 acc = 0;
        for (int x = 16; x < CVBS_OUT_W - 16; x += 8) acc += (r[x] >> 8) & 0xffu;
        g_row_luma[y] = (u8)(acc / ((CVBS_OUT_W - 32) / 8));
    }
    for (int y = 1; y < h - 1; y++) {
        if (g_row_luma[y] > 24u) continue;
        int a = y - 1, b = y + 1;
        while (b < h && b - y <= 4 && g_row_luma[b] <= 24u) b++;
        if (b >= h || b - y > 4) continue;
        u32 la = g_row_luma[a], lb = g_row_luma[b];
        u32 lo = la < lb ? la : lb;
        if (lo < 48u || lo < 3u * g_row_luma[y] + 24u) continue;
        const u32 *ra = &d->fb[a * CVBS_OUT_W], *rb = &d->fb[b * CVBS_OUT_W];
        int span = b - a;
        for (int k = y; k < b; k++) {
            u32 *rk = &d->fb[k * CVBS_OUT_W];
            u32 wb = (u32)(((k - a) * 256) / span), wa = 256u - wb;
            for (int x = 0; x < CVBS_OUT_W; x++) {
                u32 pa = ra[x], pb = rb[x];
                u32 rr = ((((pa >> 16) & 0xffu) * wa + ((pb >> 16) & 0xffu) * wb) >> 8);
                u32 gg = ((((pa >> 8) & 0xffu) * wa + ((pb >> 8) & 0xffu) * wb) >> 8);
                u32 bb2 = (((pa & 0xffu) * wa + (pb & 0xffu) * wb) >> 8);
                rk[x] = 0xff000000u | (rr << 16) | (gg << 8) | bb2;
            }
            g_row_luma[k] = (u8)((la * wa + lb * wb) >> 8);
        }
        y = b - 1;
    }
}

/* Rows that came out (almost) entirely black are failed decodes, not picture:
 * sync lost mid-line leaves the sampler on the blanking level, and the last
 * active row often has no video at all. Real scenes never produce a whole
 * row with <10% of its pixels above black between normally lit rows. Mark
 * them missing so the blit rebuilds them from the nearest good rows. */
/* Picture statistics for A/B runs (logged with the timing line): per video
 * frame rendered, rows decoded by that burst and rows rejected as black. */
static u64 g_st_vframes, g_st_rows_ok, g_st_rows_dark;
static void mark_dark_rows(fm_cvbs_demod_t *d)
{
    int h = d->out_h > 0 && d->out_h <= CVBS_OUT_H_MAX ? d->out_h : 240;
    u32 ok = 0, dark = 0;
    for (int y = 0; y < h; y++) {
        if (!d->line_ok[y]) continue;
        const u32 *r = &d->fb[y * CVBS_OUT_W];
        u32 lit = 0, n = 0;
        for (int x = 8; x < CVBS_OUT_W - 8; x += 8, n++)
            if (((r[x] >> 8) & 0xffu) > 16u) lit++;
        if (lit * 10u < n) { d->line_ok[y] = 0; dark++; } else ok++;
    }
    g_st_vframes++; g_st_rows_ok += ok; g_st_rows_dark += dark;
}

static u64 g_last_write_us;
static void render_canvas_src(fm_cvbs_demod_t *src, u32 mode, u32 freq_mhz,
                              const char *band_lbl, u32 ch_num, s32 sig_db, u32 ant_sel,
                              u32 hsync_score, u32 seq, int use_cvbs)
{
    g_canvas.hdr.magic       = SDR_CANVAS_MAGIC;
    g_canvas.hdr.w           = CANVAS_W;
    g_canvas.hdr.h           = CANVAS_H;
    g_canvas.hdr.seq         = seq;
    g_canvas.hdr.mode        = mode;
    g_canvas.hdr.freq_mhz    = freq_mhz;
    g_canvas.hdr.signal_db   = sig_db;
    g_canvas.hdr.ant_sel     = ant_sel;
    g_canvas.hdr.hsync_score = hsync_score;

    if (use_cvbs) {
        conceal_dropouts(src);
        mark_dark_rows(src);
        fm_cvbs_blit_640x360(src, g_canvas.pixels, (int)CANVAS_W);
        px_fill(0, 0, CANVAS_W, 24, 0xd0102434);
        px_fill(0, 23, CANVAS_W, 1, 0xff2fd3c8);
        char hud[128], *p = hud;
        p = buf_str(p, "ODJI SDR ");
        p = buf_str(p, band_lbl); p = buf_u64(p, ch_num);
        p = buf_str(p, " "); p = buf_u64(p, freq_mhz); p = buf_str(p, "M | ");
        p = buf_s64(p, sig_db); p = buf_str(p, "dBm | ");
        p = buf_str(p, src->detected_std == CVBS_STD_PAL ? "PAL " : "NTSC ");
        p = buf_str(p, src->color_locked ? "CLR | H" : "BW | H");
        p = buf_u64(p, src->hsync_count);
        p = buf_str(p, " V"); p = buf_u64(p, src->vsync_count);
        px_text(8, 8, hud, 0xffe8f7ff);
        /* No carrier on this channel: the raster is just noise the H-sync gate
         * let through. Dim it and say so, rather than showing a snow field.
         * The E-derived level is -55 dBm on an active carrier and <= -85 on an
         * empty channel, so -82 is a safe threshold. */
        if (sig_db <= -82) {
            for (u32 yy = 24; yy < CANVAS_H; yy++)
                for (u32 xx = 0; xx < CANVAS_W; xx++) {
                    u32 *px = &g_canvas.pixels[yy * CANVAS_W + xx];
                    u32 c = *px;
                    u32 r = ((c >> 16) & 0xff) / 4u, g = ((c >> 8) & 0xff) / 4u, b = (c & 0xff) / 4u;
                    *px = 0xff000000u | (r << 16) | (g << 8) | b;
                }
            px_text(CANVAS_W / 2u - 44u, CANVAS_H / 2u - 4u, "NO SIGNAL", 0xff6fe0ff);
        }
        u64 tw = now_us();
        write_canvas_fast(&g_canvas, sizeof(g_canvas));
        g_last_write_us = now_us() - tw;
        return;
    }

    /* Background */
    px_fill(0, 0, CANVAS_W, CANVAS_H, 0xff08121a);

    /* Top HUD bar (24 px) */
    px_fill(0, 0, CANVAS_W, 24, 0xff102434);
    px_fill(0, 23, CANVAS_W, 1, 0xff2fd3c8);
    char hud[128], *p = hud;
    p = buf_str(p, "ODJI SPARROW2 SDR | ");
    p = buf_str(p, mode == 2 ? "SCANNING " : (mode == 1 ? "ANALOG " : "DIGITAL "));
    p = buf_str(p, band_lbl); p = buf_u64(p, ch_num);
    p = buf_str(p, " "); p = buf_u64(p, freq_mhz); p = buf_str(p, " MHZ | ");
    p = buf_s64(p, sig_db); p = buf_str(p, " DBM | ");
    p = buf_str(p, ant_sel == 2 ? "ANT3" : (ant_sel == 1 ? "ANT2" : "AUTO"));
    p = buf_str(p, " | SYNC "); p = buf_u64(p, hsync_score);
    px_text(8, 8, hud, 0xffe8f7ff);

    /* Left top: 256-bin live RF Spectrum (x=12..524, y=32..148 -> 512x116) */
    px_fill(12, 32, 512, 116, 0xff050c12);
    for (u32 gy = 48; gy < 148; gy += 24) px_fill(12, gy, 512, 1, 0xff142636);
    px_fill(12 + 256, 32, 1, 116, 0xff244056); /* center freq marker */
    for (u32 i = 0; i < 256; i++) {
        u32 v = g_psd_db[i]; if (v > 100u) v = 100u;
        u32 pk = g_psd_peak[i]; if (pk > 100u) pk = 100u;
        u32 h  = (v * 110u) / 100u;
        u32 hp = (pk * 110u) / 100u;
        u32 x  = 12u + i * 2u;
        if (h > 0) px_fill(x, 146u - h, 2, h, 0xff2fd3c8);
        px_fill(x, 146u - hp, 2, 2, 0xffb6ff3b);
    }
    px_text(16, 35, "LIVE 15.36 MSPS RF SPECTRUM (ANT2/3)", 0xff7de3ff);

    /* Left bottom: 120-row scrolling RF Waterfall (x=12..524, y=156..276) */
    for (u32 r = 0; r < 120u; r++) {
        u32 src_r = (g_wf_row + 120u - 1u - r) % 120u;
        u32 *dst = &g_canvas.pixels[(156u + r) * CANVAS_W + 12u];
        for (u32 i = 0; i < 256u; i++) {
            u32 col = thermal_color(g_waterfall[src_r][i]);
            dst[i * 2u] = col;
            dst[i * 2u + 1u] = col;
        }
    }
    px_text(16, 159, "WATERFALL", 0xffe8f7ff);

    /* Bottom strip: Demodulated FM Baseband Scope (x=12..524, y=284..352) */
    px_fill(12, 284, 512, 68, 0xff050c12);
    px_fill(12, 318, 512, 1, 0xff142636);
    for (u32 i = 0; i < 512u; i++) {
        s32 y = 318 - ((s32)g_fm_scope[i] * 28) / 128;
        if (y < 286) y = 286;
        if (y > 350) y = 350;
        g_canvas.pixels[(u32)y * CANVAS_W + 12u + i] = 0xffb6ff3b;
    }
    px_text(16, 287, "FM VIDEO DISCRIMINATOR BASEBAND", 0xff7c93a3);

    /* Right column: 5.8 GHz Raceband R1-R8 Live Channel Scanner Bars (x=532..632, y=32..352) */
    px_fill(532, 32, 100, 320, 0xff0c1a26);
    px_text(538, 38, "RACEBAND R1-R8", 0xffb6ff3b);
    px_text(538, 344, "LIVE=TUNED CH", 0xff7c93a3); /* others: last scan */
    for (u32 c = 0; c < 8u; c++) {
        u32 y = 56u + c * 36u;
        char lbl[16], *lp = lbl;
        lp = buf_str(lp, "R"); lp = buf_u64(lp, c + 1u);
        lp = buf_str(lp, " "); lp = buf_u64(lp, BAND_FREQ[4][c]);
        u32 col_txt = (BAND_FREQ[4][c] == freq_mhz) ? 0xffb6ff3b : 0xffe8f7ff;
        px_text(538, y, lbl, col_txt);
        /* Signal bar */
        s32 db = g_scan_db[4][c];
        if (db == 0) db = -105;
        s32 norm = db + 110;
        if (norm < 2) norm = 2;
        if (norm > 80) norm = 80;
        u32 bw = (u32)((norm * 86) / 80);
        u32 bcol = g_scan_hit[4][c] ? 0xffb6ff3b : 0xff2fd3c8;
        px_fill(538, y + 12u, 86, 10, 0xff142838);
        px_fill(538, y + 12u, bw, 10, bcol);
    }

    write_canvas_fast(&g_canvas, sizeof(g_canvas));
}


/* ---- Canvas writer thread (CMD_FM_SIN_STREAM path) ----
 * Writing the 0.9 MB canvas file takes ~14 ms; at 60 fields/s that would
 * stall the USB reader and make the radio drop samples. The fms loop instead
 * snapshots the decoder into g_demod_snap and bumps g_wr_req; this thread
 * renders + writes it on another core. The reader only snapshots when the
 * writer is idle, so the canvas shows the newest field it can keep up with. */
static fm_cvbs_demod_t g_demod_snap;
static struct { u32 mode, freq, ch, ant, hs, seq; s32 db; const char *band; } g_wr_args;
static volatile u32 g_wr_req, g_wr_done;
static volatile u64 g_wr_us, g_wr_write_us, g_wr_n;   /* writer thread timing */
static int g_wr_started;
static u8 g_wr_stack[65536] __attribute__((aligned(16)));

static void canvas_writer_main(void)
{
    for (;;) {
        u32 r = g_wr_req;
        if (r != g_wr_done) {
            __atomic_thread_fence(__ATOMIC_ACQUIRE);
            u64 t0 = now_us();
            render_canvas_src(&g_demod_snap, g_wr_args.mode, g_wr_args.freq, g_wr_args.band,
                              g_wr_args.ch, g_wr_args.db, g_wr_args.ant, g_wr_args.hs,
                              g_wr_args.seq, 1);
            g_wr_us += now_us() - t0;
            g_wr_write_us += g_last_write_us;
            g_wr_n++;
            __atomic_thread_fence(__ATOMIC_RELEASE);
            g_wr_done = r;
        } else {
            sleep_ms(1);
        }
    }
}

/* clone(CLONE_VM|FS|FILES|SIGHAND|THREAD|SYSVSEM): the child starts on its
 * own stack and calls canvas_writer_main, never returning into this frame. */
static int spawn_thread(void (*fn)(void), u8 *stack_top);
static int start_canvas_writer(void)
{
    if (g_wr_started) return 0;
    if (spawn_thread(canvas_writer_main, g_wr_stack + sizeof(g_wr_stack)) != 0) return -1;
    g_wr_started = 1;
    return 0;
}

static int canvas_writer_idle(void) { return g_wr_req == g_wr_done; }

/* clone() a thread sharing everything; fn runs on stack_top and never returns. */
static int spawn_thread(void (*fn)(void), u8 *stack_top)
{
    register u64 x0 __asm__("x0") = 0x50f00u;
    register u64 x1 __asm__("x1") = (u64)stack_top;
    register u64 x2 __asm__("x2") = 0;
    register u64 x3 __asm__("x3") = 0;
    register u64 x4 __asm__("x4") = 0;
    register u64 x8 __asm__("x8") = 220;           /* SYS_clone */
    register u64 x9 __asm__("x9") = (u64)fn;
    __asm__ volatile("svc #0\n\t"
                     "cbnz x0, 1f\n\t"
                     "mov x29, #0\n\t"
                     "mov x30, #0\n\t"
                     "blr x9\n\t"
                     "mov x8, #93\n\t"
                     "svc #0\n"
                     "1:\n"
                     : "+r"(x0)
                     : "r"(x1), "r"(x2), "r"(x3), "r"(x4), "r"(x8), "r"(x9)
                     : "memory", "x30");
    return (s64)x0 < 0 ? -1 : 0;
}

/* ---- FMS decoder thread ----
 * The A53 decodes the 7.68 MS/s stream at ~1.7x real time, and the USB reads
 * take most of the rest of the wall clock, so doing both on one thread fell
 * behind and the radio dropped half the samples. The main thread now only
 * reads chunks into a slot queue; this thread decodes them and hands good
 * fields to the canvas writer. ctl bits: 1 = first chunk of a burst,
 * 2 = re-init the decoder, 4 = limiter (pseudo-angle) encoding. */
#define FMS_NSLOT 24u
static s8  g_fms_slot[FMS_NSLOT][FMS_CHUNK] __attribute__((aligned(64)));
static u32 g_fms_slot_len[FMS_NSLOT];
static u8  g_fms_slot_ctl[FMS_NSLOT];
static volatile u32 g_fms_qwr, g_fms_qrd;
static volatile u32 g_fms_fields, g_fms_good, g_fms_shown, g_fms_seq;
static volatile u64 g_fms_t_proc;
static struct { u32 freq, ch, ant; s32 db; const char *band; } g_fms_hud;
static int g_dec_started;
static int g_fms_save;          /* "fms-save": write the next burst to fms_live.bin */
static u8 g_dec_stack[262144] __attribute__((aligned(16)));

static void render_canvas(u32 mode, u32 freq_mhz, const char *band_lbl, u32 ch_num,
                          s32 sig_db, u32 ant_sel, u32 hsync_score, u32 seq, int use_cvbs);

/* A field just completed in g_demod (decoder thread): gate it on detected
 * H-syncs and hand it to the canvas writer if that is idle. */
static void fms_field_done(int fields, u32 h_at_field)
{
    u32 lines = g_demod.hsync_count - h_at_field;
    g_fms_fields += (u32)fields;
    /* NTSC field = 262 lines; one step may close two (rare). */
    if (lines < FMS_MIN_LINES * (u32)fields) return;
    g_fms_good++;
    u32 hs = lines / (u32)fields;
    if (g_wr_started) {
        if (!canvas_writer_idle()) return;     /* writer busy: newest field wins next time */
        const u64 *s8 = (const u64 *)&g_demod;
        u64 *d8 = (u64 *)&g_demod_snap;
        for (u32 i = 0; i < sizeof(g_demod) / 8u; i++) d8[i] = s8[i];
        g_wr_args.mode = 1u;
        g_wr_args.freq = g_fms_hud.freq;
        g_wr_args.band = g_fms_hud.band;
        g_wr_args.ch   = g_fms_hud.ch;
        g_wr_args.db   = g_fms_hud.db;
        g_wr_args.ant  = g_fms_hud.ant;
        g_wr_args.hs   = hs > 100u ? 100u : hs;
        g_wr_args.seq  = ++g_fms_seq;
        g_fms_shown++;
        __atomic_thread_fence(__ATOMIC_RELEASE);
        g_wr_req = g_wr_req + 1u;
    } else {
        g_fms_shown++;
        render_canvas(1u, g_fms_hud.freq, g_fms_hud.band, g_fms_hud.ch, g_fms_hud.db,
                      g_fms_hud.ant, hs > 100u ? 100u : hs, ++g_fms_seq, 1);
    }
}

static void fms_decode_slot(u32 k)
{
    static u32 h_at_field;
    u8 ctl = g_fms_slot_ctl[k];
    if (ctl & 2u) {
        fm_cvbs_init(&g_demod, FM_BB_RATE, 1);
        h_at_field = g_demod.hsync_count;
    } else if (ctl & 1u) {
        fm_cvbs_begin_burst(&g_demod);         /* time gap since last burst */
    }
    u64 t0 = now_us();
    const s8 *src = g_fms_slot[k];
    u32 left = g_fms_slot_len[k];
    while (left) {
        u32 used = 0;
        int fields = (ctl & 4u) ? fm_cvbs_step_pa8(&g_demod, src, left, &used)
                                : fm_cvbs_step_sin8(&g_demod, src, left, &used);
        if (used == 0u) used = left;              /* never spin */
        src += used;
        left -= used;
        if (fields > 0) fms_field_done(fields, h_at_field);
        if (fields > 0) h_at_field = g_demod.hsync_count;
    }
    g_fms_t_proc += now_us() - t0;
}

static void fms_decoder_main(void)
{
    for (;;) {
        u32 r = g_fms_qrd;
        if (r == g_fms_qwr) { sleep_ms(1); continue; }
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        fms_decode_slot(r % FMS_NSLOT);
        __atomic_thread_fence(__ATOMIC_RELEASE);
        g_fms_qrd = r + 1u;
    }
}

/* Before any other path touches g_demod, let the decoder finish its queue. */
static void fms_drain_decoder(void)
{
    for (int w = 0; w < 2000 && g_fms_qrd != g_fms_qwr; w++) sleep_ms(1);
}

/* Main-thread render: never draw while the writer is still using g_canvas. */
static void render_canvas(u32 mode, u32 freq_mhz, const char *band_lbl, u32 ch_num,
                          s32 sig_db, u32 ant_sel, u32 hsync_score, u32 seq, int use_cvbs)
{
    for (int w = 0; w < 100 && !canvas_writer_idle(); w++) sleep_ms(1);
    render_canvas_src(&g_demod, mode, freq_mhz, band_lbl, ch_num, sig_db, ant_sel,
                      hsync_score, seq, use_cvbs);
}

static void save_canvas_ppm(const char *path)
{
    s64 fd = sys_open(path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0) return;
    const char *hdr = "P6\n640 360\n255\n";
    sys_write((int)fd, hdr, slen(hdr));
    static u8 row_rgb[CANVAS_W * 3u];
    for (u32 y = 0; y < CANVAS_H; y++) {
        for (u32 x = 0; x < CANVAS_W; x++) {
            u32 p = g_canvas.pixels[y * CANVAS_W + x];
            row_rgb[x * 3u + 0u] = (u8)((p >> 16) & 0xffu);
            row_rgb[x * 3u + 1u] = (u8)((p >> 8)  & 0xffu);
            row_rgb[x * 3u + 2u] = (u8)(p & 0xffu);
        }
        sys_write((int)fd, row_rgb, sizeof(row_rgb));
    }
    sys_close((int)fd);
}

/* ---- Build 88-bit hex scan_mask matching analog_menu.c (11 bands x 8 channels) ---- */
static void update_scan_mask_hex(void)
{
    static const char H[] = "0123456789abcdef";
    /* analog_menu.c checks bit (b*8 + c) from LSB of the hex string (22 hex digits = 88 bits) */
    for (int nib = 21; nib >= 0; nib--) {
        u32 v = 0;
        for (int k = 0; k < 4; k++) {
            int bit = nib * 4 + k;
            int b = bit / 8;
            int c = bit % 8;
            if (b < 11 && c < 8 && g_scan_hit[b][c]) v |= (1u << k);
        }
        g_scan_mask_hex[21 - nib] = H[v & 0xfu];
    }
    g_scan_mask_hex[22] = 0;
}

/* ---- Write atomic /data/local/tmp/odji/analog.status ---- */
static int g_rx_dead;                /* RXDFE dump ring stopped producing (radio RX off) */

static void write_analog_status(int link, s32 signal_db, u32 frames, u32 uptime_s)
{
    char buf[512], *p = buf;
    s32 tc = read_soc_temp_c();
    p = buf_str(p, "link=");      p = buf_u64(p, (u64)(link ? 1 : 0)); p = buf_str(p, "\n");
    p = buf_str(p, "armed=0\n");
    p = buf_str(p, "signal_db="); p = buf_s64(p, signal_db);           p = buf_str(p, "\n");
    p = buf_str(p, "temp_c=");    p = buf_s64(p, tc);                  p = buf_str(p, "\n");
    p = buf_str(p, "frames=");    p = buf_u64(p, frames);              p = buf_str(p, "\n");
    p = buf_str(p, "uptime_s=");  p = buf_u64(p, uptime_s);            p = buf_str(p, "\n");
    p = buf_str(p, "die=Sparrow2-USB3-5G\n");
    p = buf_str(p, "air_model=Sparrow2-Internal-SDR\n");
    p = buf_str(p, "air_sw=s2-ap-hook-b4\n");
    p = buf_str(p, "air_hw=Sparrow2-RXDFE\n");
    p = buf_str(p, "scan_mask="); p = buf_str(p, g_scan_mask_hex);     p = buf_str(p, "\n");
    p = buf_str(p, g_rx_dead ? "rx_ring=dead\n" : "rx_ring=ok\n");
    write_file_atomic(PATH_ANALOG_TMP, PATH_ANALOG_ST, buf, (size_t)(p - buf));
}

/* ---- Unroll wrapped circular DMA snapshot in-place if needed ---- */
static void unroll_iq_buf_in(u8 *buf, u32 nbytes, u32 st_reg)
{
    if ((st_reg & 1u) == 0u || nbytes < 16u) return;
    u32 base_dst = 0x731d8000u;
    if (st_reg <= base_dst) return;
    u32 off = (st_reg - base_dst) & ~7u;
    if (off == 0u || off >= nbytes) return;
    /* Shift via spare half of g_demod_iq or chunked temp swap in stack? Rotate cleanly in 4 KiB blocks */
    static u8 rot_tmp[ANALOG_IQ_BYTES];
    u32 tail = nbytes - off;
    const u8 *src = buf;
    for (u32 i = 0; i < tail; i++) rot_tmp[i] = src[off + i];
    for (u32 i = 0; i < off; i++)  rot_tmp[tail + i] = src[i];
    for (u32 i = 0; i < nbytes; i++) buf[i] = rot_tmp[i];
}
static void unroll_iq_buf(u32 nbytes, u32 st_reg) { unroll_iq_buf_in(g_iq_buf, nbytes, st_reg); }

/* ---- Raw-ring geometry of a hook IQ dump (measured 2026-12-07) ----
 * The dump lands in a circular buffer at 0x731d8000. Raw bytes
 * 0x28000..0xa0000 of that buffer (0x73200000..0x73278000) never hold our
 * stream: something else in radio RAM owns them, in every capture, both
 * antenna masks, any write pointer. Decoding through them tore ~4 ms out of
 * every 16 ms field. g_cap_raw/g_cap_st describe the buffer handed to
 * process_iq_frame: raw (not unrolled) plus its status register, so the
 * decoder can walk it in time order and skip the foreign window. */
#define IQ_RING_BASE   0x731d8000u
#define IQ_JUNK_LO     0x00028000u
#define IQ_JUNK_HI     0x000a0000u
static int g_cap_raw;   /* 1: buffer is the raw ring dump, g_cap_st valid */
static u32 g_cap_st;    /* status register returned with the dump */
static int g_cap_dual;  /* 1: amask 0x0c, slot0 = ANT2, slot1 = ANT3 */
static u32 g_dec_slot;  /* diversity: int16 offset of the antenna decoding (0 or 2) */
static u32 g_div_switches;

/* Longest clean time-ordered run of the dump, in sample-times:
 * sample k of the run is raw sample (*start + k) % npairs. */
static u32 clean_run(u32 npairs, u32 *start)
{
    u32 st0 = 0u;
    if (g_cap_raw && (g_cap_st & 1u) && g_cap_st > IQ_RING_BASE) {
        u32 off = (g_cap_st - IQ_RING_BASE) >> 3;
        if (off < npairs) st0 = off;
    }
    if (!g_cap_raw || npairs <= (IQ_JUNK_LO >> 3)) { *start = st0; return npairs; }
    u32 jl = IQ_JUNK_LO >> 3;
    u32 jh = (IQ_JUNK_HI >> 3) < npairs ? (IQ_JUNK_HI >> 3) : npairs;
    u32 jlen = jh - jl;
    u32 cj = (jl + npairs - st0) % npairs; /* junk start in time order */
    if (cj + jlen <= npairs) {
        u32 a = cj, b = npairs - (cj + jlen);
        if (a >= b) { *start = st0; return a; }
        *start = (st0 + cj + jlen) % npairs; return b;
    }
    /* junk wraps across the end of the time order: one clean run */
    *start = (st0 + cj + jlen) % npairs;
    return npairs - jlen;
}

/* De-interleave one antenna of the clean run into g_demod_iq, DC removed. */
static void fill_demod_iq(const s16 *s, u32 npairs, u32 start, u32 n, u32 slot)
{
    s64 si = 0, sq = 0;
    for (u32 k = 0; k < n; k++) {
        u32 p = start + k; if (p >= npairs) p -= npairs;
        si += s[4u * p + slot]; sq += s[4u * p + slot + 1u];
    }
    s32 mi = (s32)(si / (s64)n), mq = (s32)(sq / (s64)n);
    for (u32 k = 0; k < n; k++) {
        u32 p = start + k; if (p >= npairs) p -= npairs;
        g_demod_iq[2u * k + 0u] = (s16)((s32)s[4u * p + slot] - mi);
        g_demod_iq[2u * k + 1u] = (s16)((s32)s[4u * p + slot + 1u] - mq);
    }
}

/* ---- Per-line antenna selection (RapidFire-style, but sample-synchronous) ----
 * Both antennas are sampled at the same instants, so each ~1-line chunk of the
 * output can come from whichever antenna is clean there with no switching
 * transient: ANT3 is rotated onto ANT2's carrier phase (one complex factor per
 * capture; measured steady to a few degrees) so the FM phase stays continuous
 * across a splice. Per chunk and antenna:
 *   ok    = a sync-tip-length run (40..130 samples) below the sync threshold
 *   clicks= FM threshold clicks (|dphi| > ~2 rad)
 * Choice: keep the current antenna unless the other has a sync pulse here and
 * it doesn't, or both are alike and the other has clearly fewer clicks.
 * Capture gate: an antenna with sync on < 1/4 of its chunks is carrying
 * something other than our video (front-end overload, off-channel energy:
 * measured 2-18% on such captures vs 41-97% for fading/clean ones) and is
 * never spliced in. Offline, alternating deep fades on both antennas went
 * from 100/116 to 141 H-syncs of 172 and 4-8x fewer clicks; real captures are
 * unchanged (the gate leaves the good antenna alone).
 * Returns 1 if a merged stream was written to g_demod_iq, 0 if the gate left
 * only one usable antenna (*best_slot says which: 0 or 2). */
#define LS_L 976u
#define LS_MAXL 260u
static s16 g_ls_b[249856 * 2];
static s8  g_ls_f[2][249856];
static u8  g_ls_ok[2][LS_MAXL];
static u16 g_ls_cl[2][LS_MAXL];
static u32 g_ls_lines_a, g_ls_lines_b, g_ls_merges;
static u32 g_hot_skips;
#define HOT_RMS 1000u  /* |IQ| rms above this = high AGC step (overload) */
#define LS_MERGE_ON 0  /* per-line splice leaves alternate dark rows on device (2026-12-08); failover only */
static int line_select(const s16 *s, u32 npairs, u32 start, u32 n, u32 *best_slot)
{
    u32 nl = (n + LS_L - 1u) / LS_L;
    if (nl > LS_MAXL) nl = LS_MAXL;
    /* ANT2 -> g_demod_iq, ANT3 -> g_ls_b, both DC-removed */
    fill_demod_iq(s, npairs, start, n, 2u);
    for (u32 k = 0; k < 2u * n; k++) g_ls_b[k] = g_demod_iq[k];
    fill_demod_iq(s, npairs, start, n, 0u);
    const s16 *ant[2] = { g_demod_iq, g_ls_b };
    s32 thr[2];
    for (u32 a = 0; a < 2u; a++) {
        const s16 *x = ant[a];
        u32 hist[256];
        for (u32 b = 0; b < 256u; b++) hist[b] = 0;
        s32 dl[8] = {0, 0, 0, 0, 0, 0, 0, 0}, acc = 0;
        for (u32 k = 0; k < n; k++) {
            s32 d = 0;
            if (k) d = fast_fm_discrim(x[2u * k - 2u], x[2u * k - 1u], x[2u * k], x[2u * k + 1u]);
            acc += d - dl[k & 7u]; dl[k & 7u] = d;
            s32 f = acc / 8;
            g_ls_f[a][k] = (s8)(f > 126 ? 126 : f < -126 ? -126 : f); /* 8-tap smoothed discriminator */
            hist[(u32)(f + 128) & 255u]++;
        }
        u32 cum = 0, p3 = 0, p50 = 0; int got3 = 0;
        for (u32 b = 0; b < 256u; b++) {
            cum += hist[b];
            if (!got3 && cum * 100u >= n * 3u) { p3 = b; got3 = 1; }
            if (cum * 2u >= n) { p50 = b; break; }
        }
        thr[a] = (s32)p3 - 128 + (((s32)p50 - (s32)p3) * 35) / 100;
    }
    u32 okc[2] = {0, 0};
    for (u32 a = 0; a < 2u; a++) {
        const s16 *x = ant[a];
        for (u32 li = 0; li < nl; li++) {
            u32 b0 = li * LS_L, e = b0 + LS_L < n ? b0 + LS_L : n;
            u32 s0 = b0 > 80u ? b0 - 80u : 0u;
            u32 run = 0, best = 0, cl = 0;
            for (u32 k = s0; k < e; k++) {
                if (g_ls_f[a][k] < thr[a]) { if (++run > best) best = run; } else run = 0;
                if (k >= b0 && k) {
                    s32 d = fast_fm_discrim(x[2u * k - 2u], x[2u * k - 1u], x[2u * k], x[2u * k + 1u]);
                    if (d > 82 || d < -82) cl++;
                }
            }
            g_ls_ok[a][li] = (u8)(best >= 40u && best <= 130u);
            g_ls_cl[a][li] = (u16)(cl > 65535u ? 65535u : cl);
            okc[a] += g_ls_ok[a][li];
        }
    }
    int elig[2] = { okc[0] * 4u >= nl, okc[1] * 4u >= nl };
    *best_slot = okc[1] > okc[0] ? 2u : 0u;
    if (!elig[0] || !elig[1]) return 0;
    /* ANT3 -> ANT2 carrier phase: g = sum(b * conj(a)), rotate b by conj(g)/|g| */
    s64 gr = 0, gi = 0;
    for (u32 k = 0; k < n; k++) {
        s32 ai = g_demod_iq[2u * k], aq = g_demod_iq[2u * k + 1u];
        s32 bi = g_ls_b[2u * k],     bq = g_ls_b[2u * k + 1u];
        gr += (s64)(bi * ai + bq * aq);
        gi += (s64)(bq * ai - bi * aq);
    }
    float fr = (float)gr, fi = (float)gi, m2 = fr * fr + fi * fi;
    if (m2 <= 0.0f) return 0;
    float m = m2 > 1.0f ? m2 : 1.0f; /* Newton sqrt */
    for (int it = 0; it < 40; it++) m = 0.5f * (m + m2 / m);
    s32 cq = (s32)(fr / m * 16384.0f), sq = (s32)(fi / m * 16384.0f);
    u32 cur = okc[1] > okc[0] ? 1u : 0u;
    u32 la = 0, lb = 0;
    for (u32 li = 0; li < nl; li++) {
        u32 o = cur ^ 1u;
        if (!g_ls_ok[cur][li] && g_ls_ok[o][li]) cur = o;
        else if (g_ls_ok[cur][li] == g_ls_ok[o][li] &&
                 (u32)g_ls_cl[o][li] + 2u < (u32)g_ls_cl[cur][li]) cur = o;
        u32 b0 = li * LS_L, e = b0 + LS_L < n ? b0 + LS_L : n;
        if (cur) {
            lb++;
            for (u32 k = b0; k < e; k++) {
                s32 bi = g_ls_b[2u * k], bq = g_ls_b[2u * k + 1u];
                g_demod_iq[2u * k]      = (s16)((bi * cq + bq * sq) >> 14);
                g_demod_iq[2u * k + 1u] = (s16)((bq * cq - bi * sq) >> 14);
            }
        } else {
            la++; /* ANT2 samples already in place */
        }
    }
    g_ls_lines_a = la; g_ls_lines_b = lb;
    return 1;
}

/* Decode one burst from g_demod_iq; on a sync failure roll the decoder back. */
static int decode_burst(u32 n)
{
    const u64 *src = (const u64 *)&g_demod;
    u64 *dst = (u64 *)&g_demod_save;
    for (u32 k = 0; k < sizeof(g_demod) / 8u; k++) dst[k] = src[k];
    u32 h_before = g_demod.hsync_count;
    fm_cvbs_begin_burst(&g_demod);
    fm_cvbs_process_i16(&g_demod, g_demod_iq, n);
    u32 h_gain = g_demod.hsync_count - h_before;
    u32 lines_expected = (u32)((float)n / g_demod.nom_line_samples);
    if (h_gain * 20u >= lines_expected * 17u) return 1;
    src = (const u64 *)&g_demod_save; dst = (u64 *)&g_demod;
    for (u32 k = 0; k < sizeof(g_demod) / 8u; k++) dst[k] = src[k];
    return 0;
}

/* ---- Process live I/Q buffer: FFT + Waterfall + FM Discriminator + FM-CVBS Video + RSSI ---- */
static s32 process_iq_frame(const u8 *raw, u32 nbytes, u32 ant_sel, int single_ant,
                            u32 *out_hsync, int *out_cvbs_ok)
{
    u32 npairs = nbytes / 8u;
    if (npairs < 512u) {
        if (out_hsync) *out_hsync = 0;
        if (out_cvbs_ok) *out_cvbs_ok = 0;
        return -110;
    }
    const s16 *s = (const s16 *)raw;

    /* Measure RMS & DC on first 4096 samples */
    u32 n_meas = npairs < 4096u ? npairs : 4096u;
    s64 si2 = 0, sq2 = 0, si3 = 0, sq3 = 0;
    for (u32 k = 0; k < n_meas; k++) {
        si2 += s[4u * k + 0u]; sq2 += s[4u * k + 1u];
        si3 += s[4u * k + 2u]; sq3 += s[4u * k + 3u];
    }
    s32 mi2 = (s32)(si2 / (s64)n_meas), mq2 = (s32)(sq2 / (s64)n_meas);
    s32 mi3 = (s32)(si3 / (s64)n_meas), mq3 = (s32)(sq3 / (s64)n_meas);
    u64 e2 = 0, e3 = 0;
    for (u32 k = 0; k < n_meas; k++) {
        s32 di2 = s[4u * k + 0u] - mi2, dq2 = s[4u * k + 1u] - mq2;
        s32 di3 = s[4u * k + 2u] - mi3, dq3 = s[4u * k + 3u] - mq3;
        e2 += (u64)(di2 * di2 + dq2 * dq2);
        e3 += (u64)(di3 * di3 + dq3 * dq3);
    }
    u32 rms2 = isqrt32((u32)((e2 * 100ULL) / n_meas)); /* x10 */
    u32 rms3 = isqrt32((u32)((e3 * 100ULL) / n_meas));
    u32 use_a3 = single_ant ? (u32)(g_cap_dual && g_dec_slot == 2u) : ((ant_sel == 2u) || (ant_sel == 0u && rms3 > rms2));
    u32 off = use_a3 ? 2u : 0u;
    s32 mi = use_a3 ? mi3 : mi2, mq = use_a3 ? mq3 : mq2;
    u32 rms_x10 = use_a3 ? rms3 : rms2;

    /* Run real-time FM-CVBS demodulator on the clean, time-ordered 15.36 MSPS run.
     * Two antennas (g_cap_dual): decode the antenna that worked last; if its
     * burst fails sync, retry the same instant from the other antenna and stick
     * with whichever locks. Offline on R1 captures this turned 1/172 and 12/172
     * H-sync bursts (front end overloaded on ANT2) into 167/172 and 168/172. */
    int cvbs_ok = 0;
    u32 rms_gate = rms_x10; /* dual: gate on the stronger antenna */
    if (g_cap_dual && rms3 > rms_gate) rms_gate = rms3;
    if (rms2 > rms_gate && g_cap_dual) rms_gate = rms2;
    if (single_ant && npairs <= 249856u && rms_gate >= 300u) { /* was 800 (rms 80 ~ -62 dBm): R8 TX arrives ~-66 dBm, so the demod never ran */
        if (!g_demod_inited) {
            /* Colour off: burst lock flips on and off between short captures
             * and paints rainbow streaks; B&W until colour lock is stable. */
            fm_cvbs_init(&g_demod, 15360000u, 0);
            g_demod.pending_rows = g_pending_rows;
            g_demod.pending_cap  = CVBS_OUT_H_MAX + 32;
            g_demod_inited = 1;
        }
        u32 start = 0;
        u32 n = clean_run(npairs, &start);
        u32 slot = g_cap_dual ? g_dec_slot : 0u;
        int merged = 0;
        /* Front-end overload gate. The stock L1C AGC flips each RX chain between
         * two gain steps ~17 dB apart. On the high step (|IQ| ~1850 of 2047) the
         * VTX decodes to noise (8-46/172 lines); on the low step (~250) it is
         * clean (146-167/172). Measured on R8, same VTX, same position. Until the
         * gain itself can be held, never decode an overloaded chain. */
        u32 hot[2] = {0u, 0u};
        if (n >= 4096u) {
            for (u32 h = 0; h < (g_cap_dual ? 2u : 1u); h++) {
                u32 sl = g_cap_dual ? h * 2u : slot;
                for (u32 seg = 0; seg < 8u; seg++) {
                    u64 e = 0;
                    u32 base = start + (n / 8u) * seg;
                    for (u32 k = 0; k < 256u; k++) {
                        u32 p = base + k; if (p >= npairs) p -= npairs;
                        s32 vi = s[4u * p + sl], vq = s[4u * p + sl + 1u];
                        e += (u64)(vi * vi + vq * vq);
                    }
                    if (e / 256u > (u64)HOT_RMS * HOT_RMS) { hot[h] = 1u; break; }
                }
            }
            if (g_cap_dual) {
                if (hot[0] && hot[1]) { n = 0; g_hot_skips++; }
                else if (hot[slot >> 1]) { slot ^= 2u; g_dec_slot = slot; g_div_switches++; }
            } else if (hot[0]) { n = 0; g_hot_skips++; }
        }
        if (LS_MERGE_ON && n >= 4096u && g_cap_dual && !hot[0] && !hot[1]) {
            /* Both antennas usable: per-line merge. Otherwise start from the
             * antenna the gate says carries the video. */
            u32 bs = slot;
            merged = line_select(s, npairs, start, n, &bs);
            if (merged) cvbs_ok = decode_burst(n);
            else if (bs != slot) { slot = bs; g_dec_slot = bs; g_div_switches++; }
            if (merged) g_ls_merges++;
        }
        if (n >= 4096u && !cvbs_ok) {
            fill_demod_iq(s, npairs, start, n, slot);
            cvbs_ok = decode_burst(n);
            if (!cvbs_ok && g_cap_dual && !hot[(slot ^ 2u) >> 1]) {
                u32 other = slot ^ 2u;
                fill_demod_iq(s, npairs, start, n, other);
                cvbs_ok = decode_burst(n);
                if (cvbs_ok) { g_dec_slot = other; g_div_switches++; }
            }
        }
    }
    if (out_cvbs_ok) *out_cvbs_ok = cvbs_ok;

    /* Averaged 256-point FFT across up to 16 non-overlapping blocks */
    u32 nblks = npairs / 256u;
    if (nblks > 16u) nblks = 16u;
    u64 psd_acc[256];
    mset(psd_acc, 0, sizeof(psd_acc));
    for (u32 b = 0; b < nblks; b++) {
        s32 re[256], im[256];
        for (u32 k = 0; k < 256u; k++) {
            u32 idx = b * 256u + k;
            /* Hann window: (1 - cos(2*pi*k/256))/2 */
            s32 w = (32768 - (s32)lut_cos(k)) >> 1; /* 0..32767 */
            re[k] = (((s32)s[4u * idx + off]     - mi) * w) >> 11;
            im[k] = (((s32)s[4u * idx + off + 1] - mq) * w) >> 11;
        }
        fft256(re, im);
        for (u32 k = 0; k < 256u; k++) {
            u32 sk = (k + 128u) & 255u; /* fftshift */
            psd_acc[sk] += (u64)((s64)re[k] * re[k] + (s64)im[k] * im[k]);
        }
    }
    for (u32 k = 0; k < 256u; k++) {
        u32 pavg = (u32)(psd_acc[k] / (nblks ? nblks : 1u));
        u32 mag  = isqrt32(pavg);
        u32 db   = (u32)approx_20log10(mag + 1u);
        if (db > 100u) db = 100u;
        g_psd_db[k] = db;
        if (db > g_psd_peak[k]) g_psd_peak[k] = db;
        else if (g_psd_peak[k] > 0) g_psd_peak[k]--;
        u32 wf = (db * 255u) / 85u;
        g_waterfall[g_wf_row][k] = (u8)(wf > 255u ? 255u : wf);
    }
    g_wf_row = (g_wf_row + 1u) % 120u;

    /* Fast FM discriminator over 2048 samples -> 512-pt decimated baseband scope + H-sync score */
    u32 n_fm = npairs < 2048u ? npairs : 2048u;
    s32 pi = s[off] - mi, pq = s[off + 1u] - mq;
    u32 sync_dips = 0;
    for (u32 k = 1u; k < n_fm; k++) {
        s32 ci = s[4u * k + off] - mi, cq = s[4u * k + off + 1u] - mq;
        s32 f  = fast_fm_discrim(pi, pq, ci, cq);
        pi = ci; pq = cq;
        if (f < -75) sync_dips++;
        if ((k & 3u) == 0u && (k >> 2) < 512u) g_fm_scope[k >> 2] = (s8)f;
    }
    if (out_hsync) {
        if (cvbs_ok) {
            u32 sc = g_demod.hsync_count > 100u ? 100u : g_demod.hsync_count;
            *out_hsync = sc;
        } else {
            u32 sc = (sync_dips * 100u) / 160u;
            *out_hsync = sc > 100u ? 100u : sc;
        }
    }

    g_last_rms_x10 = rms_x10;

    /* Calibrated dBm estimate: rms_x10=30 (rms=3.0 noise floor) -> ~-102 dBm, rms=1000 -> -52 dBm */
    s32 dbm = -112 + approx_20log10(rms_x10 + 1u) - 10;
    if (dbm < -115) dbm = -115;
    if (dbm > -20)  dbm = -20;
    return dbm;
}

/* ---- Live hardware 5.8 GHz channel scan (common=A,B,E,F,R,H | all=all 11 bands) ---- */
static u32 run_live_scan(int fd, int scan_all, u32 *out_best_b, u32 *out_best_c, s32 *out_best_db)
{
    struct odji_rsp rsp;
    u32 rb = 0;
    /* Set 10 MHz BW (bw=4, 15.36 MSPS) for optimal 8 MHz analog channel selectivity */
    s2_cmd(fd, CMD_SET_BW, 4u, 0, 0, 0, &rsp, &rb, 4u, 3000);

    mset(g_scan_rms, 0, sizeof(g_scan_rms));
    mset(g_scan_db,  0, sizeof(g_scan_db));
    mset(g_scan_hit, 0, sizeof(g_scan_hit));

    static char report[8192];
    char *rp = report;
    rp = buf_str(rp, "# ODJI Sparrow2 Live 5 GHz Hardware Channel Scan\n");
    rp = buf_str(rp, "# band ch freq_mhz nf_hex rms2 rms3 pk2 pk3 est_dbm hit\n");

    u32 scanned = 0;
    u32 rms_list[88];
    u32 best_rms = 0, best_b = 4, best_c = 4;
    s32 best_db = -110;

    for (u32 b = 0; b < 11u; b++) {
        if (!scan_all && b >= 5u && b != 9u) continue; /* common: A,B,E,F,R + H */
        for (u32 c = 0; c < 8u; c++) {
            u32 mhz = BAND_FREQ[b][c];
            u32 nf  = mhz_to_nf(mhz);
            if (nf == 0u) continue;
            u32 res[8] = {0};
            if (s2_cmd(fd, CMD_SCAN_CH, nf, 0x0003c000u, 0, 0, &rsp, res, sizeof(res), 4000) != 0)
                continue;
            u32 rms = res[4] > res[6] ? res[4] : res[6]; /* max(ANT2, ANT3) x100 */
            s32 dbm = -112 + approx_20log10((rms / 10u) + 1u) - 10;
            if (dbm < -115) dbm = -115;
            if (dbm > -20)  dbm = -20;
            g_scan_rms[b][c] = rms;
            g_scan_db[b][c]  = dbm;
            if (scanned < 88u) rms_list[scanned] = rms;
            scanned++;
            if (rms > best_rms) { best_rms = rms; best_b = b; best_c = c; best_db = dbm; }
        }
    }

    /* Simple bubble sort to find median noise floor RMS */
    for (u32 i = 0; i < scanned; i++) {
        for (u32 j = i + 1; j < scanned; j++) {
            if (rms_list[j] < rms_list[i]) {
                u32 t = rms_list[i]; rms_list[i] = rms_list[j]; rms_list[j] = t;
            }
        }
    }
    u32 med_rms = scanned ? rms_list[scanned / 2u] : 350u;
    u32 thresh  = med_rms * 2u + 400u; /* > +6 dB over median noise floor */

    u32 hits = 0;
    for (u32 b = 0; b < 11u; b++) {
        for (u32 c = 0; c < 8u; c++) {
            if (g_scan_rms[b][c] == 0u) continue;
            if (g_scan_rms[b][c] >= thresh) { g_scan_hit[b][c] = 1u; hits++; }
            u32 nf = mhz_to_nf(BAND_FREQ[b][c]);
            rp = buf_str(rp, BAND_NAMES[b]); rp = buf_str(rp, " ");
            rp = buf_u64(rp, c + 1u);        rp = buf_str(rp, " ");
            rp = buf_u64(rp, BAND_FREQ[b][c]); rp = buf_str(rp, " 0x");
            rp = buf_hex16(rp, nf);          rp = buf_str(rp, " ");
            rp = buf_u64(rp, g_scan_rms[b][c] / 100u); rp = buf_str(rp, ".");
            if ((g_scan_rms[b][c] % 100u) < 10u) rp = buf_str(rp, "0");
            rp = buf_u64(rp, g_scan_rms[b][c] % 100u); rp = buf_str(rp, " ");
            rp = buf_s64(rp, g_scan_db[b][c]); rp = buf_str(rp, " ");
            rp = buf_u64(rp, g_scan_hit[b][c]); rp = buf_str(rp, "\n");
        }
    }
    update_scan_mask_hex();
    write_file_atomic(ODJI_DIR "/scan-results.txt.tmp", PATH_SCAN_TXT, report, (size_t)(rp - report));

    if (out_best_b) *out_best_b = best_b;
    if (out_best_c) *out_best_c = best_c;
    if (out_best_db) *out_best_db = best_db;

    char summary[160], *sp = summary;
    sp = buf_str(sp, "SCAN DONE: ch="); sp = buf_u64(sp, scanned);
    sp = buf_str(sp, " hits="); sp = buf_u64(sp, hits);
    sp = buf_str(sp, " med_rms="); sp = buf_u64(sp, med_rms / 100u);
    sp = buf_str(sp, " best="); sp = buf_str(sp, BAND_NAMES[best_b]); sp = buf_u64(sp, best_c + 1u);
    sp = buf_str(sp, "("); sp = buf_u64(sp, BAND_FREQ[best_b][best_c]); sp = buf_str(sp, "MHz ");
    sp = buf_s64(sp, best_db); sp = buf_str(sp, "dBm) mask="); sp = buf_str(sp, g_scan_mask_hex);
    sp = buf_str(sp, "\n");
    out_str(summary);
    return scanned;
}

/* ---- Restore stock O4 digital scanning (<100 ms, no die reboot!) ---- */
static void restore_digital_mode(int fd)
{
    struct odji_rsp rsp;
    u32 rb = 0;
    s2_cmd(fd, CMD_RESTORE_DIGITAL, 0, 0, 0, 0, &rsp, &rb, 4u, 3000);
}

/* ---- Load persisted scan-results.txt so Raceband R1-R8 bars show immediately ---- */
static void load_saved_scan_results(void)
{
    static char buf[8192];
    s64 fd = sys_open(PATH_SCAN_TXT, O_RDONLY, 0);
    if (fd < 0) return;
    s64 n = sys_read((int)fd, buf, sizeof(buf) - 1);
    sys_close((int)fd);
    if (n <= 0) return;
    buf[n] = 0;
    char *line = buf;
    while (*line) {
        char *nl = line;
        while (*nl && *nl != '\n' && *nl != '\r') nl++;
        char saved = *nl; *nl = 0;
        if (line[0] && line[0] != '#') {
            int bi = -1;
            for (int b = 0; b < 11; b++) if (BAND_NAMES[b][0] == line[0]) { bi = b; break; }
            if (bi >= 0 && line[1] == ' ') {
                const char *p = line + 2;
                int ch = parse_dec(p);
                /* skip ch, freq, nf, rms -> parse est_dbm & hit */
                for (int f = 0; f < 4 && *p; f++) {
                    while (*p && *p != ' ') p++;
                    while (*p == ' ') p++;
                }
                s32 dbm = parse_dec(p);
                while (*p && *p != ' ') p++;
                while (*p == ' ') p++;
                int hit = parse_dec(p);
                if (ch >= 1 && ch <= 8) {
                    g_scan_db[bi][ch - 1] = dbm;
                    g_scan_hit[bi][ch - 1] = (u8)(hit ? 1 : 0);
                }
            }
        }
        if (!saved) break;
        line = nl + 1;
        while (*line == '\n' || *line == '\r') line++;
    }
    update_scan_mask_hex();
}

/* ---- Clean-window gain gate (safe, daemon-only) --------------------------
 * The stock radio cycles the RX gain step byte at 0x712161a4 (all 88 records
 * in lockstep) through 0x0a -> 0x2d -> 0xec every ~530 ms, ~180 ms per step.
 * Only 0x0a is clean; captures taken in the other two phases overload and are
 * dropped (hot_skips ~60-75%). So wait for the start of a 0x0a phase before
 * capturing instead of transferring garbage. A hard timeout keeps the loop
 * live if the read fails or the pattern changes. Toggle: analog.cmd
 * "gaingate on|off". No firmware write -- pure read + wait. */
#define GAIN_RF_RECORDS   0x712161a4u
#define GAIN_LOW_B3       0x0au
#define GAIN_WIN_USE_MS   130u   /* don't start a capture this late into a ~180 ms low phase */
#define GAIN_GATE_MAX_MS  700u
static int g_gain_gate = 0;      /* off by default; "gaingate on" enables */
static u64 g_low_since_us;
static u64 g_gate_wait_us, g_gate_n, g_gate_timeouts;
static void gain_gate_wait(int fd)
{
    if (!g_gain_gate) return;
    u64 t0 = now_us();
    for (;;) {
        u8 rec[4];
        struct odji_rsp r;
        if (s2_cmd(fd, CMD_READ_MEM, GAIN_RF_RECORDS, 4u, 0, 0, &r, rec, sizeof(rec), 200) != 0)
            break;                                   /* can't read: don't gate */
        u64 now = now_us();
        if (rec[3] == GAIN_LOW_B3) {
            if (!g_low_since_us) g_low_since_us = now;
            if (now - g_low_since_us < (u64)GAIN_WIN_USE_MS * 1000u) break; /* early in clean phase */
        } else {
            g_low_since_us = 0;
        }
        if (now - t0 > (u64)GAIN_GATE_MAX_MS * 1000u) { g_gate_timeouts++; break; }
        sleep_ms(2);
    }
    g_gate_wait_us += now_us() - t0;
    g_gate_n++;
}

/* ---- Main entry point ---- */
static s64 analog_cmd_end(void)
{
    s64 fd = sys_open(PATH_ANALOG_CMD, O_RDONLY, 0);
    if (fd < 0) return -1;
    s64 end = sys_lseek((int)fd, 0, SEEK_END);
    sys_close((int)fd);
    return end;
}

static u32 baseband_rms_x10(const s8 *bb, u32 count)
{
    u32 n = count < 4096u ? count : 4096u;
    u64 e = 0;
    for (u32 k = 0; k < n; k++) {
        s32 v = bb[k];
        e += (u64)(v * v);
    }
    return isqrt32((u32)((e * 100ULL) / n));
}

/* After host reads stop and the hook's busy writer has had time to exit,
 * discard any bytes still queued on EP_IN. */
static int flush_stream_input(int fd)
{
    u64 deadline = now_us() + 1000000ULL;
    do {
        s64 n = bulk_xfer(fd, EP_IN, g_iq_buf, 65536u, 100u);
        if (n < 0) return n == -ETIMEDOUT ? 0 : -1;
    } while (now_us() < deadline);
    return -1;
}

static int start_fm_stream(int fd, u32 amask, struct odji_rsp *rsp)
{
    struct odji_req req = { ODJI_MAGIC, CMD_FM_DEMOD_STREAM, FM_STREAM_BYTES, amask, 4u, 2u };
    if (bulk_xfer(fd, EP_OUT, &req, sizeof(req), 2000) != (s64)sizeof(req)) return -1;
    if (bulk_read_exact(fd, (u8 *)rsp, sizeof(*rsp), 5000) != 0) return -1;
    if (rsp->magic != ODJI_MAGIC || rsp->cmd != CMD_FM_DEMOD_STREAM ||
        rsp->len == 0u || rsp->len > FM_STREAM_BYTES) return -1;
    return 0;
}

/* Reliable per-channel signal probe for auto-lock: tune, let the RX settle,
 * run a short continuous-stream burst and read the hook's block energy E.
 * The hardware CMD_SCAN_CH path mis-ranks channels (it reported an empty
 * channel stronger than the live carrier); this measures E exactly as the
 * video path does, so it agrees with what you actually see. Returns E (0 on
 * error). Caller must have drained the decoder: g_fms_slot[0] is scratch. */
static u32 probe_channel_e(int fd, u32 nf, u32 amask)
{
    struct odji_rsp rsp;
    u32 tres[2] = {0};
    if (s2_cmd(fd, CMD_TUNE_5G, nf, 0, 0, 0, &rsp, tres, sizeof(tres), 3000) != 0) return 0;
    sleep_ms(25);                                   /* settle on the new carrier */
    u32 total = 4u * FMS_CHUNK;                     /* ~32 ms of samples */
    struct odji_req req = { ODJI_MAGIC, CMD_FM_SIN_STREAM, total, amask, g_fms_bw,
                            g_fms_flags | (g_fms_keep ? 4u : 0u) };
    if (bulk_xfer(fd, EP_OUT, &req, sizeof(req), 2000) != (s64)sizeof(req)) return 0;
    if (bulk_read_exact(fd, (u8 *)&rsp, sizeof(rsp), 5000) != 0 ||
        rsp.magic != ODJI_MAGIC || rsp.cmd != CMD_FM_SIN_STREAM ||
        rsp.len == 0u || rsp.len > total) return 0;
    u32 received = 0;
    while (received < rsp.len) {
        u32 chunk = rsp.len - received;
        if (chunk > FMS_CHUNK) chunk = FMS_CHUNK;
        if (bulk_read_exact(fd, (u8 *)g_fms_slot[0], chunk, 3000) != 0) return 0;
        received += chunk;
    }
    u32 fst[11];
    if (s2_cmd(fd, CMD_FM_SIN_STATS, 0, 0, 0, 0, &rsp, (u8 *)fst, sizeof(fst), 2000) != 0 ||
        rsp.len != sizeof(fst)) return 0;
    return fst[6];
}

/* Crash reporter: on SIGSEGV/SIGBUS/SIGILL print the faulting pc, lr, sp and
 * address to stderr (sdr-daemon.log) so a field crash can be mapped back
 * with llvm-objdump, then die with the default action. */
static void crash_handler(int sig, void *info, void *uc_)
{
    const u8 *uc = (const u8 *)uc_;
    const u64 *mc = (const u64 *)(uc + 176);       /* struct sigcontext */
    char m[200], *mp = m;
    mp = buf_str(mp, "CRASH sig=");   mp = buf_u64(mp, (u64)sig);
    mp = buf_str(mp, " pc=0x");       mp = buf_hex64(mp, mc[33]);
    mp = buf_str(mp, " lr=0x");       mp = buf_hex64(mp, mc[31]);
    mp = buf_str(mp, " sp=0x");       mp = buf_hex64(mp, mc[32]);
    mp = buf_str(mp, " addr=0x");     mp = buf_hex64(mp, *(const u64 *)((const u8 *)info + 16));
    mp = buf_str(mp, "\n");
    err_str(m);
    sc6(SYS_exit_group, 139, 0, 0, 0, 0, 0);
}

static void install_crash_handler(void)
{
    struct { u64 handler, flags, restorer, mask; } sa;
    sa.handler = (u64)crash_handler;
    sa.flags = 0x4u | 0x80000000u;                 /* SA_SIGINFO | SA_RESETHAND */
    sa.restorer = 0;
    sa.mask = 0;
    static const int sigs[3] = { 11, 7, 4 };
    for (int k = 0; k < 3; k++)
        sc6(134, (u64)sigs[k], (u64)&sa, 0, 8, 0, 0);   /* rt_sigaction */
}

int c_main(int argc, char **argv)
{
    install_crash_handler();
    sys_mkdir(ODJI_DIR, 0777);
    load_saved_scan_results();

    int mode_scan_once = 0;
    int scan_all = 0;
    int mode_analog_test = 0;
    u32 test_freq = 5806u;
    u32 test_frames = 8u;
    const char *ppm_out = NULL;

    for (int i = 1; i < argc; i++) {
        if (streq(argv[i], "--scan-once")) {
            mode_scan_once = 1;
            if (i + 1 < argc && streq(argv[i + 1], "all")) { scan_all = 1; i++; }
            else if (i + 1 < argc && streq(argv[i + 1], "common")) { scan_all = 0; i++; }
        } else if (streq(argv[i], "--no-fms")) {
            g_no_fms = 1;
        } else if (streq(argv[i], "--fms-file-thr") && i + 1 < argc) {
            /* Same through the decoder thread + slot queue (no canvas writer). */
            s64 ffd = sys_open(argv[i + 1], O_RDONLY, 0);
            if (ffd < 0) { err_str("fms-file: open failed\n"); return 1; }
            if (i + 2 < argc && streq(argv[i + 2], "wr")) start_canvas_writer();
            if (spawn_thread(fms_decoder_main, g_dec_stack + sizeof(g_dec_stack)) != 0) return 1;
            g_dec_started = 1;
            g_fms_hud.band = "T";
            u8 ctl = 1u | 2u | 4u;
            u64 t0 = now_us();
            for (;;) {
                while (g_fms_qwr - g_fms_qrd >= FMS_NSLOT) sleep_ms(1);
                u32 k = g_fms_qwr % FMS_NSLOT;
                s64 n = sys_read((int)ffd, g_fms_slot[k], FMS_CHUNK);
                if (n <= 0) break;
                g_fms_slot_len[k] = (u32)n;
                g_fms_slot_ctl[k] = ctl;
                ctl = 4u;
                __atomic_thread_fence(__ATOMIC_RELEASE);
                g_fms_qwr = g_fms_qwr + 1u;
            }
            fms_drain_decoder();
            char m[192], *mp = m;
            mp = buf_str(mp, "fms-file-thr: fields=");  mp = buf_u64(mp, g_fms_fields);
            mp = buf_str(mp, " good=");    mp = buf_u64(mp, g_fms_good);
            mp = buf_str(mp, " hsync=");   mp = buf_u64(mp, g_demod.hsync_count);
            mp = buf_str(mp, " ms=");      mp = buf_u64(mp, (now_us() - t0) / 1000u);
            mp = buf_str(mp, "\n");
            out_str(m);
            return 0;
        } else if (streq(argv[i], "--fms-file") && i + 1 < argc) {
            /* Offline check on the device: decode a CMD_FM_SIN_STREAM capture
             * (limiter encoding unless a third arg "sin") and print counts. */
            s64 ffd = sys_open(argv[i + 1], O_RDONLY, 0);
            if (ffd < 0) { err_str("fms-file: open failed\n"); return 1; }
            int pa = !(i + 2 < argc && streq(argv[i + 2], "sin"));
            fm_cvbs_init(&g_demod, FM_BB_RATE, 1);
            u32 total = 0, fields = 0, h0 = g_demod.hsync_count, good = 0;
            u64 t0 = now_us();
            for (;;) {
                s64 n = sys_read((int)ffd, g_fms_slot[0], FMS_CHUNK);
                if (n <= 0) break;
                int f = pa ? fm_cvbs_process_pa8(&g_demod, g_fms_slot[0], (u32)n)
                           : fm_cvbs_process_sin8(&g_demod, g_fms_slot[0], (u32)n);
                total += (u32)n;
                if (f > 0) {
                    u32 lines = g_demod.hsync_count - h0;
                    h0 = g_demod.hsync_count;
                    fields += (u32)f;
                    if (lines >= FMS_MIN_LINES * (u32)f) good += (u32)f;
                }
            }
            char m[192], *mp = m;
            mp = buf_str(mp, "fms-file: bytes="); mp = buf_u64(mp, total);
            mp = buf_str(mp, " fields=");  mp = buf_u64(mp, fields);
            mp = buf_str(mp, " good=");    mp = buf_u64(mp, good);
            mp = buf_str(mp, " hsync=");   mp = buf_u64(mp, g_demod.hsync_count);
            mp = buf_str(mp, " vsync=");   mp = buf_u64(mp, g_demod.vsync_count);
            mp = buf_str(mp, " ms=");      mp = buf_u64(mp, (now_us() - t0) / 1000u);
            mp = buf_str(mp, "\n");
            out_str(m);
            return 0;
        } else if (streq(argv[i], "--analog") && i + 1 < argc) {
            mode_analog_test = 1;
            test_freq = (u32)parse_dec(argv[++i]);
        } else if (streq(argv[i], "--frames") && i + 1 < argc) {
            test_frames = (u32)parse_dec(argv[++i]);
        } else if (streq(argv[i], "--ppm") && i + 1 < argc) {
            ppm_out = argv[++i];
        } else if (streq(argv[i], "--help") || streq(argv[i], "-h")) {
            out_str("Usage: s2_sdr_daemon [--daemon | --scan-once [common|all] | --analog <MHz> [--frames N] [--ppm file]]\n");
            return 0;
        }
    }

    int fd = open_sparrow2_bulk10();
    if (fd < 0) {
        err_str("ERROR: Sparrow2 2ca3:1020 usb0bulk10 not available (run s2_ap_bringup.py first)\n");
        return 1;
    }

    struct odji_rsp rsp;
    u32 pinfo[8] = {0};
    /* A previous daemon killed mid-burst leaves stream bytes queued on EP_IN;
     * drain them so the ping reads its own reply. */
    (void)flush_stream_input(fd);
    if (s2_cmd(fd, CMD_PING, 0, 0, 0, 0, &rsp, pinfo, sizeof(pinfo), 3000) != 0) {
        err_str("ERROR: Sparrow2 AP hook ping failed\n");
        close_sparrow2_bulk10(fd);
        return 1;
    }

    /* Default analog path: the continuous discriminator stream when the
     * loaded hook has it (older hooks answer 0xdead0001 to CMD_FM_SIN_STATS),
     * else the Phase 0 I/Q capture path. "set-demod arm" switches back. */
    {
        u32 st[11];
        if (!g_no_fms &&
            s2_cmd(fd, CMD_FM_SIN_STATS, 0, 0, 0, 0, &rsp, st, sizeof(st), 2000) == 0 &&
            rsp.status == 0u && rsp.len == sizeof(st)) {
            g_radio_demod = 1;
            g_stream_mode = 2;
            g_fms_flags = 2u;
            g_demod_inited = 0;
            out_str("fms: hook has CMD_FM_SIN_STREAM, using continuous stream\n");
        }
    }

    u64 t_start = now_us();

    /* Mode 1: One-shot live 5 GHz hardware channel scan + canvas snapshot */
    if (mode_scan_once) {
        u32 bb = 4, bc = 4; s32 bdb = -100;
        run_live_scan(fd, scan_all, &bb, &bc, &bdb);
        /* Tune to best channel and capture 1 live spectrum frame */
        u32 nf = mhz_to_nf(BAND_FREQ[bb][bc]);
        u32 tres[2] = {0};
        s2_cmd(fd, CMD_TUNE_5G, nf, 0, 0, 0, &rsp, tres, sizeof(tres), 3000);
        u32 hsync = 0;
        int cvbs_ok = 0;
        if (s2_cmd(fd, CMD_IQ_CAPTURE, 0x00103100u, 0x0003c000u, 0x0cu, 0xffffu,
                   &rsp, g_iq_buf, sizeof(g_iq_buf), 4000) == 0) {
            bdb = process_iq_frame(g_iq_buf, rsp.len, 0u, 0, &hsync, &cvbs_ok);
        }
        render_canvas(1u, BAND_FREQ[bb][bc], BAND_NAMES[bb], bc + 1u, bdb, 0u, hsync, 1u, cvbs_ok);
        if (ppm_out) save_canvas_ppm(ppm_out);
        write_analog_status(bdb > -80 ? 1 : 0, bdb, 1u, (u32)((now_us() - t_start) / 1000000ULL));
        close_sparrow2_bulk10(fd);
        return 0;
    }

    /* Mode 2: Live analog RX test on a chosen frequency for N frames + optional PPM */
    if (mode_analog_test) {
        u32 nf = mhz_to_nf(test_freq);
        if (!nf) { err_str("ERROR: freq out of calibrated 5 GHz range\n"); close_sparrow2_bulk10(fd); return 2; }
        u32 rb = 0, tres[2] = {0};
        s2_cmd(fd, CMD_SET_BW, 4u, 0, 0, 0, &rsp, &rb, 4u, 3000);
        s2_cmd(fd, CMD_TUNE_5G, nf, 0, 0, 0, &rsp, tres, sizeof(tres), 3000);
        s32 dbm = -105; u32 hsync = 0; int cvbs_ok = 0;
        for (u32 f = 1u; f <= test_frames; f++) {
            s32 f_dbm = -110;
            for (int tries = 0; tries < 3; tries++) {
                if (s2_cmd(fd, CMD_IQ_CAPTURE, 0x00103100u, ANALOG_IQ_BYTES, 0x04u, 0xffffu,
                           &rsp, g_iq_buf, sizeof(g_iq_buf), 4000) == 0) {
                    g_cap_raw = 1; g_cap_st = rsp.status; g_cap_dual = 0;
                    f_dbm = process_iq_frame(g_iq_buf, rsp.len, 0u, 1, &hsync, &cvbs_ok);
                    g_cap_raw = 0;
                    if (f_dbm > -75) break;
                }
                sleep_ms(35);
            }
            if (f_dbm > dbm || f == 1u) dbm = f_dbm;
            render_canvas(1u, test_freq, "A", 4u, dbm, 1u, hsync, f, cvbs_ok);
        }
        if (ppm_out) save_canvas_ppm(ppm_out);
        write_analog_status(dbm > -80 ? 1 : 0, dbm, test_frames, (u32)((now_us() - t_start) / 1000000ULL));
        char msg[160], *mp = msg;
        mp = buf_str(mp, "ANALOG RX OK freq="); mp = buf_u64(mp, test_freq);
        mp = buf_str(mp, "MHz nf=0x"); mp = buf_hex16(mp, nf);
        mp = buf_str(mp, " frames="); mp = buf_u64(mp, test_frames);
        mp = buf_str(mp, " sig="); mp = buf_s64(mp, dbm);
        mp = buf_str(mp, "dBm hsync="); mp = buf_u64(mp, g_demod.hsync_count);
        mp = buf_str(mp, " vsync="); mp = buf_u64(mp, g_demod.vsync_count);
        mp = buf_str(mp, " cvbs="); mp = buf_u64(mp, (u64)cvbs_ok);
        mp = buf_str(mp, "\n");
        out_str(msg);
        close_sparrow2_bulk10(fd);
        return 0;
    }

    /* Mode 3: Full continuous background daemon bridging menu.cmd + analog.cmd <-> Sparrow2 */
    out_str("s2_sdr_daemon online (Sparrow2 USB3 5GHz SDR <-> ODJI analog-menu)\n");
    int cur_mode = 0;      /* 0=digital, 1=analog */
    int gain_hold_on = 0; (void)gain_hold_on;  /* retired; gate replaces it */
    u32 cur_freq = 5806u;
    u32 cur_band = 4u;
    u32 cur_ch   = 5u;
    u32 cur_ant  = 0u;            /* 0 = auto (ANT3, mask 0x08), 1 = ANT2 (0x04), 2 = ANT3 (0x08).
                                    * ANT2 loses ~1/3 of the time to a 480 ms stock-CP cycle;
                                    * ANT3 is clean (2.5% bad) and ~2.6x the energy on the bench. */
    s32 cur_dbm  = -105;
    u32 frames   = 0u;
    u32 hsync    = 0u;
    s64 cmd_pos = analog_cmd_end();
    int stream_aborted = 0;

    /* Initialize cmd_pos to current end of analog.cmd so stale commands aren't replayed */
    if (cmd_pos < 0) cmd_pos = 0;
    write_analog_status(0, cur_dbm, 0u, 0u);

    for (;;) {
        if (fd < 0) {
            fd = open_sparrow2_bulk10();
            if (fd < 0 || (stream_aborted && flush_stream_input(fd) != 0)) {
                close_sparrow2_bulk10(fd);
                fd = -1;
                sleep_ms(stream_aborted ? 1000u : 250u);
                continue;
            }
            stream_aborted = 0;
        }

        /* 1. Check /data/local/tmp/odji/menu.cmd (from native "ODJI" sidebar entry via mod_menu_inject) */
        {
            char mbuf[64];
            s64 mfd = sys_open(PATH_MENU_CMD, O_RDONLY, 0);
            if (mfd >= 0) {
                s64 mn = sys_read((int)mfd, mbuf, sizeof(mbuf) - 1);
                sys_close((int)mfd);
                sys_unlink(PATH_MENU_CMD);
                if (mn > 0) {
                    mbuf[mn] = 0;
                    if (starts_with(mbuf, "analog") || starts_with(mbuf, "open")) {
                        s64 tfd = sys_open(PATH_ANALOG_ON, O_WRONLY | O_CREAT | O_TRUNC, 0666);
                        if (tfd >= 0) sys_close((int)tfd);
                    } else if (starts_with(mbuf, "close")) {
                        sys_unlink(PATH_ANALOG_ON);
                    } else if (starts_with(mbuf, "status")) {
                        write_analog_status(cur_mode && cur_dbm > -80, cur_dbm, frames,
                                            (u32)((now_us() - t_start) / 1000000ULL));
                    }
                }
            }
        }

        /* 2. Check /data/local/tmp/odji/analog.cmd for new lines */
        {
            static char cbuf[16384];
            s64 cfd = sys_open(PATH_ANALOG_CMD, O_RDONLY, 0);
            if (cfd >= 0) {
                s64 end = sys_lseek((int)cfd, 0, SEEK_END);
                if (end >= 0 && end < cmd_pos) cmd_pos = 0; /* truncated */
                s64 cn = end > cmd_pos && sys_lseek((int)cfd, cmd_pos, SEEK_SET) == cmd_pos
                       ? sys_read((int)cfd, cbuf, sizeof(cbuf) - 1) : 0;
                sys_close((int)cfd);
                if (cn == (s64)sizeof(cbuf) - 1 && cmd_pos + cn < end) {
                    s64 last = cn;
                    while (last > 0 && cbuf[last - 1] != '\n' && cbuf[last - 1] != '\r') last--;
                    if (last > 0) cn = last;
                }
                if (cn > 0) {
                    cbuf[cn] = 0;
                    char *line = cbuf;
                    while (*line) {
                        char *nl = line;
                        while (*nl && *nl != '\n' && *nl != '\r') nl++;
                        char saved = *nl;
                        *nl = 0;
                        if (starts_with(line, "set-mode analog")) {
                            /* Parse "set-mode analog band X ch N freq FFFF" */
                            const char *fp = line;
                            while (*fp && !starts_with(fp, "freq ")) fp++;
                            if (starts_with(fp, "freq ")) cur_freq = (u32)parse_dec(fp + 5);
                            const char *bp = line;
                            while (*bp && !starts_with(bp, "band ")) bp++;
                            if (starts_with(bp, "band ")) {
                                for (u32 bi = 0; bi < 11u; bi++)
                                    if (BAND_NAMES[bi][0] == bp[5]) cur_band = bi;
                            }
                            const char *cp = line;
                            while (*cp && !starts_with(cp, "ch ")) cp++;
                            if (starts_with(cp, "ch ")) cur_ch = (u32)parse_dec(cp + 3);

                            u32 nf = mhz_to_nf(cur_freq);
                            if (nf) {
                                u32 rb = 0, tres[2] = {0};
                                s2_cmd(fd, CMD_SET_BW, 4u, 0, 0, 0, &rsp, &rb, 4u, 3000);
                                s2_cmd(fd, CMD_TUNE_5G, nf, 0, 0, 0, &rsp, tres, sizeof(tres), 3000);
                                cur_mode = 1;
                                mset(g_psd_peak, 0, sizeof(g_psd_peak));
                                /* NOTE: the CMD_GAIN_TABLE_HOLD path is disabled --
                                 * writing the L1C gain table from the hook crashes
                                 * USB and does not hold gain (tested 2026-12-08).
                                 * The clean-window gate ("gaingate on") is the safe
                                 * replacement. */
                            }
                        } else if (starts_with(line, "set-mode digital")) {
                            cur_mode = 0;
                            g_demod_inited = 0;
                            restore_digital_mode(fd);
                            render_canvas(0u, cur_freq, BAND_NAMES[cur_band], cur_ch, -110, cur_ant, 0u, ++frames, 0);
                        } else if (starts_with(line, "search ")) {
                            int do_all = starts_with(line + 7, "all");
                            u32 bb = cur_band, bc = cur_ch > 0 ? cur_ch - 1u : 0u;
                            run_live_scan(fd, do_all, &bb, &bc, &cur_dbm);
                            cur_band = bb; cur_ch = bc + 1u; cur_freq = BAND_FREQ[bb][bc];
                            u32 nf = mhz_to_nf(cur_freq);
                            if (nf) {
                                u32 tres[2] = {0};
                                s2_cmd(fd, CMD_TUNE_5G, nf, 0, 0, 0, &rsp, tres, sizeof(tres), 3000);
                            }
                            render_canvas(cur_mode ? 1u : 2u, cur_freq, BAND_NAMES[cur_band], cur_ch,
                                          cur_dbm, cur_ant, hsync, ++frames, 0);
                        } else if (starts_with(line, "lock")) {
                            /* Auto-lock: probe every candidate channel with the
                             * reliable E metric and tune to the strongest, if it
                             * is above the noise floor. "lock all" = all 11 bands,
                             * "lock" = common A,B,E,F,R,H. */
                            int do_all = starts_with(line + 4, " all");
                            fms_drain_decoder();
                            u32 amask = (cur_ant == 1u) ? 0x04u : 0x08u;
                            u32 best_e = 0, best_b = cur_band,
                                best_c = cur_ch > 0 ? cur_ch - 1u : 0u;
                            for (u32 b = 0; b < 11u; b++) {
                                if (!do_all && b >= 5u && b != 9u) continue;
                                for (u32 c = 0; c < 8u; c++) {
                                    u32 nf = mhz_to_nf(BAND_FREQ[b][c]);
                                    if (!nf) continue;
                                    u32 e = probe_channel_e(fd, nf, amask);
                                    if (e > best_e) { best_e = e; best_b = b; best_c = c; }
                                }
                            }
                            s32 best_dbm = -120 + approx_20log10(isqrt32(best_e) + 1u);
                            char lm[96], *lp = lm;
                            if (best_e > 0u && best_dbm > -82) {
                                cur_band = best_b; cur_ch = best_c + 1u;
                                cur_freq = BAND_FREQ[best_b][best_c];
                                u32 nf = mhz_to_nf(cur_freq);
                                if (nf) {
                                    u32 tres[2] = {0};
                                    s2_cmd(fd, CMD_TUNE_5G, nf, 0, 0, 0, &rsp, tres, sizeof(tres), 3000);
                                }
                                g_demod_inited = 0;
                                cur_dbm = best_dbm;
                                lp = buf_str(lp, "lock: ");
                                lp = buf_str(lp, BAND_NAMES[best_b]); lp = buf_u64(lp, cur_ch);
                                lp = buf_str(lp, " "); lp = buf_u64(lp, cur_freq);
                                lp = buf_str(lp, "MHz dbm="); lp = buf_s64(lp, best_dbm);
                                lp = buf_str(lp, "\n");
                            } else {
                                lp = buf_str(lp, "lock: no carrier found\n");
                            }
                            out_str(lm);
                        } else if (starts_with(line, "set-antenna ")) {
                            cur_ant = (u32)parse_dec(line + 12);
                        } else if (starts_with(line, "capmode ")) {
                            /* "capmode clean" = Phase 0 arm + clean-window reads,
                             * "capmode full" = one CMD_IQ_CAPTURE of the whole ring */
                            g_p0_enabled = starts_with(line + 8, "clean") ? 1 : 0;
                            g_p0_fail = 0;
                            out_str(g_p0_enabled ? "capmode clean\n" : "capmode full\n");
                        } else if (starts_with(line, "gaingate ")) {
                            g_gain_gate = starts_with(line + 9, "on") ? 1 : 0;
                            g_low_since_us = 0;
                            g_gate_wait_us = g_gate_n = g_gate_timeouts = 0;
                            out_str(g_gain_gate ? "gaingate on\n" : "gaingate off\n");
                        } else if (starts_with(line, "quit")) {
                            /* Clean exit: no transfer is left in flight, so the
                             * hook's USB link survives a daemon restart. */
                            if (g_async_pending) {
                                struct odji_rsp drop;
                                (void)iq_async_finish(fd, &drop, 0, 0, 3000);
                            }
                            out_str("quit\n");
                            sc6(SYS_exit_group, 0, 0, 0, 0, 0, 0);
                        } else if (starts_with(line, "poke ")) {
                            /* "poke ADDR VAL" (hex), 32-bit. Daemon-side limit to
                             * L1C DTCM RX state (0x712xxxxx); the hook's own guard
                             * additionally refuses every TX register. */
                            const char *ap = line + 5;
                            u32 paddr = parse_hex(ap) & ~3u;
                            while (*ap && *ap != ' ') ap++;
                            while (*ap == ' ') ap++;
                            u32 pval = parse_hex(ap);
                            if (paddr >= 0x71200000u && paddr < 0x71300000u) {
                                u32 rb = 0;
                                s2_cmd(fd, CMD_W32, paddr, pval, 0, 0, &rsp, &rb, 4u, 3000);
                            }
                        } else if (starts_with(line, "peek ")) {
                            /* Read-only: "peek ADDR LEN" (hex). The hook's read
                             * allow-list (s2_addr_guard.h) refuses anything outside
                             * MMIO / L1C DTCM / SHARERAM. Writes peek.bin. */
                            const char *ap = line + 5;
                            u32 paddr = parse_hex(ap);
                            while (*ap && *ap != ' ') ap++;
                            while (*ap == ' ') ap++;
                            u32 plen = parse_hex(ap);
                            if (plen == 0u || plen > ANALOG_IQ_BYTES) plen = 0x100u;
                            if (s2_cmd(fd, CMD_READ_MEM, paddr, plen, 0, 0,
                                       &rsp, g_iq_buf, sizeof(g_iq_buf), 3000) == 0 &&
                                rsp.status == 0u)
                                write_file_atomic(ODJI_DIR "/peek.tmp", ODJI_DIR "/peek.bin",
                                                  g_iq_buf, rsp.len);
                        } else if (starts_with(line, "fms-bw ")) {
                            u32 bw = parse_hex(line + 7);
                            g_fms_bw = (bw <= 6u) ? bw : 0u;
                        } else if (starts_with(line, "fms-trace")) {
                            /* RF state changes seen during the last fms burst
                             * (hook cmd 22): {out offset, RF cur nf word, link ctx
                             * +0x10 word, block E} per change -> fms_trace.bin. */
                            if (s2_cmd(fd, 22u, 0, 0, 0, 0, &rsp, g_iq_buf, 4096u, 3000) == 0 &&
                                rsp.status == 0u)
                                write_file_atomic(ODJI_DIR "/fms_trace.tmp", ODJI_DIR "/fms_trace.bin",
                                                  g_iq_buf, rsp.len);
                        } else if (starts_with(line, "fms-save")) {
                            {
                                u32 nb = parse_hex(line + 8);
                                g_fms_save = (nb >= 1u && nb <= 16u) ? (int)nb : 8;
                            }
                        } else if (starts_with(line, "fms-keep ")) {
                            g_fms_keep = starts_with(line + 9, "on");
                            out_str(g_fms_keep ? "fms-keep on\n" : "fms-keep off\n");
                        } else if (starts_with(line, "set-demod fms-sin")) {
                            g_radio_demod = 1;
                            g_stream_mode = 2;
                            g_demod_inited = 0;
                            g_fms_flags = 0u;          /* energy-normalised sin(dphi) */
                        } else if (starts_with(line, "set-demod fms")) {
                            g_radio_demod = 1;
                            g_stream_mode = 2;
                            g_demod_inited = 0;
                            g_fms_flags = 2u;          /* limiter (pseudo-angle) */
                        } else if (starts_with(line, "set-demod stream")) {
                            g_radio_demod = 1;
                            g_stream_mode = 1;
                        } else if (starts_with(line, "set-demod radio")) {
                            if (!g_radio_demod || g_stream_mode) g_demod_inited = 0;
                            g_radio_demod = 1;
                            g_stream_mode = 0;
                        } else if (starts_with(line, "set-demod arm")) {
                            if (g_radio_demod) g_demod_inited = 0;
                            g_radio_demod = 0;
                            g_stream_mode = 0;
                        } else if (starts_with(line, "capture")) {
                            /* Same window + antenna as the live analog loop, so a saved
                             * capture can be replayed through the decoder offline. */
                            if (s2_cmd(fd, CMD_IQ_CAPTURE, 0x00103100u, ANALOG_IQ_BYTES,
                                       (cur_ant == 1u) ? 0x04u : 0x08u, 0xffffu,
                                       &rsp, g_iq_buf, sizeof(g_iq_buf), 5000) == 0) {
                                unroll_iq_buf(rsp.len, rsp.status);
                                char cpath[96], *cp = cpath;
                                cp = buf_str(cp, ODJI_DIR "/capture_");
                                cp = buf_u64(cp, cur_freq);
                                cp = buf_str(cp, "MHz.iq");
                                write_file_atomic(ODJI_DIR "/capture.tmp", cpath, g_iq_buf, rsp.len);
                            }
                        }
                        if (!saved) break;
                        line = nl + 1;
                        while (*line == '\n' || *line == '\r') line++;
                    }
                    cmd_pos += cn;
                    if (cmd_pos < end) continue;
                }
            }
        }

        /* 3. Analog receive and FM-CVBS decode */
        if (!(cur_mode == 1 && g_radio_demod && g_stream_mode == 2) && g_fms_qrd != g_fms_qwr) {
            fms_drain_decoder();
            g_demod_inited = 0;
        }
        if (cur_mode == 1 && g_radio_demod && g_stream_mode == 2) {
            /* Continuous on-radio discriminator (CMD_FM_SIN_STREAM): the M7
             * reads the RXDFE ring with LDM bursts and sends 127*sin(dphi) per
             * output sample at 7.68 MS/s, so the decoder sees gap-free video
             * instead of 16 ms snapshots. Bounded bursts (FMS_BURST bytes) are
             * read to the end -- never abandoned -- so commands are handled
             * between bursts and the pipe never needs a flush. Fields are shown
             * only when most of their lines had H-sync, which drops the
             * fields smeared by the stock link search's hot gain steps. */
            u32 amask = (cur_ant == 1u) ? 0x04u : 0x08u;
            static u32 fms_bursts, fms_fail, fms_qfull;
            static u64 fms_t_rd, fms_t_all;
            u64 fms_t0 = now_us();
            if (!g_wr_started && start_canvas_writer() != 0)
                err_str("fms: canvas writer thread failed, rendering inline\n");
            if (!g_dec_started) {
                if (spawn_thread(fms_decoder_main, g_dec_stack + sizeof(g_dec_stack)) == 0)
                    g_dec_started = 1;
                else
                    err_str("fms: decoder thread failed, decoding inline\n");
            }
            g_fms_hud.freq = cur_freq; g_fms_hud.ch = cur_ch; g_fms_hud.ant = cur_ant;
            g_fms_hud.db = cur_dbm;    g_fms_hud.band = BAND_NAMES[cur_band];
            struct odji_req req = { ODJI_MAGIC, CMD_FM_SIN_STREAM, FMS_BURST, amask, g_fms_bw,
                                    g_fms_flags | (g_fms_keep ? 4u : 0u) };
            int ok = bulk_xfer(fd, EP_OUT, &req, sizeof(req), 2000) == (s64)sizeof(req) &&
                     bulk_read_exact(fd, (u8 *)&rsp, sizeof(rsp), 5000) == 0 &&
                     rsp.magic == ODJI_MAGIC && rsp.cmd == CMD_FM_SIN_STREAM &&
                     rsp.len != 0u && rsp.len <= FMS_BURST;
            u32 received = 0;
            static s64 save_fd = -1;
            static u32 save_f0;
            if (ok && g_fms_save && save_fd < 0)
                save_fd = sys_open(ODJI_DIR "/fms_live.bin", O_WRONLY | O_CREAT | O_TRUNC, 0644);
            if (save_fd >= 0) save_f0 = g_fms_fields;
            if (ok) {
                /* Re-init unless the decoder was last set up by this path: the
                 * I/Q paths leave it at 15.36 MS/s, which halves the field rate. */
                if (g_demod.sample_rate_hz != FM_BB_RATE) g_demod_inited = 0;
                u8 ctl = (u8)(1u | (g_demod_inited ? 0u : 2u) | ((g_fms_flags & 2u) ? 4u : 0u));
                g_demod_inited = 1;
                fms_bursts++;
                while (received < rsp.len) {
                    u32 chunk = rsp.len - received;
                    if (chunk > FMS_CHUNK) chunk = FMS_CHUNK;
                    if (g_fms_qwr - g_fms_qrd >= FMS_NSLOT) {
                        fms_qfull++;                 /* decoder behind: wait for a slot */
                        while (g_fms_qwr - g_fms_qrd >= FMS_NSLOT) sleep_ms(1);
                    }
                    u32 k = g_fms_qwr % FMS_NSLOT;
                    u64 tr0 = now_us();
                    if (bulk_read_exact(fd, (u8 *)g_fms_slot[k], chunk, 3000) != 0) {
                        err_str("fms: payload read failed\n");
                        break;
                    }
                    fms_t_rd += now_us() - tr0;
                    if (save_fd >= 0) sys_write((int)save_fd, g_fms_slot[k], chunk);
                    received += chunk;
                    g_fms_slot_len[k] = chunk;
                    g_fms_slot_ctl[k] = ctl;
                    ctl &= (u8)~3u;
                    if (g_dec_started) {
                        __atomic_thread_fence(__ATOMIC_RELEASE);
                        g_fms_qwr = g_fms_qwr + 1u;
                    } else {
                        fms_decode_slot(k);
                    }
                }
            }
            if (save_fd >= 0) {
                fms_drain_decoder();
                char sm[64], *sp = sm;
                sp = buf_str(sp, "fms-save: burst fields="); sp = buf_u64(sp, g_fms_fields - save_f0);
                sp = buf_str(sp, "\n");
                out_str(sm);
                if (--g_fms_save <= 0) {
                    g_fms_save = 0; sys_close((int)save_fd); save_fd = -1;
                    /* RF state trace of that (last) burst, for lining windows up */
                    struct odji_rsp trs;
                    if (ok && received == rsp.len && s2_cmd(fd, 22u, 0, 0, 0, 0, &trs, g_iq_buf, 4096u, 3000) == 0 &&
                        trs.status == 0u)
                        write_file_atomic(ODJI_DIR "/fms_trace.tmp", ODJI_DIR "/fms_trace.bin",
                                          g_iq_buf, trs.len);
                }
            }
            fms_t_all += now_us() - fms_t0;
            frames = g_fms_shown;
            u32 fst[11];
            int have_st = 0;
            int burst_ok = ok && received == rsp.len;
            if (burst_ok &&
                s2_cmd(fd, CMD_FM_SIN_STATS, 0, 0, 0, 0, &rsp, (u8 *)fst, sizeof(fst), 2000) == 0 &&
                rsp.len == sizeof(fst))
                have_st = 1;
            /* The radio's RX can stop (seen after ~20 min on the bench: the
             * dump ring write pointer stops, the hook pads the burst with gap
             * markers). Flag it for the UI and back off; a hook bring-up is
             * what restores it. */
            static u32 fms_dead_run;
            if (have_st) {
                /* Live signal level from the hook's per-block energy E (power).
                 * dbm = -120 + 20*log10(rms); measured -59 on an active R8
                 * carrier vs -114..-120 on an empty channel. EMA-smoothed so
                 * the HUD number doesn't jitter. */
                s32 dbmE = -120 + approx_20log10(isqrt32(fst[6]) + 1u);
                if (dbmE < -120) dbmE = -120;
                cur_dbm = (cur_dbm * 3 + dbmE) / 4;
                if (fst[3] == 0u) {
                    if (++fms_dead_run == 2u) {
                        err_str("fms: RX ring stopped (hook produced no samples); needs radio bring-up\n");
                        g_rx_dead = 1;
                        write_analog_status(0, cur_dbm, frames,
                                            (u32)((now_us() - t_start) / 1000000ULL));
                    }
                    if (fms_dead_run >= 2u) sleep_ms(1000);
                } else {
                    if (g_rx_dead) err_str("fms: RX ring running again\n");
                    fms_dead_run = 0;
                    g_rx_dead = 0;
                }
            }
            /* No carrier: the H-sync gate rejects pure noise, so no new field
             * is shown and the canvas would otherwise freeze on the last good
             * frame. When the level is at the floor and nothing new has been
             * shown since the previous burst, force a dimmed "NO SIGNAL" frame
             * (render_canvas_src draws the banner for sig_db <= -82). */
            {
                static u32 nosig_last_shown;
                if (have_st && !g_rx_dead && cur_dbm <= -82 &&
                    g_fms_shown == nosig_last_shown) {
                    g_fms_hud.db = cur_dbm;
                    render_canvas(1u, cur_freq, BAND_NAMES[cur_band], cur_ch, cur_dbm,
                                  cur_ant, 0u, ++g_fms_seq, 1);
                }
                nosig_last_shown = g_fms_shown;
            }
            if (!burst_ok) {
                fms_fail++;
                err_str("fms: burst failed, reopening\n");
                g_demod_inited = 0;
                close_sparrow2_bulk10(fd);
                fd = -1;
                stream_aborted = 1;          /* flush EP_IN on reopen */
            } else if ((fms_bursts & 3u) == 0u) {
                char msg[320], *p = msg;
                p = buf_str(p, "fms: bursts="); p = buf_u64(p, fms_bursts);
                p = buf_str(p, " fields=");     p = buf_u64(p, g_fms_fields);
                p = buf_str(p, " good=");       p = buf_u64(p, g_fms_good);
                p = buf_str(p, " shown=");      p = buf_u64(p, g_fms_shown);
                p = buf_str(p, " fail=");       p = buf_u64(p, fms_fail);
                p = buf_str(p, " qfull=");      p = buf_u64(p, fms_qfull);
                if (g_wr_n) {
                    p = buf_str(p, " wr_ms="); p = buf_u64(p, g_wr_us / g_wr_n / 1000u);
                    p = buf_str(p, "/");       p = buf_u64(p, g_wr_write_us / g_wr_n / 1000u);
                }
                p = buf_str(p, " ms rd/proc/all="); p = buf_u64(p, fms_t_rd / 1000u);
                p = buf_str(p, "/");            p = buf_u64(p, g_fms_t_proc / 1000u);
                p = buf_str(p, "/");            p = buf_u64(p, fms_t_all / 1000u);
                if (have_st) {
                    p = buf_str(p, " laps=");  p = buf_u64(p, fst[0]);
                    p = buf_str(p, " drops="); p = buf_u64(p, fst[1]);
                    p = buf_str(p, " gaps=");  p = buf_u64(p, fst[2]);
                    p = buf_str(p, " txw=");   p = buf_u64(p, fst[5]);
                    {
                        u32 e = fst[6];
                        p = buf_str(p, " E=");     p = buf_u64(p, e);
                        p = buf_str(p, " dbm=");   p = buf_s64(p, cur_dbm);
                    }
                }
                p = buf_str(p, "\n");
                out_str(msg);
                write_analog_status(g_fms_shown > 0u, cur_dbm, frames,
                                    (u32)((now_us() - t_start) / 1000000ULL));
            }
        } else if (cur_mode == 1 && g_radio_demod && g_stream_mode) {
            u32 amask = (cur_ant == 1u) ? 0x04u : 0x08u;
            u32 received = 0;
            stream_aborted = 1;
            if (start_fm_stream(fd, amask, &rsp) == 0) {
                static u32 video_frames;
                u64 last_report = now_us();
                fm_cvbs_init(&g_demod, FM_BB_RATE, 1);
                while (received < rsp.len) {
                    u32 chunk = rsp.len - received;
                    if (chunk > sizeof(g_iq_buf)) chunk = sizeof(g_iq_buf);
                    if (bulk_read_exact(fd, g_iq_buf, chunk, 3000) != 0) {
                        err_str("fm stream: payload read failed\n");
                        break;
                    }
                    received += chunk;

                    const s8 *bb = (const s8 *)g_iq_buf;
                    u32 before = g_demod.hsync_count;
                    int fields = fm_cvbs_process_bb8(&g_demod, bb, chunk);
                    hsync = g_demod.hsync_count - before;
                    g_last_rms_x10 = baseband_rms_x10(bb, chunk);
                    int cvbs_ok = g_last_rms_x10 >= 5u && hsync >= 20u &&
                                  (fields > 0 || g_demod.hsync_locked);
                    if (cvbs_ok) {
                        video_frames++;
                        render_canvas(1u, cur_freq, BAND_NAMES[cur_band], cur_ch,
                                      cur_dbm, cur_ant, hsync > 100u ? 100u : hsync, ++frames, 1);
                    }
                    u64 now = now_us();
                    if (now - last_report >= 1000000ULL) {
                        char msg[96], *p = msg;
                        p = buf_str(p, "fm stream: vid="); p = buf_u64(p, video_frames);
                        p = buf_str(p, " bb_rms_x10=");    p = buf_u64(p, g_last_rms_x10);
                        p = buf_str(p, "\n");
                        out_str(msg);
                        write_analog_status(cvbs_ok, cur_dbm, frames, (u32)((now - t_start) / 1000000ULL));
                        last_report = now;
                    }

                    /* Run pending commands through the main parser after
                     * EP_IN has been flushed and the interface reopened. */
                    s64 end = analog_cmd_end();
                    if (end >= 0 && end != cmd_pos) break;
                }
                stream_aborted = received != rsp.len;
            } else {
                err_str("fm stream: command or response header failed\n");
            }
            g_demod_inited = 0;
            close_sparrow2_bulk10(fd);
            fd = -1;
            if (stream_aborted) sleep_ms(1000);
        } else if (cur_mode == 1 && g_radio_demod) {
            /* On-radio FM demod path: M7 does FM discriminator, sends int8 baseband */
            u32 amask = (cur_ant == 1u) ? 0x04u : (cur_ant == 1u) ? 0x04u : 0x08u;
            if (s2_cmd(fd, CMD_FM_DEMOD, 0x000f0000u, amask, 2u, 0u,
                       &rsp, g_iq_buf, sizeof(g_iq_buf), 3000) == 0 && rsp.len > 0) {
                if (!g_demod_inited) {
                    fm_cvbs_init(&g_demod, FM_BB_RATE, 1);
                    g_demod_inited = 1;
                }
                u32 h_before = g_demod.hsync_count;
                fm_cvbs_process_bb8(&g_demod, (const s8 *)g_iq_buf, rsp.len);
                u32 h_gain = g_demod.hsync_count - h_before;
                int cvbs_ok = (h_gain >= 20u || (g_demod.hsync_locked && g_demod.hsync_count >= 50u));
                hsync = h_gain;

                /* Baseband RMS for AGC feedback (int8 samples) */
                g_last_rms_x10 = baseband_rms_x10((const s8 *)g_iq_buf, rsp.len);

                if (g_last_rms_x10 >= 5u && cvbs_ok) {
                    frames++;
                    render_canvas(1u, cur_freq, BAND_NAMES[cur_band], cur_ch, cur_dbm, cur_ant, hsync, frames, cvbs_ok);
                    if ((frames & 3u) == 0u) {
                        write_analog_status(1, cur_dbm, frames,
                                            (u32)((now_us() - t_start) / 1000000ULL));
                    }
                }
            } else {
                close_sparrow2_bulk10(fd);
                sleep_ms(250);
                fd = open_sparrow2_bulk10();
            }
        } else if (cur_mode == 1) {
            /* Auto (0): both antennas in one dump at no extra bytes -- single-antenna
             * dumps carry an all-zero second slot, dual fills it with ANT3. */
            /* Dual capture (0x0c) at bw=4 packs ANT2/ANT3 with DMA zero-order hold,
             * so each slot is not a clean 15.36 MSPS stream: on device it decodes
             * with alternate dark rows. Auto = ANT2 single until that is unpacked. */
            u32 amask = (cur_ant == 1u) ? 0x04u : 0x08u;
            /* Wait for the clean gain phase before spending a capture (no-op
             * unless "gaingate on"). */
            gain_gate_wait(fd);
            /* Per-stage timing (logged every 32 frames) to find the fps limit. */
            static u64 t_cap, t_proc, t_rend, t_n, t_fail, t_fail_us;
            u64 t0 = now_us();
            int cap_ok = 0;
            if (g_async_disabled) {
                /* Phase 0: arm + read only the clean windows; the full capture
                 * stays as the fallback (hook refusal, repeated USB errors,
                 * "capmode full", or -DPHASE0_CLEAN_READ=0). */
                int rc = -2;
                if (g_p0_enabled) {
                    rc = iq_capture_clean_timed(fd, amask, &rsp, g_iq_buf, sizeof(g_iq_buf));
                    if (rc == 0) g_p0_fail = 0;
                    else if (rc == -2 || ++g_p0_fail >= 3u) {
                        g_p0_enabled = 0;
                        out_str(rc == -2 ? "phase0: hook refused arm/read, using full capture\n"
                                         : "phase0: 3 USB errors in a row, using full capture\n");
                    }
                }
                if (rc == -2)
                    rc = iq_capture_timed(fd, ANALOG_IQ_BYTES, amask, &rsp, g_iq_buf, sizeof(g_iq_buf));
                cap_ok = rc == 0;
            } else {
                if (!g_async_pending) (void)iq_async_start(fd, amask, ANALOG_IQ_BYTES);
                if (g_async_pending)
                    cap_ok = iq_async_finish(fd, &rsp, g_iq_buf, sizeof(g_iq_buf), 3000) == 0;
            }
            if (cap_ok) {
                int cvbs_ok = 0;
                u8 *done = g_iq_buf;
                /* Queue the next capture now so it transfers while we decode */
                if (!g_async_disabled)
                    (void)iq_async_start(fd, amask, ANALOG_IQ_BYTES);
                u64 t1 = now_us();
                /* Raw ring: process_iq_frame walks it in time order, skipping
                 * the foreign window (see IQ_JUNK_LO). No unroll needed. */
                g_cap_raw = 1; g_cap_st = rsp.status; g_cap_dual = (amask == 0x0cu);
                cur_dbm = process_iq_frame(done, rsp.len, cur_ant, 1, &hsync, &cvbs_ok);
                g_cap_raw = 0;
                u64 t2 = now_us();
                t_cap += t1 - t0; t_proc += t2 - t1;
                /* Live bar for the tuned channel; the other bars keep their last
                 * scan value (one tuner: only the tuned channel can be live). */
                if (cur_band < 11u && cur_ch >= 1u && cur_ch <= 8u) {
                    g_scan_db[cur_band][cur_ch - 1u]  = cur_dbm;
                    g_scan_hit[cur_band][cur_ch - 1u] = (cur_dbm > -75) ? 1u : 0u;
                }
                /* Anti-flash: while video locked within the last 1 s, a capture
                 * that fails sync keeps the last video frame on screen instead
                 * of swapping to the spectrum dashboard. */
                static u64 last_cvbs_us;
                if (cvbs_ok) last_cvbs_us = t2;
                int hold_video = !cvbs_ok && last_cvbs_us && (t2 - last_cvbs_us) < 5000000ULL;
                /* No video and the 5 s hold expired (VTX off / out of range):
                 * keep rendering (spectrum dashboard) so the screen never freezes
                 * on the last video frame. */
                if (!hold_video) {
                    frames++;
                    render_canvas(1u, cur_freq, BAND_NAMES[cur_band], cur_ch, cur_dbm, cur_ant, hsync, frames, cvbs_ok);
                    t_rend += now_us() - t2;
                    if ((frames & 3u) == 0u) {
                        write_analog_status(cur_dbm > -80 ? 1 : 0, cur_dbm, frames,
                                            (u32)((now_us() - t_start) / 1000000ULL));
                    }
                }
                if (++t_n == 32u) {
                    char tb[320], *tp = tb;
                    tp = buf_str(tp, "t_ms="); tp = buf_u64(tp, (now_us() - t_start) / 1000u); tp = buf_str(tp, " timing avg us: capture=");  tp = buf_u64(tp, t_cap / t_n);
                    tp = buf_str(tp, " process=");                tp = buf_u64(tp, t_proc / t_n);
                    tp = buf_str(tp, " render=");                 tp = buf_u64(tp, t_rend / t_n);
                    tp = buf_str(tp, " len=");                    tp = buf_u64(tp, rsp.len);
                    tp = buf_str(tp, " fails=");                  tp = buf_u64(tp, t_fail);
                    tp = buf_str(tp, " fail_ms=");                tp = buf_u64(tp, t_fail_us / 1000u);
                    tp = buf_str(tp, " frames=");                 tp = buf_u64(tp, frames);
                    tp = buf_str(tp, " dbm=");                    tp = buf_s64(tp, cur_dbm);
                    tp = buf_str(tp, " cvbs_hsync=");             tp = buf_u64(tp, hsync);
                    tp = buf_str(tp, " ant=");                    tp = buf_u64(tp, g_cap_dual ? (g_dec_slot ? 3u : 2u) : 0u);
                    tp = buf_str(tp, " div_sw=");                 tp = buf_u64(tp, g_div_switches);
                    tp = buf_str(tp, " merges=");                 tp = buf_u64(tp, g_ls_merges);
                    tp = buf_str(tp, " hot_skips=");              tp = buf_u64(tp, g_hot_skips);
                    tp = buf_str(tp, " lastA/B=");                tp = buf_u64(tp, g_ls_lines_a); tp = buf_str(tp, "/"); tp = buf_u64(tp, g_ls_lines_b);
                    t_fail = t_fail_us = 0;
                    tp = buf_str(tp, "\n"); *tp = 0;
                    out_str(tb);
                    if (g_tq_n) {
                        tp = tb;
                        tp = buf_str(tp, "  usb avg us: req="); tp = buf_u64(tp, g_tq_req / g_tq_n);
                        tp = buf_str(tp, " hdr_wait=");  tp = buf_u64(tp, g_tq_hdr / g_tq_n);
                        tp = buf_str(tp, " payload=");   tp = buf_u64(tp, g_tq_pay / g_tq_n);
                        tp = buf_str(tp, " reads/cap="); tp = buf_u64(tp, g_tq_reads / g_tq_n);
                        tp = buf_str(tp, " zero/cap=");  tp = buf_u64(tp, g_tq_zero / g_tq_n);
                        tp = buf_str(tp, " maxrd=");     tp = buf_u64(tp, g_tq_maxrd);
                        tp = buf_str(tp, " slowest_rd_us="); tp = buf_u64(tp, g_tq_slow_us);
                        tp = buf_str(tp, " hist=");
                        for (u32 hi = 0; hi < 6u; hi++) { tp = buf_u64(tp, g_tq_hist[hi] / (u32)g_tq_n); tp = buf_str(tp, hi < 5u ? "," : ""); g_tq_hist[hi] = 0; }
                        /* Phase 0 A/B: bytes moved, extra command round trips, picture rows */
                        tp = buf_str(tp, " p0=");        tp = buf_u64(tp, (u64)g_p0_enabled);
                        tp = buf_str(tp, " rd_bytes=");  tp = buf_u64(tp, g_tq_bytes / g_tq_n);
                        tp = buf_str(tp, " xcmd=");      tp = buf_u64(tp, g_tq_xcmd / g_tq_n);
                        tp = buf_str(tp, " vid=");       tp = buf_u64(tp, g_st_vframes);
                        tp = buf_str(tp, " rows_ok=");   tp = buf_u64(tp, g_st_vframes ? g_st_rows_ok / g_st_vframes : 0u);
                        tp = buf_str(tp, " dark_x10=");  tp = buf_u64(tp, g_st_vframes ? (g_st_rows_dark * 10u) / g_st_vframes : 0u);
                        tp = buf_str(tp, " st=0x");      tp = buf_hex16(tp, g_tq_st >> 16); tp = buf_hex16(tp, g_tq_st & 0xffffu);
                        tp = buf_str(tp, " wr_off=");    tp = buf_u64(tp, g_tq_wmax ? g_tq_wmin : 0u); tp = buf_str(tp, ".."); tp = buf_u64(tp, g_tq_wmax);
                        tp = buf_str(tp, " nowrap=");    tp = buf_u64(tp, g_tq_nowrap);
                        if (g_gain_gate) {
                            tp = buf_str(tp, " gate_us="); tp = buf_u64(tp, g_gate_n ? g_gate_wait_us / g_gate_n : 0u);
                            tp = buf_str(tp, " gate_to="); tp = buf_u64(tp, g_gate_timeouts);
                        }
                        if (gain_hold_on) {
                            /* status: active, ready, live step label of record 0 */
                            u32 hs[4] = {0};
                            if (s2_cmd(fd, CMD_GAIN_TABLE_HOLD, 2u, 0u, 0u, 0u,
                                       &rsp, hs, sizeof(hs), 1000) == 0) {
                                tp = buf_str(tp, " ghold="); tp = buf_u64(tp, hs[0]);
                                tp = buf_str(tp, "/");       tp = buf_u64(tp, hs[1]);
                                tp = buf_str(tp, " gstep=0x"); tp = buf_hex16(tp, hs[2] & 0xffffu);
                            } else {
                                tp = buf_str(tp, " ghold=err");
                            }
                        }
                        tp = buf_str(tp, "\n");
                        *tp = 0;
                        out_str(tb);
                        g_tq_req = g_tq_hdr = g_tq_pay = g_tq_reads = g_tq_zero = g_tq_maxrd = g_tq_slow_us = g_tq_n = 0;
                        g_tq_bytes = g_tq_xcmd = 0;
                        g_tq_wmin = 0xffffffffu; g_tq_wmax = 0; g_tq_nowrap = 0;
                        g_st_vframes = g_st_rows_ok = g_st_rows_dark = 0;
                    }
                    t_cap = t_proc = t_rend = t_n = 0;
                }
            } else {
                /* Reopen USB handle cleanly if Sparrow2 re-enumerated */
                t_fail++;
                t_fail_us += now_us() - t0;
                close_sparrow2_bulk10(fd);
                sleep_ms(250);
                fd = open_sparrow2_bulk10();
            }
            /* no sleep — IQ capture provides natural pacing (~8 ms per frame) */
        } else {
            /* Digital mode: lightweight idle poll + periodic status heartbeat */
            static u32 idle_ticks;
            if ((++idle_ticks % 20u) == 0u) {
                write_analog_status(0, -110, frames, (u32)((now_us() - t_start) / 1000000ULL));
            }
            sleep_ms(50);
        }
    }
}

__attribute__((naked)) void _start(void)
{
    __asm__ volatile(
        "ldr x0, [sp]\n"
        "add x1, sp, #8\n"
        "bl c_main\n"
        "mov x8, #94\n"
        "svc #0\n"
    );
}

