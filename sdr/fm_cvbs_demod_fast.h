/*
 * fm_cvbs_demod.h — Real-time Analog FPV (NTSC / PAL) FM-CVBS demodulator
 *
 * Designed for DJI Goggles N3 / G3 internal Sparrow2 SDR I/Q streams
 * (15.36 MSPS @ bw_code=4 or 7.68 MSPS @ bw_code=3, int16 or int8 I/Q)
 * running directly on the E3T ARM64 CPU with zero external dependencies.
 *
 * Pipeline:
 *   1. Amplitude-independent FM discriminator: fast_atan2(I[n-1]*Q[n] - Q[n-1]*I[n],
 *      I[n-1]*I[n] + Q[n-1]*Q[n]) — built-in hard limiter immune to multipath fading.
 *   2. Baseband low-pass + de-emphasis filter (~4.8 MHz @ 15.36 MSPS).
 *   3. Adaptive sync-tip (0 IRE) / peak-white (100 IRE) clamping — immune to
 *      +/-500 kHz LO frequency offset and VTX deviation spread (3-6 MHz).
 *   4. Flywheel H-sync PLL + integrated V-sync broad-pulse detector (auto NTSC/PAL).
 *   5. 640-pixel active line sampler + optional quadrature chroma demodulator
 *      with automatic color-killer under noisy long-range FPV SNR.
 */

#ifndef ODJI_FM_CVBS_DEMOD_H
#define ODJI_FM_CVBS_DEMOD_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CVBS_OUT_W      640
#define CVBS_OUT_H_MAX  288   /* 240 active lines NTSC, 288 active lines PAL (single field) */

typedef enum {
    CVBS_STD_AUTO = 0,
    CVBS_STD_NTSC = 1,   /* 525i / 59.94 Hz, 15734.26 Hz H-rate, 3.579545 MHz chroma */
    CVBS_STD_PAL  = 2    /* 625i / 50.00 Hz, 15625.00 Hz H-rate, 4.433619 MHz chroma */
} cvbs_std_t;

typedef struct {
    /* Configuration */
    uint32_t sample_rate_hz;   /* e.g. 15360000 or 7680000 */
    int      enable_color;     /* 1 = quadrature chroma + color killer, 0 = luma only */
    int      invert_fm;        /* 0 = standard FPV (sync = lower freq), 1 = inverted */
    cvbs_std_t force_std;      /* CVBS_STD_AUTO, NTSC, or PAL */

    /* Discriminator state */
    int32_t  prev_i;
    int32_t  prev_q;
    float    lpf_y;
    float    lpf_alpha;
    float    sync_lpf;         /* dedicated ~500 kHz sync-separator LPF (LM1881-style) */
    float    sync_lpf_alpha;
    float    sync_int;         /* leaky sync-pulse width integrator (noise/click immune) */

    /* Adaptive baseband level tracking (in discriminator radians/sample) */
    float    sync_level;       /* tracks 0 IRE sync tip */
    float    white_level;      /* tracks 100 IRE peak white */
    float    level_init;
    float    sync_thr_locked;  /* smoothed 20 IRE sync/blanking midpoint when locked */

    /* Sync detector & flywheel PLL state */
    float    nom_line_samples; /* nominal samples per line (976.21 NTSC / 983.04 PAL @ 15.36M) */
    float    line_pos;         /* sample offset inside current line [0 .. nom_line_samples) */
    int      in_sync;          /* currently below sync threshold */
    int      sync_run;         /* consecutive samples below sync threshold */
    int      hsync_locked;     /* 1 = flywheel PLL locked to H-sync phase, 0 = acquiring */
    int      missed_hsync;     /* consecutive free-run lines without H-sync */
    int      vsync_armed;      /* prevents re-triggering V-sync during same vertical interval */
    int      vsync_cooldown;   /* lines until next V-sync allowed */
    int      cur_line;         /* current line index within field */
    int      lines_last_field; /* detected lines in previous field (for NTSC/PAL auto) */
    cvbs_std_t detected_std;

    /* Current line scratch buffer (max 2048 samples @ 30.72 MSPS) */
    float    line_buf[2048];
    int      line_len;

    /* Output framebuffer (ARGB8888, 640 x active_h) */
    uint32_t fb[CVBS_OUT_W * CVBS_OUT_H_MAX];
    uint8_t  line_ok[CVBS_OUT_H_MAX];      /* 1 = row decoded in the current burst */
    uint8_t  pending_ok[CVBS_OUT_H_MAX + 64]; /* 1 = parked row decoded this burst */
    int      out_h;            /* 240 for NTSC, 288 for PAL */

    /* Capture-burst alignment (see fm_cvbs_begin_burst). While line_unknown
     * is set, decoded lines go to pending_rows (caller-owned, may be NULL)
     * and are placed into fb once the burst's V-sync fixes their line number. */
    int       line_unknown;
    int       since_hsync;     /* samples since the last accepted H-sync */
    uint32_t *pending_rows;    /* pending_cap x CVBS_OUT_W ARGB, or NULL */
    int       pending_cap;

    /* Telemetry / lock diagnostics */
    uint32_t hsync_count;
    uint32_t vsync_count;
    uint32_t frames_completed;
    int      color_locked;
    float    last_burst_amp;
    float    est_snr_db;

    /* --- fast-path private state (fm_cvbs_demod_fast.c). Appended at the end
     * so every field above keeps the offset it has in the original header.
     * Zeroed by fm_cvbs_init; rebuilt lazily when the rate/standard changes. */
    uint32_t rs_fs;                    /* sample rate the resample table was built for */
    int      rs_std;                   /* 0 = table invalid, 1 = NTSC, 2 = PAL */
    float    rs_fpos[CVBS_OUT_W];      /* unclamped sample position of each output pixel */
    float    rs_frac[3][CVBS_OUT_W];   /* lerp fraction: centre, -half-cycle, +half-cycle tap */
    uint16_t rs_idx[3][CVBS_OUT_W];    /* lerp base index for the same three taps */
} fm_cvbs_demod_t;

/* Initialize demodulator state for a given sample rate (e.g. 15360000 or 7680000). */
void fm_cvbs_init(fm_cvbs_demod_t *d, uint32_t sample_rate_hz, int enable_color);

/* Process interleaved signed 16-bit I/Q pairs (count = number of complex samples).
 * Returns number of complete video fields finished during this call. */
int fm_cvbs_process_i16(fm_cvbs_demod_t *d, const int16_t *iq, uint32_t count);

/* Process interleaved signed 8-bit I/Q pairs (count = number of complex samples).
 * Returns number of complete video fields finished during this call. */
int fm_cvbs_process_i8(fm_cvbs_demod_t *d, const int8_t *iq, uint32_t count);
/* Signed 8-bit FM baseband from the on-radio discriminator (no I/Q). */
int fm_cvbs_process_bb8(fm_cvbs_demod_t *d, const int8_t *bb, uint32_t count);
/* CMD_FM_SIN_STREAM: int8 127*sin(dphi) at 7.68 MS/s, -128 = stream gap. */
int fm_cvbs_process_sin8(fm_cvbs_demod_t *d, const int8_t *s, uint32_t count);
/* Same stream in limiter mode (CMD_FM_SIN_STREAM flags bit1, pseudo-angle). */
int fm_cvbs_process_pa8(fm_cvbs_demod_t *d, const int8_t *s, uint32_t count);
/* Field-stepped variants: stop right after a field completes; *used = bytes
 * consumed. Call again with the rest. Return value as above. */
int fm_cvbs_step_sin8(fm_cvbs_demod_t *d, const int8_t *s, uint32_t count, uint32_t *used);
int fm_cvbs_step_pa8(fm_cvbs_demod_t *d, const int8_t *s, uint32_t count, uint32_t *used);

/* Call before feeding a capture that is NOT contiguous with the previous
 * samples (burst capture). Drops the stale line phase and holds new lines
 * until this burst's V-sync tells where they belong in the field, so a burst
 * that starts mid-field paints its lines at the right rows instead of
 * continuing the previous burst's line count. */
void fm_cvbs_begin_burst(fm_cvbs_demod_t *d);

/* Convenience helper: scale active field (640 x out_h) into a target 640x360 ARGB canvas. */
void fm_cvbs_blit_640x360(const fm_cvbs_demod_t *d, uint32_t *dst_argb, int dst_stride_px);

#ifdef __cplusplus
}
#endif

#endif /* ODJI_FM_CVBS_DEMOD_H */
