/*
 * fm_cvbs_demod.c — Real-time Analog FPV (NTSC / PAL) FM-CVBS demodulator
 *
 * Self-contained C99 implementation (no libm dependency in the hot path — uses
 * fast rational atan2 and small lookup tables so it compiles both on host and
 * into freestanding -nostdlib aarch64 E3T binaries like s2_sdr_daemon).
 */

#include "fm_cvbs_demod_fast.h"

/*
 * FAST VARIANT (see NOTES.md). Same API and same sync/flywheel semantics as
 * fm_cvbs_demod.c; the work is reorganised as:
 *   1. block FM discriminator  (integer cross/dot -> 4-wide float atan2)
 *   2. per-sample state loop with all state in locals; the rare events
 *      (H-sync accept, V-sync, flywheel wrap) run the original code out of line
 *   3. luma scanline renderer driven by a precomputed resample table, 4 px/iter
 *
 * Build switches:
 *   FM_CVBS_NO_SIMD    force the portable scalar paths
 *   FM_CVBS_EXACT_DIV  aarch64 only: use a true vector divide in atan2 instead
 *                      of reciprocal-estimate + 2 Newton steps
 *   FM_CVBS_APPROX_DIV x86 only (testing): emulate the aarch64 reciprocal path
 */

#if !defined(FM_CVBS_NO_SIMD) && (defined(__GNUC__) || defined(__clang__)) && \
    (defined(__aarch64__) || defined(__SSE2__))
#define FMC_SIMD 1
typedef float    fmc_vf __attribute__((vector_size(16)));
typedef int32_t  fmc_vi __attribute__((vector_size(16)));
typedef uint32_t fmc_vu __attribute__((vector_size(16)));
typedef fmc_vf fmc_vf_u __attribute__((aligned(4), may_alias));
typedef fmc_vu fmc_vu_u __attribute__((aligned(4), may_alias));
#define FMC_SPLAT(v)       ((fmc_vf){ (v), (v), (v), (v) })
#define FMC_SEL(m, a, b)   ((fmc_vf)(((fmc_vi)(a) & (m)) | ((fmc_vi)(b) & ~(m))))
#if defined(__aarch64__) && !defined(FM_CVBS_EXACT_DIV)
#include <arm_neon.h>
#define FMC_RECIP 1
static inline fmc_vf fmc_recip(fmc_vf x)
{
    float32x4_t v = (float32x4_t)x;
    float32x4_t r = vrecpeq_f32(v);
    r = vmulq_f32(r, vrecpsq_f32(v, r));
    r = vmulq_f32(r, vrecpsq_f32(v, r));
    return (fmc_vf)r;
}
#elif defined(__SSE2__) && defined(FM_CVBS_APPROX_DIV)
#include <xmmintrin.h>
#define FMC_RECIP 1
static inline fmc_vf fmc_recip(fmc_vf x)
{
    __m128 v = (__m128)x;
    __m128 r = _mm_rcp_ps(v);
    const __m128 two = _mm_set1_ps(2.0f);
    r = _mm_mul_ps(r, _mm_sub_ps(two, _mm_mul_ps(v, r)));
    r = _mm_mul_ps(r, _mm_sub_ps(two, _mm_mul_ps(v, r)));
    return (fmc_vf)r;
}
#endif
#endif

#ifndef FMC_FLYWHEEL_DRAW
#define FMC_FLYWHEEL_DRAW 1000 /* free-run lines drawn after a lost H-sync (lower measured worse) */
#endif
#define FMC_BLOCK 512   /* samples per discriminator block (2 x 2 KB of stack) */


#define PI_F          3.14159265358979323846f
#define TWO_PI_F      6.28318530717958647692f
#define INV_TWO_PI_F  0.15915494309189533577f
#define HALF_PI_F     1.57079632679489661923f

/* Fast rational atan2 approximation: max error < 0.004 rad, zero libm calls.
 * (Scalar form; the SIMD build uses the 4-wide copy in atan2_block.) */
#if defined(__GNUC__) || defined(__clang__)
__attribute__((unused))
#endif
static inline float fast_atan2f(float y, float x)
{
    float ax = x < 0.0f ? -x : x;
    float ay = y < 0.0f ? -y : y;
    float mn = ax < ay ? ax : ay;
    float mx = ax > ay ? ax : ay;
    if (mx < 1e-12f) return 0.0f;
    float a = mn / mx;
    float s = a * a;
    float r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * a + a;
    if (ay > ax) r = HALF_PI_F - r;
    if (x < 0.0f) r = PI_F - r;
    if (y < 0.0f) r = -r;
    return r;
}

/* O(1) fast sin/cos approximation via Bhaskara/parabolic polynomial for chroma LO */
static inline float fast_sinf(float x)
{
    /* O(1) wrap to [-pi, pi] */
    float k = (float)(int)(x * INV_TWO_PI_F + (x >= 0.0f ? 0.5f : -0.5f));
    x -= k * TWO_PI_F;
    const float B = 4.0f / PI_F;
    const float C = -4.0f / (PI_F * PI_F);
    float y = B * x + C * x * (x < 0.0f ? -x : x);
    return 0.225f * (y * (y < 0.0f ? -y : y) - y) + y;
}

static inline float fast_cosf(float x)
{
    return fast_sinf(x + HALF_PI_F);
}

static inline int clamp_u8(float v)
{
    int iv = (int)(v + 0.5f);
    if (iv < 0) return 0;
    if (iv > 255) return 255;
    return iv;
}

void fm_cvbs_init(fm_cvbs_demod_t *d, uint32_t sample_rate_hz, int enable_color)
{
    uint8_t *p = (uint8_t *)d;
    for (uint32_t i = 0; i < sizeof(*d); i++) p[i] = 0;

    if (sample_rate_hz == 0) sample_rate_hz = 15360000u;
    d->sample_rate_hz = sample_rate_hz;
    d->enable_color   = enable_color;
    d->force_std      = CVBS_STD_AUTO;
    d->detected_std   = CVBS_STD_NTSC;
    d->out_h          = 240;

    /* Nominal NTSC line period = 63.5555 us */
    d->nom_line_samples = (float)sample_rate_hz / 15734.2657f;

    /* 1-pole baseband LPF around ~5.5 MHz (or 0.38 * fs for lower rates) */
    float fc = (float)sample_rate_hz * 0.36f;
    if (fc > 5600000.0f) fc = 5600000.0f;
    float rc = 1.0f / (TWO_PI_F * fc);
    float dt = 1.0f / (float)sample_rate_hz;
    d->lpf_alpha = dt / (rc + dt);

    /* Dedicated ~450 kHz LM1881-style sync-separator LPF (crushes FM noise clicks!) */
    float rc_s = 1.0f / (TWO_PI_F * 450000.0f);
    d->sync_lpf_alpha = dt / (rc_s + dt);

    d->sync_level  = -1.0f;
    d->white_level =  1.0f;
    d->level_init  =  0.0f;
    d->line_pos    =  0.0f;
    d->cur_line    =  0;
    d->since_hsync = 0x40000000;
}

/* Render one completed scanline from d->line_buf[0 .. d->line_len-1] into d->fb */
static void decode_scanline(fm_cvbs_demod_t *d)
{
    const int is_pal = (d->detected_std == CVBS_STD_PAL);
    const int first_active = is_pal ? 23 : 20;
    const int active_h     = is_pal ? 288 : 240;
    d->out_h = active_h;

    if (d->line_len < 64) return;
    uint32_t *row;
    if (d->line_unknown) {
        /* Burst not yet V-sync aligned: park the line by its index in the burst */
        if (!d->pending_rows || d->cur_line < 0 || d->cur_line >= d->pending_cap) return;
        row = &d->pending_rows[d->cur_line * CVBS_OUT_W];
        if (d->cur_line < (int)sizeof(d->pending_ok)) d->pending_ok[d->cur_line] = 1;
    } else {
        int y = d->cur_line - first_active;
        if (y < 0 || y >= active_h) return;
        row = &d->fb[y * CVBS_OUT_W];
        d->line_ok[y] = 1;
    }

    const float fs = (float)d->sample_rate_hz;
    const float us_to_s = fs * 1e-6f;

    /* Standard video line geometry (measured from H-sync falling edge = 0 us):
     *   Sync tip:    0.0 ..  4.7 us
     *   Back porch:  4.7 ..  9.4 us  (color burst ~5.3 .. 7.8 us)
     *   Active video: 9.4 .. 62.0 us (NTSC, 52.6 us) / 10.5 .. 62.5 us (PAL, 52.0 us)
     */
    int bp_s0 = (int)(5.0f * us_to_s);
    int bp_s1 = (int)(8.8f * us_to_s);
    int st_s0 = (int)(0.8f * us_to_s);
    int st_s1 = (int)(3.9f * us_to_s);
    if (bp_s1 >= d->line_len) bp_s1 = d->line_len - 1;
    if (st_s1 >= d->line_len) st_s1 = d->line_len - 1;

    /* Per-line DC clamping using this line's sync-tip and back-porch averages */
    float sync_avg = 0.0f;
    int sync_n = 0;
    for (int i = st_s0; i < st_s1; i++) { sync_avg += d->line_buf[i]; sync_n++; }
    if (sync_n > 0) sync_avg /= (float)sync_n;
    else sync_avg = d->sync_level;

    float blank_avg = 0.0f;
    int blank_n = 0;
    for (int i = bp_s0; i < bp_s1; i++) { blank_avg += d->line_buf[i]; blank_n++; }
    if (blank_n > 0) blank_avg /= (float)blank_n;
    else blank_avg = sync_avg + 0.286f * (d->white_level - d->sync_level);

    /* Sync pulse height = 0.2857 of full composite swing (40 IRE / 140 IRE).
     * Blend per-line sync height with global envelope for noise immunity. */
    float line_sync_h = blank_avg - sync_avg;
    float glob_span   = d->white_level - d->sync_level;
    if (glob_span < 0.05f) glob_span = 0.05f;
    float video_span = glob_span * 0.7143f;
    if (line_sync_h > glob_span * 0.14f && line_sync_h < glob_span * 0.45f) {
        /* 40 IRE sync -> 100 IRE white = 2.5 * sync_h */
        video_span = 0.65f * (line_sync_h * 2.5f) + 0.35f * video_span;
        /* Anchor sync_thr_locked at exact 50% sync-to-blanking midpoint (20 IRE, bright-scene invariant) */
        if (d->hsync_locked) {
            float mid = 0.5f * (sync_avg + blank_avg);
            d->sync_thr_locked = (d->sync_thr_locked == 0.0f) ? mid : (0.75f * d->sync_thr_locked + 0.25f * mid);
        }
    }
    if (video_span < 0.04f) video_span = 0.04f;
    float inv_video_span = 1.0f / video_span;

    /* Optional quadrature color burst phase lock (requires fs >= 10 MSPS) */
    int use_chroma = 0;
    float burst_cos = 1.0f, burst_sin = 0.0f;
    const float fsc = is_pal ? 4433618.75f : 3579545.45f;
    const float w_sc = TWO_PI_F * fsc / fs;

    if (d->enable_color && fs >= 10000000.0f && bp_s1 > bp_s0 + 12) {
        int cb0 = (int)(5.3f * us_to_s);
        int cb1 = (int)(7.8f * us_to_s);
        if (cb1 > d->line_len - 1) cb1 = d->line_len - 1;
        float acc_c = 0.0f, acc_s = 0.0f;
        int cn = 0;
        for (int i = cb0; i < cb1; i++) {
            float v = (d->line_buf[i] - blank_avg) * inv_video_span;
            float ph = w_sc * (float)i;
            acc_c += v * fast_cosf(ph);
            acc_s += v * fast_sinf(ph);
            cn++;
        }
        if (cn > 8) {
            acc_c = (2.0f * acc_c) / (float)cn;
            acc_s = (2.0f * acc_s) / (float)cn;
            float amp2 = acc_c * acc_c + acc_s * acc_s;
            /* Color killer window: valid NTSC/PAL burst sits around amp 0.12..0.25 (amp2 0.014..0.16);
             * reject weak noise (<0.014) and broadband back-porch FM spikes (>0.16) */
            d->last_burst_amp = amp2;
            if (amp2 > 0.014f && amp2 < 0.16f) {
                float r = amp2;
                for (int k = 0; k < 5; k++) r = 0.5f * (r + amp2 / (r + 1e-9f));
                float inv_amp = 1.0f / (r + 1e-6f);
                /* NTSC color burst is at 180 deg (-U axis), so reference cos/sin = (-acc_c, -acc_s)/amp */
                burst_cos = -acc_c * inv_amp;
                burst_sin = -acc_s * inv_amp;
                use_chroma = 1;
                d->color_locked = 1;
            } else {
                d->color_locked = 0;
            }
        }
    }

    const float act_start = (is_pal ? 10.6f : 9.75f) * us_to_s;
    const float act_dur   = (is_pal ? 52.0f : 52.4f) * us_to_s;
    const float step      = act_dur / (float)CVBS_OUT_W;

    /* Exact fractional half-subcarrier-cycle offset for clean zero-dot-crawl comb notch */
    const float sc_half_f = 0.5f * fs / fsc;
    const int   sc_margin = (int)sc_half_f + 2;

    const float pos_lo = (float)sc_margin;
    const float pos_hi = (float)(d->line_len - sc_margin - 2);
    const float *lb = d->line_buf;
    int x = 0;

    if (!use_chroma) {
        /* Luma-only fast path. Pixel positions depend only on (rate, standard),
         * so the three lerp taps per pixel come from a table; only pixels whose
         * position would be clamped by a short line fall through to the generic
         * loop below. Arithmetic per pixel is the same as the generic loop. */
        if (d->rs_fs != d->sample_rate_hz || d->rs_std != (is_pal ? 2 : 1)) {
            for (int i = 0; i < CVBS_OUT_W; i++) {
                float fpos = act_start + (float)i * step;
                float fp = fpos - sc_half_f;
                float fn = fpos + sc_half_f;
                int idx = (int)fpos, ip = (int)fp, in_ = (int)fn;
                d->rs_fpos[i] = fpos;
                /* positions the table cannot represent are never used: see nfast */
                d->rs_idx[0][i] = (uint16_t)idx; d->rs_frac[0][i] = fpos - (float)idx;
                d->rs_idx[1][i] = (uint16_t)ip;  d->rs_frac[1][i] = fp - (float)ip;
                d->rs_idx[2][i] = (uint16_t)in_; d->rs_frac[2][i] = fn - (float)in_;
            }
            d->rs_fs  = d->sample_rate_hz;
            d->rs_std = is_pal ? 2 : 1;
        }
        int nfast = 0;
        if (d->rs_fpos[0] >= pos_lo && step > 0.0f) {
            nfast = CVBS_OUT_W;
            while (nfast > 0 && !(d->rs_fpos[nfast - 1] <= pos_hi)) nfast--;
        }
        const uint16_t *i0 = d->rs_idx[0], *i1 = d->rs_idx[1], *i2 = d->rs_idx[2];
        const float *f0 = d->rs_frac[0], *f1 = d->rs_frac[1], *f2 = d->rs_frac[2];
#ifdef FMC_SIMD
        const fmc_vf vbl = FMC_SPLAT(blank_avg), vinv = FMC_SPLAT(inv_video_span);
        const fmc_vf vhalf = FMC_SPLAT(0.5f), vq = FMC_SPLAT(0.25f), v255 = FMC_SPLAT(255.0f);
        const fmc_vi vmax = { 255, 255, 255, 255 }, vzero = { 0, 0, 0, 0 };
#define FMC_TAP(ix, fr, out) do {                                                   \
            const float *p0 = lb + (ix)[x], *p1 = lb + (ix)[x + 1];                 \
            const float *p2 = lb + (ix)[x + 2], *p3 = lb + (ix)[x + 3];             \
            fmc_vf a_ = { p0[0], p1[0], p2[0], p3[0] };                             \
            fmc_vf b_ = { p0[1], p1[1], p2[1], p3[1] };                             \
            (out) = a_ + *(const fmc_vf_u *)((fr) + x) * (b_ - a_);                 \
        } while (0)
        for (; x + 4 <= nfast; x += 4) {
            fmc_vf raw, rp, rn;
            FMC_TAP(i0, f0, raw);
            FMC_TAP(i1, f1, rp);
            FMC_TAP(i2, f2, rn);
            fmc_vf comp   = (raw - vbl) * vinv;
            fmc_vf s_prev = (rp - vbl) * vinv;
            fmc_vf s_next = (rn - vbl) * vinv;
            fmc_vf y_val  = vhalf * comp + vq * (s_prev + s_next);
            fmc_vi iv = __builtin_convertvector(y_val * v255 + vhalf, fmc_vi);
            iv = iv & ~(iv < vzero);                         /* < 0   -> 0   */
            fmc_vi hi = iv > vmax;
            iv = (iv & ~hi) | (vmax & hi);                   /* > 255 -> 255 */
            fmc_vu g = (fmc_vu)iv;
            *(fmc_vu_u *)(row + x) = (g << 16) | (g << 8) | g | 0xff000000u;
        }
#undef FMC_TAP
#endif
        for (; x < nfast; x++) {
            const float *p0 = lb + i0[x], *p1 = lb + i1[x], *p2 = lb + i2[x];
            float raw = p0[0] + f0[x] * (p0[1] - p0[0]);
            float rp  = p1[0] + f1[x] * (p1[1] - p1[0]);
            float rn  = p2[0] + f2[x] * (p2[1] - p2[0]);
            float comp   = (raw - blank_avg) * inv_video_span;
            float s_prev = (rp - blank_avg) * inv_video_span;
            float s_next = (rn - blank_avg) * inv_video_span;
            float y_val  = 0.5f * comp + 0.25f * (s_prev + s_next);
            uint32_t g8 = (uint32_t)clamp_u8(y_val * 255.0f);
            row[x] = 0xff000000u | (g8 << 16) | (g8 << 8) | g8;
        }
    }

    /* Generic per-pixel path: colour, and luma pixels clamped by a short line */

    /* Simple boxcar chroma LPF over 1 subcarrier cycle + LPF rolloff gain comp (1.22x) */
    float u_filt = 0.0f, v_filt = 0.0f;

    for (; x < CVBS_OUT_W; x++) {
        float fpos = act_start + (float)x * step;
        if (fpos < pos_lo) fpos = pos_lo;
        if (fpos > pos_hi) fpos = pos_hi;

        int idx = (int)fpos;
        float frac = fpos - (float)idx;
        float raw = d->line_buf[idx] + frac * (d->line_buf[idx + 1] - d->line_buf[idx]);
        float comp = (raw - blank_avg) * inv_video_span;

        /* Fractional +/- half-cycle interpolation completely cancels subcarrier dot-crawl */
        float fp = fpos - sc_half_f;
        int   ip = (int)fp;
        float rp = d->line_buf[ip] + (fp - (float)ip) * (d->line_buf[ip + 1] - d->line_buf[ip]);

        float fn = fpos + sc_half_f;
        int   in_ = (int)fn;
        float rn = d->line_buf[in_] + (fn - (float)in_) * (d->line_buf[in_ + 1] - d->line_buf[in_]);

        float s_prev = (rp - blank_avg) * inv_video_span;
        float s_next = (rn - blank_avg) * inv_video_span;
        float y_val  = 0.5f * comp + 0.25f * (s_prev + s_next);

        if (use_chroma) {
            float c_sig  = comp - y_val;

            float ph = w_sc * fpos;
            float c_lo = fast_cosf(ph);
            float s_lo = fast_sinf(ph);
            /* Rotate by burst phase: cos(ph - phi_b) = c_lo*bc + s_lo*bs */
            float ref_u = c_lo * burst_cos + s_lo * burst_sin;
            float ref_v = s_lo * burst_cos - c_lo * burst_sin;

            float u_inst = 2.45f * c_sig * ref_u;
            float v_inst = -2.45f * c_sig * ref_v;
            /* Low-pass chroma (~1.2 MHz) */
            u_filt = 0.70f * u_filt + 0.30f * u_inst;
            v_filt = 0.70f * v_filt + 0.30f * v_inst;

            /* YUV -> RGB (Rec.601) */
            float r = (y_val + 1.140f * v_filt) * 255.0f;
            float g = (y_val - 0.395f * u_filt - 0.581f * v_filt) * 255.0f;
            float b = (y_val + 2.032f * u_filt) * 255.0f;
            row[x] = 0xff000000u |
                     ((uint32_t)clamp_u8(r) << 16) |
                     ((uint32_t)clamp_u8(g) << 8)  |
                     (uint32_t)clamp_u8(b);
        } else {
            uint32_t g8 = (uint32_t)clamp_u8(y_val * 255.0f);
            row[x] = 0xff000000u | (g8 << 16) | (g8 << 8) | g8;
        }
    }
}

/* Place the n lines parked during an unaligned burst: they are the last n
 * lines of a field, so line i of them is field line (field_lines - n + i). */
static void commit_pending(fm_cvbs_demod_t *d, int n)
{
    if (!d->pending_rows || n <= 0) return;
    if (n > d->pending_cap) n = d->pending_cap;
    const int is_pal = (d->detected_std == CVBS_STD_PAL);
    const int first_active = is_pal ? 23 : 20;
    const int active_h     = is_pal ? 288 : 240;
    int field_lines = is_pal ? 312 : 262;
    if (d->lines_last_field > 200 && d->lines_last_field < 350) field_lines = d->lines_last_field;
    for (int i = 0; i < n; i++) {
        int y = field_lines - n + i - first_active;
        if (y < 0 || y >= active_h) continue;
        if (i >= (int)sizeof(d->pending_ok) || !d->pending_ok[i]) continue; /* never decoded: keep fb row */
        const uint32_t *src = &d->pending_rows[i * CVBS_OUT_W];
        uint32_t *dst = &d->fb[y * CVBS_OUT_W];
        for (int x = 0; x < CVBS_OUT_W; x++) dst[x] = src[x];
        d->line_ok[y] = 1;
    }
}

void fm_cvbs_begin_burst(fm_cvbs_demod_t *d)
{
    /* Level tracking (sync/white) carries over: same transmitter, same gain.
     * Line phase does not: the gap between bursts is an unknown time. */
    d->prev_i = 0;
    d->prev_q = 0;
    d->line_len = 0;
    d->line_pos = 0.0f;
    d->in_sync = 0;
    d->sync_run = 0;
    d->sync_int = 0.0f;
    d->hsync_locked = 0;
    d->missed_hsync = 0;
    d->vsync_cooldown = 0;
    d->cur_line = 0;
    d->line_unknown = 1;
    d->since_hsync = 0x40000000;
    for (int k = 0; k < CVBS_OUT_H_MAX; k++) d->line_ok[k] = 0;
    for (int k = 0; k < (int)sizeof(d->pending_ok); k++) d->pending_ok[k] = 0;
}

/* Reference per-sample processor (original code, verbatim). Only used while
 * the level tracker is still priming (first 128 samples after fm_cvbs_init). */
static __attribute__((noinline)) int ref_baseband_sample(fm_cvbs_demod_t *d, float bb)
{
    int field_done = 0;

    /* 1-pole video LPF (~5.6 MHz) + dedicated LM1881-style sync-separator LPF (~450 kHz) */
    d->lpf_y    += d->lpf_alpha      * (bb - d->lpf_y);
    d->sync_lpf += d->sync_lpf_alpha * (bb - d->sync_lpf);
    float v  = d->lpf_y;
    float vs = d->sync_lpf;

    /* Adaptive envelope tracking on the clean 450 kHz sync_lpf (immune to FM noise clicks!) */
    if (d->level_init < 128.0f) {
        if (d->level_init == 0.0f) {
            d->sync_level  = vs;
            d->white_level = vs + 0.2f;
        } else {
            if (vs < d->sync_level)  d->sync_level  = vs;
            if (vs > d->white_level) d->white_level = vs;
        }
        d->level_init += 1.0f;
    } else {
        float ds = vs - d->sync_level;
        if (ds < -0.35f) ds = -0.35f;
        if (vs < d->sync_level)  d->sync_level  += 0.03f * ds;
        else                     d->sync_level  += 0.00003f * ds;

        float dw = vs - d->white_level;
        if (dw > 0.35f) dw = 0.35f;
        if (vs > d->white_level) d->white_level += 0.015f * dw;
        else                     d->white_level += 0.00002f * dw;
    }

    float span = d->white_level - d->sync_level;
    if (span < 0.08f) span = 0.08f;

    /* Sync slice threshold sits halfway between sync-tip (0.0) and blanking (0.286) = 0.145;
     * when locked, prefer the scene-brightness-invariant 50% sync/blanking plateau midpoint */
    float sync_thr = (d->hsync_locked && d->sync_thr_locked != 0.0f)
                         ? d->sync_thr_locked
                         : (d->sync_level + 0.145f * span);

    /* Store clean video sample into current scanline buffer */
    if (d->line_len < 2048) {
        d->line_buf[d->line_len++] = v;
    }

    const float fs = (float)d->sample_rate_hz;
    const int min_hsync_s = (int)(fs * 2.0e-6f);   /* >= 2.0 us -> valid H-sync */
    const int vsync_s     = (int)(fs * 13.5e-6f);  /* >= 13.5 us -> broad V-sync pulse */

    /* Leaky sync integrator tolerates single-sample FM clicks even at 8-10 dB SNR */
    if (vs < sync_thr) {
        d->sync_int += 1.0f;
        d->sync_run = (int)d->sync_int;
        /* Falling-edge H-sync detection: reject V-sync broad pulses (< 0.55*nom) during initial lock,
         * and tighten to [0.78 .. 1.06]*nom once flywheel PLL is locked */
        if (!d->in_sync && d->sync_run >= min_hsync_s) {
            d->in_sync = 1;
            /* Unlocked: judge spacing from the last *accepted* H-sync, not the
             * free-running flywheel phase, or a flywheel that drifted out of
             * phase (e.g. after a burst gap) can reject every real pulse. */
            int min_phase_ok = d->hsync_locked ? (d->line_pos > d->nom_line_samples * 0.78f)
                                               : (d->since_hsync > (int)(d->nom_line_samples * 0.55f));
            if (min_phase_ok) {
                /* Trim back to the actual falling edge (sync_run + ~0.35 us sync LPF delay) */
                int lead = d->sync_run + (int)(fs * 0.35e-6f);
                int trim = d->line_len - lead;
                if (trim > 0) d->line_len = trim;
                if (d->hsync_locked) {
                    decode_scanline(d);
                }

                /* Preserve the exact leading sync samples already in line_buf */
                int keep = lead;
                if (keep > 2048) keep = 2048;
                if (trim > 0 && trim + keep <= 2048) {
                    for (int k = 0; k < keep; k++) d->line_buf[k] = d->line_buf[trim + k];
                } else {
                    for (int k = 0; k < keep; k++) d->line_buf[k] = d->sync_level;
                }
                d->line_len = keep;
                d->line_pos = (float)keep;
                d->cur_line++;
                d->hsync_count++;
                d->hsync_locked = 1;
                d->missed_hsync = 0;
                d->since_hsync = 0;
                if (d->vsync_cooldown > 0) d->vsync_cooldown--;
            }
        }
        /* Broad V-sync pulse detection (>= 13.5 us continuous sync) */
        if (d->sync_run >= vsync_s && d->vsync_cooldown == 0) {
            d->vsync_count++;
            if (d->line_unknown) {
                /* First V-sync of a burst: the cur_line lines parked so far were the
                 * tail of the previous field, ending just before this V-sync. */
                commit_pending(d, d->cur_line);
                d->line_unknown = 0;
                d->cur_line = 0;
                d->vsync_cooldown = 180;
                goto vsync_done;
            }
            d->lines_last_field = d->cur_line;
            if (d->force_std == CVBS_STD_AUTO && d->cur_line > 200 && d->cur_line < 350) {
                if (d->cur_line > 285) {
                    d->detected_std = CVBS_STD_PAL;
                    d->nom_line_samples = fs / 15625.0f;
                    d->out_h = 288;
                } else {
                    d->detected_std = CVBS_STD_NTSC;
                    d->nom_line_samples = fs / 15734.2657f;
                    d->out_h = 240;
                }
            }
            if (d->cur_line > 100) {
                d->frames_completed++;
                field_done = 1;
            }
            d->cur_line = 0;
            d->vsync_cooldown = 180;
        }
    vsync_done:;
    } else {
        d->sync_int -= 2.0f;
        if (d->sync_int <= 0.0f) {
            d->sync_int = 0.0f;
            d->in_sync = 0;
            d->sync_run = 0;
        }
    }

    /* Flywheel free-run if an H-sync pulse was lost in heavy FPV noise */
    d->line_pos += 1.0f;
    if (d->since_hsync < 0x40000000) d->since_hsync++;
    if (d->line_pos >= d->nom_line_samples * 1.06f) {
        /* Free-running lines after 2+ missed H-syncs are mostly noise (gain
         * step / off-signal window): keep the last good row instead. */
        if (d->missed_hsync < FMC_FLYWHEEL_DRAW) decode_scanline(d);
        d->line_len = 0;
        d->line_pos -= d->nom_line_samples;
        d->cur_line++;
        d->missed_hsync++;
        if (d->missed_hsync >= 10) {
            d->hsync_locked = 0;
            d->sync_thr_locked = 0.0f;
        }
        if (d->vsync_cooldown > 0) d->vsync_cooldown--;
        if (!d->line_unknown &&
            d->cur_line >= (d->detected_std == CVBS_STD_PAL ? 313 : 263)) {
            d->cur_line = 0;
            d->frames_completed++;
            field_done = 1;
        }
    }

    return field_done;
}


/* Out-of-line slow path 1: runs when the sync integrator may have produced an
 * H-sync falling edge or a broad V-sync pulse. Body is the original code;
 * d->sync_run / d->in_sync / d->line_len etc. were flushed by the caller. */
static __attribute__((noinline)) int sync_event(fm_cvbs_demod_t *d, int min_hsync_s, int vsync_s)
{
    int field_done = 0;
    const float fs = (float)d->sample_rate_hz;
    {
        if (!d->in_sync && d->sync_run >= min_hsync_s) {
            d->in_sync = 1;
            /* Unlocked: judge spacing from the last *accepted* H-sync, not the
             * free-running flywheel phase, or a flywheel that drifted out of
             * phase (e.g. after a burst gap) can reject every real pulse. */
            int min_phase_ok = d->hsync_locked ? (d->line_pos > d->nom_line_samples * 0.78f)
                                               : (d->since_hsync > (int)(d->nom_line_samples * 0.55f));
            if (min_phase_ok) {
                /* Trim back to the actual falling edge (sync_run + ~0.35 us sync LPF delay) */
                int lead = d->sync_run + (int)(fs * 0.35e-6f);
                int trim = d->line_len - lead;
                if (trim > 0) d->line_len = trim;
                if (d->hsync_locked) {
                    decode_scanline(d);
                }

                /* Preserve the exact leading sync samples already in line_buf */
                int keep = lead;
                if (keep > 2048) keep = 2048;
                if (trim > 0 && trim + keep <= 2048) {
                    for (int k = 0; k < keep; k++) d->line_buf[k] = d->line_buf[trim + k];
                } else {
                    for (int k = 0; k < keep; k++) d->line_buf[k] = d->sync_level;
                }
                d->line_len = keep;
                d->line_pos = (float)keep;
                d->cur_line++;
                d->hsync_count++;
                d->hsync_locked = 1;
                d->missed_hsync = 0;
                d->since_hsync = 0;
                if (d->vsync_cooldown > 0) d->vsync_cooldown--;
            }
        }
        /* Broad V-sync pulse detection (>= 13.5 us continuous sync) */
        if (d->sync_run >= vsync_s && d->vsync_cooldown == 0) {
            d->vsync_count++;
            if (d->line_unknown) {
                /* First V-sync of a burst: the cur_line lines parked so far were the
                 * tail of the previous field, ending just before this V-sync. */
                commit_pending(d, d->cur_line);
                d->line_unknown = 0;
                d->cur_line = 0;
                d->vsync_cooldown = 180;
                goto vsync_done;
            }
            d->lines_last_field = d->cur_line;
            if (d->force_std == CVBS_STD_AUTO && d->cur_line > 200 && d->cur_line < 350) {
                if (d->cur_line > 285) {
                    d->detected_std = CVBS_STD_PAL;
                    d->nom_line_samples = fs / 15625.0f;
                    d->out_h = 288;
                } else {
                    d->detected_std = CVBS_STD_NTSC;
                    d->nom_line_samples = fs / 15734.2657f;
                    d->out_h = 240;
                }
            }
            if (d->cur_line > 100) {
                d->frames_completed++;
                field_done = 1;
            }
            d->cur_line = 0;
            d->vsync_cooldown = 180;
        }
    vsync_done:;
    }
    return field_done;
}

/* Out-of-line slow path 2: flywheel free-run line wrap (original code). */
static __attribute__((noinline)) int wrap_event(fm_cvbs_demod_t *d)
{
    int field_done = 0;
    if (d->line_pos >= d->nom_line_samples * 1.06f) {
        /* Free-running lines after 2+ missed H-syncs are mostly noise (gain
         * step / off-signal window): keep the last good row instead. */
        if (d->missed_hsync < FMC_FLYWHEEL_DRAW) decode_scanline(d);
        d->line_len = 0;
        d->line_pos -= d->nom_line_samples;
        d->cur_line++;
        d->missed_hsync++;
        if (d->missed_hsync >= 10) {
            d->hsync_locked = 0;
            d->sync_thr_locked = 0.0f;
        }
        if (d->vsync_cooldown > 0) d->vsync_cooldown--;
        if (!d->line_unknown &&
            d->cur_line >= (d->detected_std == CVBS_STD_PAL ? 313 : 263)) {
            d->cur_line = 0;
            d->frames_completed++;
            field_done = 1;
        }
    }

    return field_done;
}

/* Level-tracker clamps. On aarch64 these are single fmaxnm/fminnm instructions
 * (identical result for every non-NaN input); elsewhere the original selects. */
#if defined(__aarch64__) && (defined(__GNUC__) || defined(__clang__))
#define FMC_CLAMP_LO(v, lo) __builtin_fmaxf((v), (lo))
#define FMC_CLAMP_HI(v, hi) __builtin_fminf((v), (hi))
#else
#define FMC_CLAMP_LO(v, lo) ((v) < (lo) ? (lo) : (v))
#define FMC_CLAMP_HI(v, hi) ((v) > (hi) ? (hi) : (v))
#endif

/* Hot per-sample loop over bb[k0..n). All per-sample state lives in locals and
 * the loop contains no calls (so the compiler can keep every constant in a
 * register). It is instantiated for each combination of three loop-invariant
 * facts, which the caller establishes and which can only change in an event:
 *   locked  sync threshold is the constant sync_thr_locked (else the adaptive
 *           level expression is evaluated per sample)
 *   store   line_buf has room: the sample is stored without a bounds check and
 *           the loop length is capped at the remaining room (else no store)
 *   intpos  line_pos is integer-valued, so "+1.0f per sample" is exact and the
 *           flywheel-wrap sample is known up front and folded into the loop
 *           bound (else line_pos is advanced and compared per sample, exactly
 *           as the original does)
 * The loop stops at the first sample that needs a rare event, or when one of
 * the facts above expires, with the state flushed to *d:
 *   *ev = 0, returns k    samples [k0, k) fully done (k == n: block finished)
 *   *ev = 1, returns k    sample k: sync integrator hit an H-/V-sync condition;
 *                         caller runs sync_event + the sample tail
 *   *ev = 2, returns k    sample k: flywheel wrap due (line_pos already
 *                         advanced); caller runs wrap_event */
static inline __attribute__((always_inline))
int hot_loop(fm_cvbs_demod_t *d, const float *bb, const int k0, const int n, int *ev,
             const int locked, const int store, const int intpos)
{
    const float fs = (float)d->sample_rate_hz;
    const int min_hsync_s = (int)(fs * 2.0e-6f);   /* >= 2.0 us -> valid H-sync */
    const int vsync_s     = (int)(fs * 13.5e-6f);  /* >= 13.5 us -> broad V-sync pulse */
    const float a_y = d->lpf_alpha, a_s = d->sync_lpf_alpha;
    const float thr_locked = d->sync_thr_locked;
    const float wrap_at = d->nom_line_samples * 1.06f;
    const int vsync_ready = (d->vsync_cooldown == 0);
    const int line_len0 = d->line_len;
    const float line_pos0 = d->line_pos;
    /* line_buf slot of sample k0 + i is line_len0 + i */
    float *const lbk = d->line_buf + line_len0;

    float lpf_y = d->lpf_y, sync_lpf = d->sync_lpf;
    float sl = d->sync_level, wl = d->white_level;
    float sync_int = d->sync_int, line_pos = line_pos0;
    int in_sync = d->in_sync, sync_run = d->sync_run;
    int event = 0;
    int stores, tails;       /* how many samples got stored / had their tail run */

    int n_eff = n;
    int k_wrap_end = -1;     /* intpos: loop end index at which the wrap is due */
    if (store && n_eff - k0 > 2048 - line_len0) n_eff = k0 + (2048 - line_len0);
    if (intpos) {
        /* smallest j >= 1 with (float)(line_pos0 + j) >= wrap_at */
        int iw = (int)wrap_at;
        if ((float)iw < wrap_at) iw++;
        int jw = iw - (int)line_pos0;
        if (jw < 1) jw = 1;
        if (n_eff - k0 >= jw) { n_eff = k0 + jw; k_wrap_end = n_eff; }
    }

    const float *const src = bb + k0;
    const int cnt = n_eff - k0;
    int i = 0;               /* sample index relative to k0 */
    for (; i < cnt; i++) {
        const float x = src[i];

        /* 1-pole video LPF + ~450 kHz sync-separator LPF */
        lpf_y    += a_y * (x - lpf_y);
        sync_lpf += a_s * (x - sync_lpf);
        const float vs = sync_lpf;

        /* Adaptive envelope tracking (same arithmetic as the original, as selects) */
        {
            const float cs = (vs < sl) ? 0.03f : 0.00003f;
            const float ds = FMC_CLAMP_LO(vs - sl, -0.35f);
            const float cw = (vs > wl) ? 0.015f : 0.00002f;
            const float dw = FMC_CLAMP_HI(vs - wl, 0.35f);
            sl += cs * ds;
            wl += cw * dw;
        }

        float sync_thr;
        if (locked) {
            sync_thr = thr_locked;
        } else {
            sync_thr = sl + 0.145f * FMC_CLAMP_LO(wl - sl, 0.08f);
        }

        if (store) lbk[i] = lpf_y;

        if (vs < sync_thr) {
            sync_int += 1.0f;
            sync_run = (int)sync_int;
            if ((!in_sync && sync_run >= min_hsync_s) || (sync_run >= vsync_s && vsync_ready)) {
                event = 1;
                break;
            }
        } else {
            /* (the original also zeroes sync_run here; that is applied at flush) */
            sync_int -= 2.0f;
            if (sync_int <= 0.0f) {
                sync_int = 0.0f;
                in_sync = 0;
            }
        }

        /* Flywheel free-run if an H-sync pulse was lost in heavy FPV noise */
        if (!intpos) {
            line_pos += 1.0f;
            if (line_pos >= wrap_at) {
                event = 2;
                break;
            }
        }
    }

    int k = k0 + i;
    if (event == 1)      { stores = i + 1; tails = i; }
    else if (event == 2) { stores = i + 1; tails = i + 1; }
    else {
        stores = tails = i;
        if (k == k_wrap_end) { event = 2; k--; }   /* intpos: wrap falls on the last sample */
    }
    if (intpos) line_pos = line_pos0 + (float)tails;     /* exact: integer-valued */
    /* sync_int == 0 is only ever left behind by the integrator reset */
    if (stores > 0 && sync_int == 0.0f) sync_run = 0;

    d->lpf_y = lpf_y; d->sync_lpf = sync_lpf;
    d->sync_level = sl; d->white_level = wl;
    d->sync_int = sync_int; d->line_pos = line_pos;
    d->in_sync = in_sync; d->sync_run = sync_run;
    if (store) d->line_len = line_len0 + stores;
    if (d->since_hsync < 0x40000000) {
        /* saturating "+1 per sample tail", as the original */
        int room = 0x40000000 - d->since_hsync;
        d->since_hsync += tails < room ? tails : room;
    }
    *ev = event;
    return k;
}

#define FMC_HOT_VARIANT(name, locked, store, intpos)                              \
    static __attribute__((noinline))                                              \
    int name(fm_cvbs_demod_t *d, const float *bb, int k0, int n, int *ev)         \
    {                                                                             \
        return hot_loop(d, bb, k0, n, ev, locked, store, intpos);                 \
    }
FMC_HOT_VARIANT(hot_loop_000, 0, 0, 0)
FMC_HOT_VARIANT(hot_loop_001, 0, 0, 1)
FMC_HOT_VARIANT(hot_loop_010, 0, 1, 0)
FMC_HOT_VARIANT(hot_loop_011, 0, 1, 1)
FMC_HOT_VARIANT(hot_loop_100, 1, 0, 0)
FMC_HOT_VARIANT(hot_loop_101, 1, 0, 1)
FMC_HOT_VARIANT(hot_loop_110, 1, 1, 0)
FMC_HOT_VARIANT(hot_loop_111, 1, 1, 1)
#undef FMC_HOT_VARIANT

/* Run the sync/level/line state machine over n discriminator samples. */
static int run_block(fm_cvbs_demod_t *d, const float *bb, int n)
{
    int fields = 0;
    int k = 0;

    while (k < n && d->level_init < 128.0f) fields += ref_baseband_sample(d, bb[k++]);
    if (k >= n) return fields;

    const float fs = (float)d->sample_rate_hz;
    const int min_hsync_s = (int)(fs * 2.0e-6f);
    const int vsync_s     = (int)(fs * 13.5e-6f);

    while (k < n) {
        int ev;
        const float lp = d->line_pos;
        const float wrap_at = d->nom_line_samples * 1.06f;
        const int locked = d->hsync_locked && d->sync_thr_locked != 0.0f;
        const int store  = d->line_len >= 0 && d->line_len < 2048;
        const int intpos = lp >= 0.0f && lp < 1048576.0f && lp == (float)(int)lp &&
                           wrap_at > 0.0f && wrap_at < 1048576.0f;
        /* (a switch, not a function-pointer table: no data relocations needed) */
        switch (locked * 4 + store * 2 + intpos) {
        case 0:  k = hot_loop_000(d, bb, k, n, &ev); break;
        case 1:  k = hot_loop_001(d, bb, k, n, &ev); break;
        case 2:  k = hot_loop_010(d, bb, k, n, &ev); break;
        case 3:  k = hot_loop_011(d, bb, k, n, &ev); break;
        case 4:  k = hot_loop_100(d, bb, k, n, &ev); break;
        case 5:  k = hot_loop_101(d, bb, k, n, &ev); break;
        case 6:  k = hot_loop_110(d, bb, k, n, &ev); break;
        default: k = hot_loop_111(d, bb, k, n, &ev); break;
        }
        if (ev == 1) {
            int fd = sync_event(d, min_hsync_s, vsync_s);
            /* rest of sample k, as in the original */
            d->line_pos += 1.0f;
            if (d->since_hsync < 0x40000000) d->since_hsync++;
            if (d->line_pos >= d->nom_line_samples * 1.06f) fd |= wrap_event(d);
            fields += fd;
            k++;
        } else if (ev == 2) {
            fields += wrap_event(d);
            k++;
        }
    }
    return fields;
}

/* Block FM discriminator: cr[]/dt[] hold float cross/dot products on entry,
 * cr[] holds sign * atan2(cross, dot) on return. Same arithmetic as
 * fast_atan2f (n is padded up to a multiple of 4 by the caller's buffers). */
static void atan2_block(float *cr, const float *dt, int n, float sign)
{
    int i = 0;
#ifdef FMC_SIMD
    const fmc_vi absm = { 0x7fffffff, 0x7fffffff, 0x7fffffff, 0x7fffffff };
    const fmc_vf vz = FMC_SPLAT(0.0f), vsign = FMC_SPLAT(sign);
    const fmc_vf c1 = FMC_SPLAT(-0.0464964749f), c2 = FMC_SPLAT(0.15931422f), c3 = FMC_SPLAT(0.327622764f);
    const fmc_vf vhp = FMC_SPLAT(HALF_PI_F), vpi = FMC_SPLAT(PI_F), veps = FMC_SPLAT(1e-12f);
    for (; i < n; i += 4) {
        fmc_vf y = *(const fmc_vf_u *)(cr + i);
        fmc_vf x = *(const fmc_vf_u *)(dt + i);
        fmc_vf ax = (fmc_vf)((fmc_vi)x & absm);
        fmc_vf ay = (fmc_vf)((fmc_vi)y & absm);
        fmc_vi swap = ay > ax;
        fmc_vf mn = FMC_SEL(swap, ax, ay);
        fmc_vf mx = FMC_SEL(swap, ay, ax);
#ifdef FMC_RECIP
        fmc_vf a = mn * fmc_recip(mx);
#else
        fmc_vf a = mn / mx;
#endif
        fmc_vf s = a * a;
        fmc_vf r = ((c1 * s + c2) * s - c3) * s * a + a;
        r = FMC_SEL(swap, vhp - r, r);
        r = FMC_SEL(x < vz, vpi - r, r);
        r = FMC_SEL(y < vz, -r, r);
        r = (fmc_vf)((fmc_vi)r & ~(mx < veps));      /* 0/0 -> 0 (also kills the NaN) */
        *(fmc_vf_u *)(cr + i) = vsign * r;
    }
#else
    for (; i < n; i++) cr[i] = sign * fast_atan2f(cr[i], dt[i]);
#endif
}

#define FMC_PROCESS_BODY                                                        \
    int fields = 0;                                                             \
    int32_t pi = d->prev_i;                                                     \
    int32_t pq = d->prev_q;                                                     \
    const float sign = d->invert_fm ? -1.0f : 1.0f;                             \
    float cr[FMC_BLOCK + 4], dt[FMC_BLOCK + 4];                                 \
    while (count) {                                                             \
        int m = count > FMC_BLOCK ? FMC_BLOCK : (int)count;                     \
        /* first sample pairs with the carried-over previous sample */          \
        {                                                                       \
            int32_t ci = iq[0], cq = iq[1];                                     \
            cr[0] = (float)(pi * cq - pq * ci);                                 \
            dt[0] = (float)(pi * ci + pq * cq);                                 \
        }                                                                       \
        /* no loop-carried dependency: auto-vectorises (ld2 + smull/smlal) */   \
        for (int n = 1; n < m; n++) {                                           \
            int32_t ai = iq[2 * n - 2], aq = iq[2 * n - 1];                     \
            int32_t ci = iq[2 * n],     cq = iq[2 * n + 1];                     \
            cr[n] = (float)(ai * cq - aq * ci);                                 \
            dt[n] = (float)(ai * ci + aq * cq);                                 \
        }                                                                       \
        pi = iq[2 * m - 2];                                                     \
        pq = iq[2 * m - 1];                                                     \
        for (int n = m; n < ((m + 3) & ~3); n++) { cr[n] = 0.0f; dt[n] = 1.0f; }\
        atan2_block(cr, dt, m, sign);                                           \
        fields += run_block(d, cr, m);                                          \
        iq += 2 * m;                                                            \
        count -= (uint32_t)m;                                                   \
    }                                                                           \
    d->prev_i = pi;                                                             \
    d->prev_q = pq;                                                             \
    return fields;

int fm_cvbs_process_i16(fm_cvbs_demod_t *d, const int16_t *iq, uint32_t count)
{
    FMC_PROCESS_BODY
}

int fm_cvbs_process_i8(fm_cvbs_demod_t *d, const int8_t *iq, uint32_t count)
{
    FMC_PROCESS_BODY
}

/* Pre-demodulated signed 8-bit FM baseband from the on-radio discriminator
 * (CMD_FM_DEMOD / CMD_FM_DEMOD_STREAM): one sample per value, no I/Q. Same
 * scale as the reference fm_cvbs_demod.c fm_cvbs_process_bb8. */
int fm_cvbs_process_bb8(fm_cvbs_demod_t *d, const int8_t *bb, uint32_t count)
{
    int fields = 0;
    const float k = (d->invert_fm ? -1.0f : 1.0f) * (0.8f / 127.0f);
    float buf[FMC_BLOCK];
    while (count) {
        int m = count > FMC_BLOCK ? FMC_BLOCK : (int)count;
        for (int n = 0; n < m; n++) buf[n] = k * (float)bb[n];
        fields += run_block(d, buf, m);
        bb += m;
        count -= (uint32_t)m;
    }
    return fields;
}

/* CMD_FM_SIN_STREAM limiter mode (flags bit1): q = 127*c/(|c|+d) is a
 * pseudo-angle of the per-input-sample phase step; phase per output sample is
 * 2*atan(p/(1-|p|)), p = q/127. Index = q + 128 (-128 never sent as data). */
static const float fmc_pa8_rad[256] = {
    -3.141593f, -3.141593f, -3.125720f, -3.109595f, -3.093215f, -3.076575f, -3.059671f, -3.042500f,
    -3.025058f, -3.007341f, -2.989345f, -2.971067f, -2.952503f, -2.933650f, -2.914503f, -2.895061f,
    -2.875320f, -2.855276f, -2.834928f, -2.814271f, -2.793305f, -2.772025f, -2.750431f, -2.728521f,
    -2.706291f, -2.683743f, -2.660873f, -2.637682f, -2.614169f, -2.590334f, -2.566177f, -2.541698f,
    -2.516900f, -2.491782f, -2.466348f, -2.440599f, -2.414539f, -2.388170f, -2.361497f, -2.334523f,
    -2.307254f, -2.279695f, -2.251852f, -2.223731f, -2.195341f, -2.166687f, -2.137780f, -2.108627f,
    -2.079237f, -2.049622f, -2.019791f, -1.989755f, -1.959527f, -1.929117f, -1.898539f, -1.867806f,
    -1.836931f, -1.805927f, -1.774810f, -1.743593f, -1.712292f, -1.680921f, -1.649496f, -1.618032f,
    -1.586544f, -1.555049f, -1.523561f, -1.492097f, -1.460672f, -1.429301f, -1.397999f, -1.366782f,
    -1.335665f, -1.304662f, -1.273787f, -1.243053f, -1.212475f, -1.182066f, -1.151837f, -1.121802f,
    -1.091971f, -1.062355f, -1.032966f, -1.003813f, -0.974905f, -0.946252f, -0.917861f, -0.889741f,
    -0.861898f, -0.834339f, -0.807070f, -0.780096f, -0.753423f, -0.727054f, -0.700993f, -0.675244f,
    -0.649810f, -0.624693f, -0.599894f, -0.575416f, -0.551259f, -0.527424f, -0.503911f, -0.480720f,
    -0.457850f, -0.435301f, -0.413072f, -0.391161f, -0.369567f, -0.348288f, -0.327321f, -0.306665f,
    -0.286316f, -0.266273f, -0.246531f, -0.227089f, -0.207943f, -0.189090f, -0.170526f, -0.152248f,
    -0.134252f, -0.116535f, -0.099092f, -0.081921f, -0.065018f, -0.048378f, -0.031997f, -0.015873f,
    0.000000f, 0.015873f, 0.031997f, 0.048378f, 0.065018f, 0.081921f, 0.099092f, 0.116535f,
    0.134252f, 0.152248f, 0.170526f, 0.189090f, 0.207943f, 0.227089f, 0.246531f, 0.266273f,
    0.286316f, 0.306665f, 0.327321f, 0.348288f, 0.369567f, 0.391161f, 0.413072f, 0.435301f,
    0.457850f, 0.480720f, 0.503911f, 0.527424f, 0.551259f, 0.575416f, 0.599894f, 0.624693f,
    0.649810f, 0.675244f, 0.700993f, 0.727054f, 0.753423f, 0.780096f, 0.807070f, 0.834339f,
    0.861898f, 0.889741f, 0.917861f, 0.946252f, 0.974905f, 1.003813f, 1.032966f, 1.062355f,
    1.091971f, 1.121802f, 1.151837f, 1.182066f, 1.212475f, 1.243053f, 1.273787f, 1.304662f,
    1.335665f, 1.366782f, 1.397999f, 1.429301f, 1.460672f, 1.492097f, 1.523561f, 1.555049f,
    1.586544f, 1.618032f, 1.649496f, 1.680921f, 1.712292f, 1.743593f, 1.774810f, 1.805927f,
    1.836931f, 1.867806f, 1.898539f, 1.929117f, 1.959527f, 1.989755f, 2.019791f, 2.049622f,
    2.079237f, 2.108627f, 2.137780f, 2.166687f, 2.195341f, 2.223731f, 2.251852f, 2.279695f,
    2.307254f, 2.334523f, 2.361497f, 2.388170f, 2.414539f, 2.440599f, 2.466348f, 2.491782f,
    2.516900f, 2.541698f, 2.566177f, 2.590334f, 2.614169f, 2.637682f, 2.660873f, 2.683743f,
    2.706291f, 2.728521f, 2.750431f, 2.772025f, 2.793305f, 2.814271f, 2.834928f, 2.855276f,
    2.875320f, 2.895061f, 2.914503f, 2.933650f, 2.952503f, 2.971067f, 2.989345f, 3.007341f,
    3.025058f, 3.042500f, 3.059671f, 3.076575f, 3.093215f, 3.109595f, 3.125720f, 3.141593f,
};

/* CMD_FM_SIN_STREAM bytes: s = 127*sin(dphi) averaged over the two input
 * samples behind each output sample (7.68 MS/s). Phase per output sample is
 * 2*asin(s/127) radians. -128 marks a gap in the radio stream (ring lap or
 * dropped buffer): restart line phase there like a new burst. */
static const float fmc_sin8_rad[256] = {
    -3.141593f, -3.141593f, -2.890445f, -2.786183f, -2.706018f, -2.638301f, -2.578521f, -2.524368f,
    -2.474467f, -2.427927f, -2.384127f, -2.342615f, -2.303050f, -2.265169f, -2.228760f, -2.193655f,
    -2.159711f, -2.126813f, -2.094861f, -2.063769f, -2.033466f, -2.003888f, -1.974978f, -1.946689f,
    -1.918975f, -1.891799f, -1.865126f, -1.838924f, -1.813165f, -1.787822f, -1.762874f, -1.738297f,
    -1.714072f, -1.690182f, -1.666609f, -1.643338f, -1.620355f, -1.597646f, -1.575198f, -1.553001f,
    -1.531044f, -1.509315f, -1.487807f, -1.466509f, -1.445414f, -1.424513f, -1.403799f, -1.383265f,
    -1.362904f, -1.342709f, -1.322676f, -1.302797f, -1.283068f, -1.263483f, -1.244038f, -1.224727f,
    -1.205546f, -1.186492f, -1.167558f, -1.148743f, -1.130041f, -1.111449f, -1.092965f, -1.074583f,
    -1.056302f, -1.038117f, -1.020027f, -1.002028f, -0.984116f, -0.966291f, -0.948548f, -0.930886f,
    -0.913302f, -0.895794f, -0.878359f, -0.860995f, -0.843700f, -0.826471f, -0.809308f, -0.792208f,
    -0.775168f, -0.758188f, -0.741264f, -0.724396f, -0.707582f, -0.690820f, -0.674109f, -0.657446f,
    -0.640830f, -0.624260f, -0.607735f, -0.591252f, -0.574810f, -0.558408f, -0.542045f, -0.525718f,
    -0.509428f, -0.493172f, -0.476949f, -0.460758f, -0.444598f, -0.428467f, -0.412364f, -0.396289f,
    -0.380239f, -0.364214f, -0.348213f, -0.332235f, -0.316277f, -0.300340f, -0.284422f, -0.268523f,
    -0.252640f, -0.236773f, -0.220921f, -0.205084f, -0.189259f, -0.173446f, -0.157644f, -0.141851f,
    -0.126068f, -0.110292f, -0.094523f, -0.078761f, -0.063003f, -0.047248f, -0.031497f, -0.015748f,
    0.000000f, 0.015748f, 0.031497f, 0.047248f, 0.063003f, 0.078761f, 0.094523f, 0.110292f,
    0.126068f, 0.141851f, 0.157644f, 0.173446f, 0.189259f, 0.205084f, 0.220921f, 0.236773f,
    0.252640f, 0.268523f, 0.284422f, 0.300340f, 0.316277f, 0.332235f, 0.348213f, 0.364214f,
    0.380239f, 0.396289f, 0.412364f, 0.428467f, 0.444598f, 0.460758f, 0.476949f, 0.493172f,
    0.509428f, 0.525718f, 0.542045f, 0.558408f, 0.574810f, 0.591252f, 0.607735f, 0.624260f,
    0.640830f, 0.657446f, 0.674109f, 0.690820f, 0.707582f, 0.724396f, 0.741264f, 0.758188f,
    0.775168f, 0.792208f, 0.809308f, 0.826471f, 0.843700f, 0.860995f, 0.878359f, 0.895794f,
    0.913302f, 0.930886f, 0.948548f, 0.966291f, 0.984116f, 1.002028f, 1.020027f, 1.038117f,
    1.056302f, 1.074583f, 1.092965f, 1.111449f, 1.130041f, 1.148743f, 1.167558f, 1.186492f,
    1.205546f, 1.224727f, 1.244038f, 1.263483f, 1.283068f, 1.302797f, 1.322676f, 1.342709f,
    1.362904f, 1.383265f, 1.403799f, 1.424513f, 1.445414f, 1.466509f, 1.487807f, 1.509315f,
    1.531044f, 1.553001f, 1.575198f, 1.597646f, 1.620355f, 1.643338f, 1.666609f, 1.690182f,
    1.714072f, 1.738297f, 1.762874f, 1.787822f, 1.813165f, 1.838924f, 1.865126f, 1.891799f,
    1.918975f, 1.946689f, 1.974978f, 2.003888f, 2.033466f, 2.063769f, 2.094861f, 2.126813f,
    2.159711f, 2.193655f, 2.228760f, 2.265169f, 2.303050f, 2.342615f, 2.384127f, 2.427927f,
    2.474467f, 2.524368f, 2.578521f, 2.638301f, 2.706018f, 2.786183f, 2.890445f, 3.141593f,
};

static int process_lut8(fm_cvbs_demod_t *d, const int8_t *s, uint32_t count, const float *lut,
                        uint32_t *used)
{
    int fields = 0;
    const uint32_t count0 = count;
    const float sign = d->invert_fm ? -1.0f : 1.0f;
    float buf[FMC_BLOCK];
    while (count) {
        int m = count > FMC_BLOCK ? FMC_BLOCK : (int)count;
        int n = 0, gap = -1;
        /* A gap marker is a pair of -128 bytes (the hook clamps data to
         * -127..127). A lone -128 (older hooks saturating) decodes as 0. */
        for (; n < m; n++) {
            if (s[n] == -128) {
                if (n + 1 < m && s[n + 1] == -128) { gap = n; break; }
                buf[n] = 0.0f;
                continue;
            }
            buf[n] = sign * lut[(uint8_t)(s[n] + 128)];
        }
        if (n > 0) fields += run_block(d, buf, n);
        if (gap >= 0) {
            fm_cvbs_begin_burst(d);
            n += 2;                                /* skip the marker pair */
        }
        s += n;
        count -= (uint32_t)n;
        /* Field-stepped mode: return right after the block that closed a
         * field, so the caller can grab fb before the next field's first
         * lines overwrite its top rows (at most one 512-sample block later). */
        if (used && fields > 0) break;
    }
    if (used) *used = count0 - count;
    return fields;
}

int fm_cvbs_process_sin8(fm_cvbs_demod_t *d, const int8_t *s, uint32_t count)
{
    return process_lut8(d, s, count, fmc_sin8_rad, 0);
}

int fm_cvbs_process_pa8(fm_cvbs_demod_t *d, const int8_t *s, uint32_t count)
{
    return process_lut8(d, s, count, fmc_pa8_rad, 0);
}

int fm_cvbs_step_sin8(fm_cvbs_demod_t *d, const int8_t *s, uint32_t count, uint32_t *used)
{
    return process_lut8(d, s, count, fmc_sin8_rad, used);
}

int fm_cvbs_step_pa8(fm_cvbs_demod_t *d, const int8_t *s, uint32_t count, uint32_t *used)
{
    return process_lut8(d, s, count, fmc_pa8_rad, used);
}

void fm_cvbs_blit_640x360(const fm_cvbs_demod_t *d, uint32_t *dst_argb, int dst_stride_px)
{
    int src_h = d->out_h > 0 ? d->out_h : 240;
    for (int y = 0; y < 360; y++) {
        int sy = (y * src_h) / 360;
        if (sy >= src_h) sy = src_h - 1;
        const uint32_t *src = &d->fb[sy * CVBS_OUT_W];
        uint32_t *dst = &dst_argb[y * dst_stride_px];
        /* Scanline missed this burst (lost H-sync): rebuild it from the nearest
         * rows that did decode, if both are within 24 rows. Wider gaps (part of the field
         * outside the capture) keep the previous field's row instead. */
        if (!d->line_ok[sy]) {
            int above = -1, below = -1;
            for (int s = sy - 1; s >= 0 && sy - s <= 24; s--)
                if (d->line_ok[s]) { above = s; break; }
            for (int s = sy + 1; s < src_h && s - sy <= 24; s++)
                if (d->line_ok[s]) { below = s; break; }
            if (above >= 0 && below >= 0) {
                const uint32_t *ra = &d->fb[above * CVBS_OUT_W];
                const uint32_t *rb = &d->fb[below * CVBS_OUT_W];
                uint32_t da = (uint32_t)(sy - above), db = (uint32_t)(below - sy), dt = da + db;
                for (int x = 0; x < CVBS_OUT_W; x++) {
                    uint32_t a = ra[x], b = rb[x];
                    uint32_t r = (((a >> 16) & 0xffu) * db + ((b >> 16) & 0xffu) * da) / dt;
                    uint32_t g = (((a >> 8) & 0xffu) * db + ((b >> 8) & 0xffu) * da) / dt;
                    uint32_t bl = ((a & 0xffu) * db + (b & 0xffu) * da) / dt;
                    dst[x] = 0xff000000u | (r << 16) | (g << 8) | bl;
                }
                continue;
            }
            /* Next to the field edge there is only one side to copy from. */
            if (above >= 0 && (sy - above <= 2 || sy + 24 >= src_h)) src = &d->fb[above * CVBS_OUT_W];
            else if (below >= 0 && (below - sy <= 2 || sy < 24)) src = &d->fb[below * CVBS_OUT_W];
            /* The last active row is almost never decoded (end of field):
             * never leave it as the black it was initialised to. */
            else if (sy == src_h - 1 && sy > 0) src = &d->fb[(sy - 1) * CVBS_OUT_W];
        }
        for (int x = 0; x < CVBS_OUT_W; x++) {
            dst[x] = src[x];
        }
    }
}
