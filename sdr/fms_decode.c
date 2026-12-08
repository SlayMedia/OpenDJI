/* fms_decode: offline decode of a CMD_FM_SIN_STREAM capture (int8, 127*sin(dphi)
 * per output sample at 7.68 MS/s). Maps through asin to FM-S8 phase codes
 * (127 == pi per output sample) and runs the daemon's fm_cvbs decoder.
 * Prints fields per 100 ms window and writes every Nth completed field as PPM.
 *   fms_decode <in.s8> <out_prefix> [rate=7680000] [every=10] [mode=asin|raw]
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <math.h>
#include "fm_cvbs_demod_fast.h"

static int write_ppm(const char *path, const fm_cvbs_demod_t *d)
{
    FILE *f = fopen(path, "wb");
    if (!f) return -1;
    int h = d->out_h > 0 ? d->out_h : 240;
    fprintf(f, "P6\n640 %d\n255\n", h);
    for (int y = 0; y < h; y++)
        for (int x = 0; x < 640; x++) {
            uint32_t p = d->fb[y * 640 + x];
            uint8_t rgb[3] = { (uint8_t)(p >> 16), (uint8_t)(p >> 8), (uint8_t)p };
            fwrite(rgb, 1, 3, f);
        }
    fclose(f);
    return 0;
}

int main(int argc, char **argv)
{
    if (argc < 3) { fprintf(stderr, "usage\n"); return 2; }
    FILE *f = fopen(argv[1], "rb");
    if (!f) return 1;
    fseek(f, 0, SEEK_END); long n = ftell(f); rewind(f);
    int8_t *in = malloc((size_t)n), *ph = malloc((size_t)n);
    if (fread(in, 1, (size_t)n, f) != (size_t)n) return 1;
    fclose(f);
    uint32_t rate = argc > 3 ? (uint32_t)strtoul(argv[3], 0, 0) : 7680000u;
    int every = argc > 4 ? atoi(argv[4]) : 10;
    int raw = argc > 5 && !strcmp(argv[5], "raw");
    int8_t lut[256];
    for (int s = -128; s < 128; s++) {
        double v = s / 127.0; if (v > 1) v = 1; if (v < -1) v = -1;
        double p = 2.0 * asin(v) * 127.0 / M_PI;   /* two input samples per output */
        if (p > 127) p = 127; if (p < -127) p = -127;
        lut[s + 128] = (int8_t)lrint(p);
    }
    long markers = 0;
    for (long k = 0; k < n; k++) {
        if (in[k] == -128) { markers++; ph[k] = 0; continue; }
        ph[k] = raw ? in[k] : lut[in[k] + 128];
    }
    fm_cvbs_demod_t *d = calloc(1, sizeof(*d));
    fm_cvbs_init(d, rate, 1);
    long win = rate / 10, total_fields = 0, saved = 0;
    int nwin = 0;
    printf("samples=%ld (%.2f s) markers=%ld\n", n, (double)n / rate, markers);
    for (long off = 0; off < n; off += win) {
        long len = (off + win <= n) ? win : n - off;
        int fields = 0;
        for (long c = 0; c < len; c += 4096) {
            long l = (c + 4096 <= len) ? 4096 : len - c;
            int fr = (argc > 5 && !strcmp(argv[5], "pa")) ? fm_cvbs_process_pa8(d, in + off + c, (uint32_t)l) : fm_cvbs_process_sin8(d, in + off + c, (uint32_t)l);
            if (fr > 0) { static unsigned hp; unsigned L = (d->hsync_count - hp) / (unsigned)fr; hp = d->hsync_count; fprintf(stderr, "%u ", L); }
            for (int i = 0; i < fr; i++) {
                total_fields++;
                if (every > 0 && (total_fields % every) == 0 && saved < 60) {
                    char path[512];
                    snprintf(path, sizeof path, "%s_%04ld.ppm", argv[2], total_fields);
                    write_ppm(path, d);
                    saved++;
                }
            }
            fields += fr;
        }
        printf("%s%d", nwin ? "," : "fields/100ms: ", fields);
        nwin++;
    }
    printf("\ntotal_fields=%ld fields_per_s=%.1f hsync=%u vsync=%u color=%d\n",
           total_fields, total_fields * (double)rate / n, d->hsync_count, d->vsync_count, d->color_locked);
    return 0;
}
