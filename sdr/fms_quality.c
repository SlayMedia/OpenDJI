/* fms_quality: decode a CMD_FM_SIN_STREAM capture (limiter encoding) field by
 * field like the daemon (step API + H-sync gate) and score each shown field by
 * vertical roughness: mean |Y(row) - Y(row-1)| over the active picture. Lower
 * is smoother (torn / noise rows raise it). Optional PPM dumps of shown fields.
 *   fms_quality <cap> [dump_prefix] [every]
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include "fm_cvbs_demod_fast.h"

static double roughness(const fm_cvbs_demod_t *d)
{
    int h = d->out_h > 0 ? d->out_h : 240;
    double acc = 0; long n = 0;
    for (int y = 1; y < h; y++) {
        const uint32_t *a = &d->fb[(y - 1) * 640], *b = &d->fb[y * 640];
        for (int x = 16; x < 624; x += 2) {
            int ya = ((a[x] >> 16 & 255) * 77 + (a[x] >> 8 & 255) * 150 + (a[x] & 255) * 29) >> 8;
            int yb = ((b[x] >> 16 & 255) * 77 + (b[x] >> 8 & 255) * 150 + (b[x] & 255) * 29) >> 8;
            acc += abs(ya - yb); n++;
        }
    }
    return acc / (double)n;
}

static void dump(const char *path, const fm_cvbs_demod_t *d)
{
    FILE *f = fopen(path, "wb");
    if (!f) return;
    int h = d->out_h > 0 ? d->out_h : 240;
    fprintf(f, "P6\n640 %d\n255\n", h);
    for (int i = 0; i < 640 * h; i++) {
        uint32_t p = d->fb[i];
        uint8_t rgb[3] = { (uint8_t)(p >> 16), (uint8_t)(p >> 8), (uint8_t)p };
        fwrite(rgb, 1, 3, f);
    }
    fclose(f);
}

int main(int argc, char **argv)
{
    if (argc < 2) return 2;
    FILE *f = fopen(argv[1], "rb");
    if (!f) return 1;
    fseek(f, 0, SEEK_END); long n = ftell(f); rewind(f);
    int8_t *in = malloc((size_t)n);
    if (fread(in, 1, (size_t)n, f) != (size_t)n) return 1;
    fclose(f);
    const char *pre = argc > 2 ? argv[2] : NULL;
    int every = argc > 3 ? atoi(argv[3]) : 10;
    fm_cvbs_demod_t *d = calloc(1, sizeof(*d));
    fm_cvbs_init(d, 7680000, 1);
    uint32_t h0 = d->hsync_count;
    long fields = 0, good = 0; double rsum = 0, rmax = 0;
    for (long off = 0; off < n; off += 61440) {
        uint32_t left = (uint32_t)((off + 61440 <= n) ? 61440 : n - off);
        const int8_t *s = in + off;
        while (left) {
            uint32_t used = 0;
            int fr = fm_cvbs_step_pa8(d, s, left, &used);
            if (!used) used = left;
            s += used; left -= used;
            if (fr <= 0) continue;
            uint32_t lines = d->hsync_count - h0; h0 = d->hsync_count;
            fields += fr;
            if (lines < 150u * (uint32_t)fr) continue;
            good++;
            double r = roughness(d);
            rsum += r; if (r > rmax) rmax = r;
            if (pre && every > 0 && good % every == 0 && good / every <= 12) {
                char p[256]; snprintf(p, sizeof p, "%s_%03ld.ppm", pre, good);
                dump(p, d);
            }
        }
    }
    printf("fields=%ld good=%ld rough_mean=%.2f rough_max=%.2f\n", fields, good,
           good ? rsum / good : 0, rmax);
    return 0;
}
