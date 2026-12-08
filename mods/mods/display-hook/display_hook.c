/*
 * mod_display_hook — pass-through interposition of the N3 display push
 * (original MIT code).
 *
 * E420Z's hook_overlay.so exports duss_hal_display_push_frame and forwards to
 * the real function via dlsym(RTLD_NEXT). Their PC→goggles notes say the
 * extra_blending sink can stall in the fork child without that interposition.
 * This mod provides the same documented behaviour with our own code: it never
 * suppresses a frame, it only counts and forwards.
 *
 * Load it with LD_PRELOAD *before* pc_display.so (or via install_mods.py,
 * which preloads INTERPOSING_MODS).
 */
#define _GNU_SOURCE
#include <stdint.h>
#include <stddef.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <dlfcn.h>

#include "../../api.h"

#define DH_STATE "/data/local/tmp/odji/display-hook.state"
#define DH_LOG   "/data/local/tmp/odji/display-hook.log"

typedef int (*dh_push_fn)(void *, int, void *);

static dh_push_fn g_real;
static volatile unsigned long g_pushes;
static void (*g_pre_push)(void);
static void *g_last_handle;
static int g_last_plane;
static void *g_last_buf;
static volatile int g_have_args;

/* The overlay panel registers here so it can redraw the window immediately
 * before the real push (E420Z's paint/n3menu design), which removes the
 * compositor-overwrite flicker. */
__attribute__((visibility("default")))
void odji_display_hook_set_pre_push(void (*cb)(void))
{
    g_pre_push = cb;
}

/* Analog video owns the screen: while the overlay keeps this heartbeat fresh,
 * the UI's own pushes (wallpaper, stock widgets) are recorded but not shown,
 * and only the overlay's repush (video already copied in) reaches the panel.
 * That removes the wallpaper flashing between video frames. The heartbeat
 * expires after 250 ms, so if the overlay stops or crashes the stock UI is
 * back on screen by itself. */
#include <time.h>
static volatile long g_vid_hb_ms;
static volatile unsigned long g_held, g_fwd_live_gap; /* diagnostics */
static volatile long g_last_hb_set;
static long dh_now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (long)ts.tv_sec * 1000L + ts.tv_nsec / 1000000L;
}
__attribute__((visibility("default")))
void odji_display_hook_video_heartbeat(int live)
{
    long now = dh_now_ms();
    if (live && g_last_hb_set && (g_vid_hb_ms == 0 || now - g_last_hb_set >= 250))
        g_fwd_live_gap++; /* video was live, lapsed, came back */
    g_vid_hb_ms = live ? now : 0;
    if (live) g_last_hb_set = now;
}
static int dh_video_owns(void)
{
    long hb = g_vid_hb_ms;
    /* Never hold the UI until one real push has given us a buffer to
     * repush into; otherwise the screen would stay on its last stock frame. */
    return g_have_args && hb != 0 && dh_now_ms() - hb < 250;
}

/* Pure helper for the host test: forward one call and count it. */
int dh_forward(dh_push_fn real, void *h, int plane, void *buf,
               volatile unsigned long *count)
{
    if (count) (*count)++;
    if (!real) return 0;
    return real(h, plane, buf);
}

/* Exported interposition. Default visibility is required because the build
 * uses -fvisibility=hidden. */
__attribute__((visibility("default")))
int duss_hal_display_push_frame(void *display_handle, int plane_id,
                                void *frame_buf)
{
    if (dh_video_owns()) {
        /* Hold the UI's render thread here while video owns the screen.
         * Returning (even paced at 60 Hz) let it keep drawing wallpaper into
         * the buffers, including the one being shown, so it still flashed.
         * Parked here it draws nothing. Capped at 2 s per call so a stuck
         * heartbeat can never wedge the UI; when video stops the push goes
         * through normally. The repush target is deliberately not updated
         * while held: it stays the last buffer the UI finished before video
         * took over, which the overlay fills with video. */
        g_pushes++;
        g_held++;
        long t0 = dh_now_ms();
        while (dh_video_owns() && dh_now_ms() - t0 < 2000) usleep(16000);
        if (dh_video_owns()) return 0;
    }
    g_last_handle = display_handle;
    g_last_plane = plane_id;
    g_last_buf = frame_buf;
    g_have_args = 1;
    if (g_pre_push) g_pre_push();
    int rc = dh_forward(g_real, display_handle, plane_id, frame_buf, &g_pushes);
    if (g_real && rc == 0) odji_health_frame();
    return rc;
}

/* Re-present the last frame after the overlay blitted into its buffer. The
 * stock UI can be static and stop pushing; this asks the display engine to
 * push the same buffer again so the window becomes visible. */
__attribute__((visibility("default")))
int odji_display_hook_repush(void)
{
    if (!g_have_args || !g_real) return -1;
    int rc = g_real(g_last_handle, g_last_plane, g_last_buf);
    if (rc == 0) odji_health_frame();
    return rc;
}

#ifndef ODJI_DISPLAY_HOOK_TEST
/* ---- Diagnostic pass-through tracing of the other display HAL calls ----
 * Finds what the stock UI's screen saver uses (it does not go through
 * push_frame). All aarch64 integer/pointer args are in x0..x7, so forwarding
 * eight u64 values is transparent for these C functions. Logs the first 200
 * calls of each kind with a monotonic timestamp; never changes behaviour. */
typedef long (*dh_gen_fn)(unsigned long, unsigned long, unsigned long, unsigned long,
                          unsigned long, unsigned long, unsigned long, unsigned long);
static void dh_trace_log(const char *name, long rc, unsigned long a0, unsigned long a1,
                         unsigned long a2, unsigned long a3, unsigned long a4)
{
    FILE *f = fopen("/data/local/tmp/odji/display-trace.log", "a");
    if (!f) return;
    fprintf(f, "%ld %s(%lx,%lx,%lx,%lx,%lx)=%ld\n", dh_now_ms(), name, a0, a1, a2, a3, a4, rc);
    fclose(f);
}
/* The real pointer is resolved in a constructor so the first traced call
 * makes no dlsym call (which could clobber FP argument registers) before
 * forwarding. */
#define DH_TRACE(fname)                                                                \
    static dh_gen_fn g_r_##fname;                                                      \
    __attribute__((constructor)) static void dh_init_##fname(void)                     \
    { g_r_##fname = (dh_gen_fn)dlsym(RTLD_NEXT, #fname); }                             \
    __attribute__((visibility("default")))                                             \
    long fname(unsigned long a0, unsigned long a1, unsigned long a2, unsigned long a3, \
               unsigned long a4, unsigned long a5, unsigned long a6, unsigned long a7) \
    {                                                                                  \
        dh_gen_fn real = g_r_##fname;                                                  \
        static int n;                                                                  \
        if (!real) real = g_r_##fname = (dh_gen_fn)dlsym(RTLD_NEXT, #fname);           \
        long rc = real ? real(a0, a1, a2, a3, a4, a5, a6, a7) : -1;                    \
        if (n < 200) { n++; dh_trace_log(#fname, rc, a0, a1, a2, a3, a4); }            \
        return rc;                                                                     \
    }
DH_TRACE(duss_hal_display_plane_blending_set)
DH_TRACE(duss_hal_display_plane_crop_set)
DH_TRACE(duss_hal_display_plane_scale_set)
DH_TRACE(duss_hal_display_aquire_plane)
DH_TRACE(duss_hal_display_release_plane)
DH_TRACE(duss_hal_display_output_src_set)
DH_TRACE(duss_hal_display_port_enable)
DH_TRACE(duss_hal_display_rotate_set)
DH_TRACE(duss_hal_display_timing_set)
/* Idle-state gate. Seen on device: 30 s after the last input the idle manager
 * calls OnSetState(this, 1, ...) on both the Mx and Du objects and the screen
 * saver dialog opens (loadNextBitmap every 30 s). State 1 = screen saver.
 * While analog video compositing is enabled (video-on flag) the transition to
 * state 1 is dropped, so the UI stays in its active state under the video.
 * Every other state change (sleep, suspend, alarm, overheat...) passes
 * through untouched, as does everything when video-on is absent. */
#define DH_STATE_GATE(fname)                                                           \
    static dh_gen_fn g_r_##fname;                                                      \
    __attribute__((constructor)) static void dh_init_##fname(void)                     \
    { g_r_##fname = (dh_gen_fn)dlsym(RTLD_NEXT, #fname); }                             \
    __attribute__((visibility("default")))                                             \
    long fname(unsigned long a0, unsigned long a1, unsigned long a2, unsigned long a3, \
               unsigned long a4, unsigned long a5, unsigned long a6, unsigned long a7) \
    {                                                                                  \
        dh_gen_fn real = g_r_##fname;                                                  \
        if (!real) real = g_r_##fname = (dh_gen_fn)dlsym(RTLD_NEXT, #fname);           \
        if ((a1 & 0xffffffffUL) == 1UL &&                                              \
            access("/data/local/tmp/odji/video-on", F_OK) == 0) {                      \
            dh_trace_log(#fname " BLOCKED screen-saver", 0, a0, a1, a2, a3, 0);        \
            return 0;                                                                  \
        }                                                                              \
        long rc = real ? real(a0, a1, a2, a3, a4, a5, a6, a7) : 0;                     \
        dh_trace_log(#fname, rc, a0, a1, a2, a3, 0);                                   \
        return rc;                                                                     \
    }
/* Idle-manager / screen-saver calls in libew_gls.so (PLT-bound, so these
 * pass-through wrappers see them): logged to learn the state numbering. */
DH_STATE_GATE(MxPowerManagementIdleManager_OnSetState)
/* Screen-saver timeout override. The stock UI calls this with the user's
 * screen-saver delay in ms (seen: 0x7530 = 30 s) at start-up and on changes.
 * While analog video compositing is enabled (the video-on flag), the
 * delay is raised to 24 h so the screen saver never covers analog video; the
 * call is otherwise passed through untouched, and a power cycle (stock UI,
 * no mods) uses the normal setting. */
static dh_gen_fn g_r_sst;
__attribute__((constructor)) static void dh_init_sst(void)
{ g_r_sst = (dh_gen_fn)dlsym(RTLD_NEXT, "MxPowerManagementIdleManager_OnSetScreenSaverTimeout"); }
__attribute__((visibility("default")))
long MxPowerManagementIdleManager_OnSetScreenSaverTimeout(
    unsigned long a0, unsigned long a1, unsigned long a2, unsigned long a3,
    unsigned long a4, unsigned long a5, unsigned long a6, unsigned long a7)
{
    dh_gen_fn real = g_r_sst;
    if (!real) real = g_r_sst = (dh_gen_fn)dlsym(RTLD_NEXT,
                                   "MxPowerManagementIdleManager_OnSetScreenSaverTimeout");
    unsigned long req = a1;
    if (access("/data/local/tmp/odji/video-on", F_OK) == 0 && (a1 & 0xffffffffUL) != 0)
        a1 = 86400000UL; /* 24 h */
    long rc = real ? real(a0, a1, a2, a3, a4, a5, a6, a7) : 0;
    dh_trace_log("ScreenSaverTimeout(req->set)", rc, req, a1, 0, 0, 0);
    return rc;
}
DH_TRACE(MxPowerManagementIdleManager_Wake)
DH_TRACE(MxPowerManagementIdleManager_Tick)
DH_TRACE(MxPowerManagementIdleManager_EnterBusy)
DH_TRACE(MxPowerManagementIdleManager_RetireBusy)
DH_STATE_GATE(DuPowerManagementIdleManager_OnSetState)
DH_TRACE(DuPowerManagementIdleManager_EnterBusy)
DH_TRACE(DuPowerManagementIdleManager_RetireBusy)
DH_TRACE(DuScreenSaverDialog__Init)
DH_TRACE(DuScreenSaverDialog_loadNextBitmap)

/* ---- Keep the stock screen saver away while analog video owns the screen ----
 * The UI's idle manager (libew_gls.so, Embedded Wizard) advances its screen
 * saver / sleep timers from onTick, called through the PLT, so it can be
 * interposed. While the video heartbeat is fresh the tick is swallowed (the
 * idle clock stands still, as it does in DJI's own live view); otherwise it is
 * forwarded unchanged. Counts are written to the state file. */
static volatile unsigned long g_tick_fwd, g_tick_held;
#define DH_IDLE_GATE(fname)                                                            \
    static dh_gen_fn g_r_##fname;                                                      \
    __attribute__((constructor)) static void dh_init_##fname(void)                     \
    { g_r_##fname = (dh_gen_fn)dlsym(RTLD_NEXT, #fname); }                             \
    __attribute__((visibility("default")))                                             \
    long fname(unsigned long a0, unsigned long a1, unsigned long a2, unsigned long a3, \
               unsigned long a4, unsigned long a5, unsigned long a6, unsigned long a7) \
    {                                                                                  \
        dh_gen_fn real = g_r_##fname;                                                  \
        if (!real) real = g_r_##fname = (dh_gen_fn)dlsym(RTLD_NEXT, #fname);           \
        if (dh_video_owns()) { g_tick_held++; return 0; }                              \
        g_tick_fwd++;                                                                  \
        return real ? real(a0, a1, a2, a3, a4, a5, a6, a7) : 0;                        \
    }
DH_IDLE_GATE(MxPowerManagementIdleManager_onTick)
DH_IDLE_GATE(DuPowerManagementIdleManager_onTick)
#endif
#ifndef ODJI_DISPLAY_HOOK_TEST
static void dh_log(const char *fmt, ...)
{
    va_list ap;
    FILE *f = fopen(DH_LOG, "a");
    if (!f) return;
    va_start(ap, fmt);
    vfprintf(f, fmt, ap);
    va_end(ap);
    fputc('\n', f);
    fclose(f);
}

static int dh_is_ui(void)
{
    char comm[32] = {0};
    FILE *f = fopen("/proc/self/comm", "r");
    if (!f) return 0;
    if (!fgets(comm, sizeof comm, f)) comm[0] = '\0';
    fclose(f);
    return strstr(comm, "dji_glasses") != NULL;
}

static void dh_write_state(void)
{
    FILE *f = fopen(DH_STATE, "w");
    if (!f) return;
    fprintf(f, "pushes=%lu held=%lu relive=%lu owns=%d args=%d tick_fwd=%lu tick_held=%lu real=%p\n",
            g_pushes, g_held, g_fwd_live_gap, dh_video_owns(), g_have_args, g_tick_fwd, g_tick_held,
            (void *)g_real);
    fclose(f);
}

#include <pthread.h>

static volatile int g_run;
static pthread_t g_thread;

static void *dh_worker(void *arg)
{
    (void)arg;
    for (int i = 0; i < 150 && g_run && !g_real; i++) {
        g_real = (dh_push_fn)dlsym(RTLD_NEXT, "duss_hal_display_push_frame");
        if (g_real) {
            dh_log("real push_frame=%p", (void *)g_real);
            break;
        }
        usleep(200 * 1000);
    }
    if (!g_real) dh_log("real push_frame not found via RTLD_NEXT");
    while (g_run) {
        dh_write_state();
        usleep(1000 * 1000);
    }
    return NULL;
}

static int dh_start(void)
{
    if (g_run) return 0;
    g_run = 1;
    if (!g_real)
        g_real = (dh_push_fn)dlsym(RTLD_NEXT, "duss_hal_display_push_frame");
    dh_log("init: ui=%d real=%p", dh_is_ui(), (void *)g_real);
    if (pthread_create(&g_thread, NULL, dh_worker, NULL) != 0) {
        dh_log("pthread_create failed");
        g_run = 0;
        return 1;
    }
    return 0;
}

static void dh_stop(void)
{
    if (!g_run) return;
    g_run = 0;
    pthread_join(g_thread, NULL);
}

static int mod_init(void) { return dh_start(); }
static void mod_exit(void) { dh_stop(); }

static int mod_register_menu(const char *label, odji_menu_cb cb, void *ud)
{
    (void)cb;
    (void)ud;
    dh_log("menu register requested (%s)", label ? label : "?");
    return 0;
}

static const odji_mod_t MOD = {
    .name = "display-hook",
    .version = "0.1.0",
    .api_version = ODJI_MOD_API_VERSION,
    .init = mod_init,
    .exit = mod_exit,
    .register_menu = mod_register_menu,
};

ODJI_MOD_API_EXPORT const odji_mod_t *odji_mod_entry(void)
{
    return &MOD;
}

__attribute__((constructor)) static void dh_ctor(void)
{
    /* Resolve early; the worker retries if libdisp_eng.so is not mapped yet. */
    g_real = (dh_push_fn)dlsym(RTLD_NEXT, "duss_hal_display_push_frame");
    if (dh_is_ui()) dh_log("loaded: real=%p", (void *)g_real);
    const char *a = getenv("ODJI_DISPLAY_AUTOSTART");
    if (a && a[0] == '1') dh_start();
}

ODJI_MOD_API_EXPORT int natartos_mod_init(void *(*loader_dlsym)(void *,
                                                               const char *))
{
    (void)loader_dlsym;
    return dh_start();
}

#endif /* !ODJI_DISPLAY_HOOK_TEST */
