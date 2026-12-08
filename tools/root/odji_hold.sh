#!/system/bin/sh
# odji_hold.sh — on-device foreground hold for dji_glasses with LD_PRELOAD.
#
# Runs in an adb shell, stops the stock dji_glasses service, and restarts
# the binary with LD_PRELOAD pointing to the ODJI loader + mods.  If the
# process exits, it restarts (crash guard in the loader limits this).
# When THIS script is killed (adb disconnect, Ctrl-C, explicit kill) the
# nohup'd dji_glasses stays alive — no special cleanup needed.
#
# Usage (from host):
#   adb shell sh /data/local/tmp/odji/odji_hold.sh
#
# The script expects to be pushed to /data/local/tmp/odji/ alongside
# the loader and mods.  It reads its config from the same directory.
#
# Safety:
#   - RAM-only: nothing written to /system or /vendor
#   - power-cycle always recovers stock behavior
#   - crash guard (in loader.c): 5 unclean boots in 120s => DISABLED
#   - kill switch: touch /data/local/tmp/odji/DISABLED
#   - dji_glasses is the EXACT stock binary, only the environment differs

set -u

ODJI_DIR="/data/local/tmp/odji"
MODS_DIR="$ODJI_DIR/mods"
EXE="/system/bin/dji_glasses"
LOG="$ODJI_DIR/hold.log"
MAX_RESTARTS=5
RESTART_WINDOW=120

log() {
    echo "[hold] $(date '+%H:%M:%S') $*" >> "$LOG"
    echo "[hold] $*"
}

die() {
    log "FATAL: $*"
    exit 1
}

# Verify we are root
id_out="$(id)"
case "$id_out" in
    *uid=0*) ;;
    *) die "not root: $id_out" ;;
esac

# Check kill switch
if [ -f "$ODJI_DIR/DISABLED" ]; then
    die "kill switch set ($ODJI_DIR/DISABLED exists). Remove it to re-enable."
fi

# Check that the loader exists
LOADER="$ODJI_DIR/libodji_loader.so"
if [ ! -f "$LOADER" ]; then
    LOADER="$MODS_DIR/libodji_loader.so"
fi
if [ ! -f "$LOADER" ]; then
    die "loader not found at $ODJI_DIR/ or $MODS_DIR/"
fi

# Build LD_PRELOAD list: loader first, then any preload mods
PRELOAD="$LOADER"
if [ -f "$ODJI_DIR/preload.list" ]; then
    extra="$(cat "$ODJI_DIR/preload.list" 2>/dev/null)"
    if [ -n "$extra" ]; then
        PRELOAD="$LOADER:$extra"
    fi
fi

log "starting hold loop"
log "  exe=$EXE"
log "  LD_PRELOAD=$PRELOAD"
log "  ODJI_MODS_DIR=$MODS_DIR"

# Auto-activate the analog overlay on injection — under su:s0 the stock
# menu has no DCS input, but the overlay reads evdev directly.
# Long-press BACK (>1.2s) toggles it on/off via sdr-view.
touch "$ODJI_DIR/analog-on" 2>/dev/null || true
log "analog-on flag set (overlay auto-activates)"

restart_count=0
window_start="$(date +%s)"

while true; do
    # Check kill switch each iteration
    if [ -f "$ODJI_DIR/DISABLED" ]; then
        log "kill switch set — restoring stock UI and exiting"
        setprop dji.glasses_service 1 2>/dev/null || true
        exit 0
    fi

    # Crash guard: too many restarts in the window
    now="$(date +%s)"
    elapsed=$((now - window_start))
    if [ "$elapsed" -gt "$RESTART_WINDOW" ]; then
        restart_count=0
        window_start="$now"
    fi
    if [ "$restart_count" -ge "$MAX_RESTARTS" ]; then
        log "crash guard: $MAX_RESTARTS restarts in ${RESTART_WINDOW}s — restoring stock"
        touch "$ODJI_DIR/DISABLED"
        setprop dji.glasses_service 1 2>/dev/null || true
        exit 1
    fi

    # Stop any running dji_glasses (init service or stale inject)
    setprop ctl.stop dji_glasses 2>/dev/null || setprop dji.glasses_service 0 2>/dev/null || true
    p="$(pidof dji_glasses 2>/dev/null || true)"
    if [ -n "$p" ]; then
        kill "$p" 2>/dev/null || true
        sleep 1
        p="$(pidof dji_glasses 2>/dev/null || true)"
        if [ -n "$p" ]; then
            kill -9 "$p" 2>/dev/null || true
            sleep 0.5
        fi
    fi

    log "launching dji_glasses (attempt $((restart_count + 1)))"

    # Launch with LD_PRELOAD — setsid + double-fork so it survives if the
    # ADB session is killed (fw 1600 kills bg shells within ~3s).
    ODJI_MODS_DIR="$MODS_DIR" LD_PRELOAD="$PRELOAD" \
        setsid "$EXE" -g -f >>"$ODJI_DIR/ui.log" 2>&1 &
    child=$!

    # Wait for the process, checking periodically
    sleep 2
    if ! kill -0 "$child" 2>/dev/null; then
        # On fw 1600, setsid bg child can get reaped — check if dji_glasses
        # is running under a different pid (re-parented to init)
        p="$(pidof dji_glasses 2>/dev/null || true)"
        if [ -n "$p" ]; then
            child="$p"
            log "dji_glasses re-parented (pid=$child)"
        else
            log "dji_glasses exited immediately (check ui.log)"
            restart_count=$((restart_count + 1))
            sleep 2
            continue
        fi
    fi

    log "dji_glasses running (pid=$child)"

    # Hold: wait for the child to exit
    while kill -0 "$child" 2>/dev/null; do
        sleep 5
        # Re-check kill switch while running
        if [ -f "$ODJI_DIR/DISABLED" ]; then
            log "kill switch set while running — stopping"
            kill "$child" 2>/dev/null || true
            sleep 1
            setprop dji.glasses_service 1 2>/dev/null || true
            exit 0
        fi
    done

    wait "$child" 2>/dev/null || true
    log "dji_glasses exited — restarting in 3s..."
    restart_count=$((restart_count + 1))
    sleep 3
done
