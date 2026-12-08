#!/system/bin/sh
# odji_run.sh — on-device launcher + watchdog for the analog SDR daemon.
#
# Runs entirely on the goggles (no PC): once the Sparrow2 AP hook is loaded,
# this starts s2_sdr_daemon, tunes it, and (in `watch` mode) restarts it if it
# ever exits. It does NOT bring up the radio — that still needs the host-side
# s2_ap_bringup.py once per power cycle — so if the hook is not answering it
# says so and stops rather than spinning.
#
# Usage (adb shell, or any on-device shell):
#   sh odji_run.sh start [BAND CH FREQ]   # default R 8 5917
#   sh odji_run.sh stop
#   sh odji_run.sh status
#   sh odji_run.sh watch [BAND CH FREQ]   # start, then keep it alive (foreground)

D=/data/local/tmp/odji
BIN=/data/local/tmp/s2_sdr_daemon
CTL=/data/local/tmp/s2_usb3_ctl.r
CMD=$D/analog.cmd
LOG=$D/sdr-daemon.log
cd $D 2>/dev/null || { echo "no $D"; exit 1; }

BAND=${2:-R}; CH=${3:-8}; FREQ=${4:-5917}

daemon_up() { pidof s2_sdr_daemon >/dev/null 2>&1; }

# The daemon owns the USB bulk interface, so a standalone ping only works when
# the daemon is down. While it is up, the live fms log line is the health sign.
hook_alive() {
    if daemon_up; then
        grep -q "fms: b" $LOG 2>/dev/null
    else
        for t in 1 2 3; do
            $CTL ping 2>/dev/null | grep -q PONG && return 0
            sleep 1
        done
        return 1
    fi
}

# Only ever stop with a clean "quit": the daemon finishes any in-flight USB
# transfer on quit so the hook's bulk endpoint survives. A hard kill wedges
# that endpoint (bulk OUT then times out, rc=-110) and only a full host-side
# s2_ap_bringup.py clears it — so this never kills.
do_stop() {
    daemon_up || { echo "daemon not running"; return 0; }
    echo quit >> $CMD
    i=0
    while daemon_up && [ $i -lt 40 ]; do sleep 1; i=$((i+1)); done
    if daemon_up; then
        echo "WARNING: daemon ignored quit and is still running (pid $(pidof s2_sdr_daemon))."
        echo "Not killing it: a hard kill would wedge the hook and force a host bring-up."
        return 1
    fi
    echo "stopped"
}

do_start() {
    if ! hook_alive; then
        echo "hook not answering (run s2_ap_bringup.py from host once per boot)"
        return 1
    fi
    daemon_up && { echo "already running (pid $(pidof s2_sdr_daemon))"; return 0; }
    [ -x $BIN ] || chmod 755 $BIN 2>/dev/null
    nohup $BIN --daemon >$LOG 2>&1 </dev/null &
    sleep 2
    echo "set-mode analog band $BAND ch $CH freq $FREQ" >> $CMD
    sleep 2
    daemon_up && echo "started (pid $(pidof s2_sdr_daemon)), tuned $BAND$CH $FREQ MHz" || { echo "failed to start"; return 1; }
}

do_status() {
    if daemon_up; then echo "daemon: up (pid $(pidof s2_sdr_daemon))"; else echo "daemon: down"; fi
    hook_alive && echo "hook: ok" || echo "hook: not answering"
    [ -f $D/analog.status ] && grep -E "rx_ring|link|signal" $D/analog.status 2>/dev/null
    grep "fms: b" $LOG 2>/dev/null | tail -1 | sed -E 's/ ms rd.*//'
}

case "${1:-status}" in
    start)  do_start ;;
    stop)   do_stop ;;
    status) do_status ;;
    watch)
        do_start || exit 1
        echo "watching; restarts the daemon if it exits cleanly (Ctrl-C to stop)"
        while :; do
            if ! daemon_up; then
                echo "$(date +%T) daemon gone, restarting"
                # If the daemon died uncleanly (crash) the hook endpoint may be
                # wedged; do_start then fails on the hook check and we stop,
                # since only a host bring-up can clear that.
                if ! do_start; then
                    echo "$(date +%T) restart failed (hook likely needs s2_ap_bringup.py); giving up"
                    exit 1
                fi
            fi
            sleep 5
        done
        ;;
    *) echo "usage: $0 start|stop|status|watch [BAND CH FREQ]"; exit 1 ;;
esac
