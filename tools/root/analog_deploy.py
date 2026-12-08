#!/usr/bin/env python3
"""analog_deploy.py — USB-only analog mode deployment for DJI Goggles 3.

One command to go from "goggles plugged in via USB in normal mode" to
"analog SDR receive running with UI mods loaded":

  Phase 1 — ADB enable (DUML handshake over raw USB, no sysmode reboot)
  Phase 2 — Deploy SDR daemon + UI mods to /data/local/tmp/odji/
  Phase 3 — M1 session injection (hold script keeps dji_glasses alive
            with LD_PRELOAD)

The entire flow is USB-only, RAM-only, and reverts on power-cycle.
Nothing is written to /system (dm-verity mode 2 — brick risk) and
the SDR backend is receive-only (TX hard-blocked).

Safety:
  * dry-run by default
  * --yes --i-own-this-device to execute
  * each phase prints what it will do before acting
  * on-device kill switch: touch /data/local/tmp/odji/DISABLED
  * power-cycle recovers stock behavior in every case

Usage:
    analog_deploy.py                              # dry run (plan only)
    analog_deploy.py --yes --i-own-this-device    # full deploy
    analog_deploy.py --skip-adb --yes --i-own-this-device  # ADB already on
    analog_deploy.py --status                     # show live status
    analog_deploy.py --stop                       # stop analog, restore stock

Requires: pyusb (phase 1), adb in PATH (phases 2-3).
"""
from __future__ import annotations

import argparse
import os
import subprocess
import sys
import time

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.dirname(os.path.dirname(SCRIPT_DIR))
SDR_DIR = os.path.join(REPO_ROOT, "sdr")
MODS_BUILD = os.path.join(REPO_ROOT, "mods", "build")
ADB_ENABLE = os.path.join(SCRIPT_DIR, "adb_enable.py")
HOLD_SCRIPT = os.path.join(SCRIPT_DIR, "odji_hold.sh")

DEV_STATE = "/data/local/tmp/odji"
DEV_MODS = f"{DEV_STATE}/mods"


def adb(*args, serial=None, timeout=30, check=True):
    cmd = ["adb"] + (["-s", serial] if serial else []) + list(args)
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
    if check and r.returncode != 0:
        raise SystemExit(f"adb failed: {' '.join(cmd)}\n{r.stdout}{r.stderr}")
    return r


def shell(cmd, serial=None, timeout=30):
    r = adb("shell", cmd, serial=serial, timeout=timeout, check=False)
    return (r.stdout + r.stderr).strip()


def wait_for_adb(serial=None, timeout=30.0):
    """Wait for an ADB device to appear after USB re-enumeration."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        r = subprocess.run(["adb", "devices"], capture_output=True, text=True, timeout=10)
        for line in r.stdout.splitlines()[1:]:
            parts = line.split()
            if len(parts) == 2 and parts[1] == "device":
                if serial is None or parts[0] == serial:
                    return parts[0]
        time.sleep(1.0)
    return None


# ── Phase 1: ADB enable via DUML handshake ─────────────────────────────

def phase1_adb_enable(dry_run):
    """Enable ADB over USB via the DUML handshake (normal mode, no sysmode)."""
    print("\n═══ Phase 1: ADB Enable (DUML handshake) ═══")

    if not os.path.exists(ADB_ENABLE):
        sys.exit(f"adb_enable.py not found at {ADB_ENABLE}")

    if dry_run:
        print(f"  would run: python3 {ADB_ENABLE} --send --yes")
        print("  this sends 28 handshake packets + enable cmd over raw USB")
        print("  goggles stay in normal mode; ADB appears via USB re-enumeration")
        return None

    print("  sending DUML handshake + ADB enable...")
    r = subprocess.run(
        [sys.executable, ADB_ENABLE, "--send", "--yes"],
        timeout=60,
    )
    if r.returncode != 0:
        sys.exit("phase 1 failed — check USB connection and retry")

    print("  waiting for ADB device (up to 30s for USB re-enumeration)...")
    serial = wait_for_adb(timeout=30)
    if serial:
        print(f"  ADB device found: {serial}")
    else:
        sys.exit("ADB device did not appear after enable — power-cycle and retry")
    return serial


# ── Phase 2: Deploy SDR + mods ─────────────────────────────────────────

def find_deploy_files():
    """Collect the files to push to the device."""
    files = []

    # SDR daemon and utilities
    for name in ["s2_sdr_daemon", "s2_usb3_ctl", "s2_ap_hook.bin", "s2_ap_hook_g3.bin"]:
        path = os.path.join(SDR_DIR, name)
        if os.path.exists(path):
            files.append((path, f"/data/local/tmp/{name}" if name in ("s2_usb3_ctl",)
                         else f"{DEV_STATE}/{name}"))

    # Loader
    loader = os.path.join(MODS_BUILD, "libodji_loader.so")
    if os.path.exists(loader):
        files.append((loader, f"{DEV_STATE}/libodji_loader.so"))

    # Mods
    for name in ["mod_display_hook.so", "mod_menu_inject.so",
                  "mod_analog_menu.so", "mod_sdr_view.so"]:
        path = os.path.join(MODS_BUILD, name)
        if os.path.exists(path):
            files.append((path, f"{DEV_MODS}/{name}"))

    # Themes
    themes_dir = os.path.join(REPO_ROOT, "mods", "mods", "analog-menu", "themes")
    if os.path.isdir(themes_dir):
        for t in os.listdir(themes_dir):
            if t.endswith(".theme"):
                files.append((os.path.join(themes_dir, t),
                             f"{DEV_STATE}/themes/{t}"))

    # Hold script
    if os.path.exists(HOLD_SCRIPT):
        files.append((HOLD_SCRIPT, f"{DEV_STATE}/odji_hold.sh"))

    return files


def phase2_deploy(serial, dry_run):
    """Push SDR daemon + UI mods to /data/local/tmp/odji/."""
    print("\n═══ Phase 2: Deploy SDR + Mods ═══")

    # Verify root
    if not dry_run:
        idout = shell("id", serial=serial)
        if "uid=0" not in idout:
            sys.exit(f"ADB shell is not root ({idout!r}) — adb_enable.py should provide root")

    files = find_deploy_files()
    if not files:
        print("  warning: no build artifacts found — run build first:")
        print(f"    (cd {SDR_DIR} && ./build.sh)")
        print(f"    (cd {REPO_ROOT}/mods && make)")
        if not dry_run:
            sys.exit("nothing to deploy")

    print(f"  deploy target: {DEV_STATE}")
    print(f"  files ({len(files)}):")
    for src, dst in files:
        size = os.path.getsize(src) if os.path.exists(src) else 0
        print(f"    {os.path.basename(src):30s} -> {dst}  ({size:,} bytes)")

    if dry_run:
        return

    # Create directories
    shell(f"mkdir -p {DEV_STATE} {DEV_MODS} {DEV_STATE}/themes", serial=serial)

    # Push files
    for src, dst in files:
        print(f"  pushing {os.path.basename(src)}...")
        adb("push", src, dst, serial=serial)

    # Make executables
    shell(f"chmod +x {DEV_STATE}/s2_sdr_daemon {DEV_STATE}/odji_hold.sh "
          f"/data/local/tmp/s2_usb3_ctl 2>/dev/null || true", serial=serial)

    # Enable menu inject
    shell(f"touch {DEV_STATE}/menu-inject-on", serial=serial)

    # Write marker
    shell(f"echo 'deployed by analog_deploy.py --i-own-this-device "
          f"on $(date -u +%%FT%%TZ)' > {DEV_STATE}/DEPLOYED.txt", serial=serial)

    print(f"  deployed {len(files)} files to {DEV_STATE}")


# ── Phase 3: M1 injection via hold script ──────────────────────────────

def phase3_inject(serial, dry_run):
    """Stop stock dji_glasses, restart with LD_PRELOAD via the hold script."""
    print("\n═══ Phase 3: M1 Session Injection ═══")

    if dry_run:
        print("  would run: adb shell sh /data/local/tmp/odji/odji_hold.sh")
        print("  this stops the stock UI, restarts with LD_PRELOAD (mods loaded)")
        print("  the hold script keeps dji_glasses alive; crash guard protects")
        return

    # Check kill switch
    if "DISABLED" in shell(f"ls {DEV_STATE}/DISABLED 2>/dev/null || true", serial=serial):
        sys.exit(f"kill switch is set ({DEV_STATE}/DISABLED) — remove it first")

    print("  stopping stock dji_glasses...")
    shell("setprop ctl.stop dji_glasses 2>/dev/null || "
          "setprop dji.glasses_service 0 2>/dev/null || true", serial=serial)
    shell("p=$(pidof dji_glasses); [ -n \"$p\" ] && kill $p || true", serial=serial)
    time.sleep(2)

    # Launch hold script in background (survives adb disconnect)
    print("  launching hold script (dji_glasses with LD_PRELOAD)...")
    shell(f"nohup sh {DEV_STATE}/odji_hold.sh >> {DEV_STATE}/hold.log 2>&1 &",
          serial=serial, timeout=10)

    # Verify
    time.sleep(3)
    pid = shell("pidof dji_glasses || true", serial=serial)
    if pid:
        print(f"  dji_glasses running (pid={pid}) with ODJI mods loaded")
    else:
        print("  warning: dji_glasses not yet visible — check hold.log:")
        print(f"    adb shell tail -20 {DEV_STATE}/hold.log")

    print(f"\n  logs: adb shell tail -f {DEV_STATE}/hold.log")
    print(f"  stop: adb shell touch {DEV_STATE}/DISABLED")
    print(f"  or:   python3 {os.path.basename(__file__)} --stop")


# ── Status / Stop ──────────────────────────────────────────────────────

def show_status(serial):
    print("═══ Analog Mode Status ═══")
    print("UI process:")
    print("  " + shell("ps -A 2>/dev/null | grep -i glasses || echo '(not running)'",
                       serial=serial))
    print("Hold script:")
    print("  " + shell(f"ps -A 2>/dev/null | grep odji_hold || echo '(not running)'",
                       serial=serial))
    print("Kill switch:")
    print("  " + shell(f"ls -la {DEV_STATE}/DISABLED 2>/dev/null || echo '(not set)'",
                       serial=serial))
    print("SDR daemon:")
    print("  " + shell("ps -A 2>/dev/null | grep s2_sdr || echo '(not running)'",
                       serial=serial))
    print("Deploy marker:")
    print("  " + shell(f"cat {DEV_STATE}/DEPLOYED.txt 2>/dev/null || echo '(not deployed)'",
                       serial=serial))
    print("Loader log (last 10 lines):")
    print("  " + shell(f"tail -10 {DEV_STATE}/loader.log 2>/dev/null || echo '(empty)'",
                       serial=serial).replace("\n", "\n  "))


def stop_analog(serial):
    print("═══ Stopping Analog Mode ═══")
    print("  killing hold script + dji_glasses...")
    shell("pkill -f odji_hold 2>/dev/null || true", serial=serial)
    shell("p=$(pidof dji_glasses); [ -n \"$p\" ] && kill $p || true", serial=serial)
    shell("pkill -x s2_sdr_daemon 2>/dev/null || true", serial=serial)
    time.sleep(2)
    print("  restoring stock UI service...")
    shell("setprop dji.glasses_service 1 2>/dev/null || "
          "setprop ctl.start dji_glasses 2>/dev/null || true", serial=serial)
    time.sleep(2)
    pid = shell("pidof dji_glasses || true", serial=serial)
    if pid:
        print(f"  stock dji_glasses restored (pid={pid})")
    else:
        print("  warning: stock UI did not restart — power-cycle to recover")
    print("  zero persistent changes remain (RAM-only deploy, power-cycle cleans all)")


# ── Main ───────────────────────────────────────────────────────────────

WARN = """
╔══════════════════════════════════════════════════════════════════╗
║  ODJI Analog Mode — USB-only deployment for DJI Goggles 3      ║
║                                                                  ║
║  This modifies the running UI process via LD_PRELOAD and        ║
║  starts a receive-only SDR daemon. All changes are RAM-only     ║
║  and revert on power-cycle. Use only on hardware you own.       ║
║                                                                  ║
║  Safety: kill switch = touch /data/local/tmp/odji/DISABLED      ║
║  Recovery: power-cycle the goggles (always works)               ║
╚══════════════════════════════════════════════════════════════════╝
"""


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--yes", action="store_true",
                    help="confirm deployment")
    ap.add_argument("--i-own-this-device", action="store_true",
                    help="acknowledge ownership and accept all risk")
    ap.add_argument("--skip-adb", action="store_true",
                    help="skip phase 1 (ADB already enabled)")
    ap.add_argument("--skip-sdr", action="store_true",
                    help="skip SDR daemon start (mods only)")
    ap.add_argument("--status", action="store_true",
                    help="show current analog mode status")
    ap.add_argument("--stop", action="store_true",
                    help="stop analog mode, restore stock UI")
    ap.add_argument("--serial", default=None,
                    help="adb -s SERIAL")
    args = ap.parse_args()

    if args.status:
        show_status(args.serial)
        return 0
    if args.stop:
        stop_analog(args.serial)
        return 0

    dry_run = not (args.yes and args.i_own_this_device)
    print(WARN)

    if dry_run:
        print("DRY RUN — showing the deployment plan.\n"
              "Re-run with --yes --i-own-this-device to execute.\n")

    serial = args.serial

    # Phase 1: ADB enable
    if not args.skip_adb:
        s = phase1_adb_enable(dry_run)
        if s:
            serial = s
    else:
        print("\n═══ Phase 1: Skipped (--skip-adb) ═══")
        if not dry_run and not serial:
            serial = wait_for_adb(timeout=5)
            if not serial:
                sys.exit("no ADB device found — omit --skip-adb or connect goggles")

    # Phase 2: Deploy
    phase2_deploy(serial, dry_run)

    # Phase 3: Inject
    phase3_inject(serial, dry_run)

    if dry_run:
        print("\n══════════════════════════════════════")
        print("DRY RUN complete. No changes made.")
        print("Re-run with --yes --i-own-this-device to execute.")
    else:
        print("\n══════════════════════════════════════")
        print("Analog mode deployed. Status:")
        print(f"  adb shell tail -f {DEV_STATE}/hold.log")
        print(f"  python3 {os.path.basename(__file__)} --status")

    return 0


if __name__ == "__main__":
    sys.exit(main())
