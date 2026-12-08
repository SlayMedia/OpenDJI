#!/usr/bin/env bash
# verify_tx_guard.sh — refuse to ship M7 firmware without the receive-only
# TX write guard (s2_addr_guard.h) compiled in.
#
# GCC folds `addr - 0x52080000 < 0x20000` into
#     add.w rX, addr, #0xad000000 ; add.w rX, rX, #0xf80000 ; cmp.w rX, #0x20000
# so a grep for 0x5208 finds nothing; check for the folded form instead, plus
# the CP/TX window (literal 0xaffeceb0 = -0x50013150, or the 0x5001315f bound
# of the range check).
#
# Usage: sdr/verify_tx_guard.sh   (exit 0 = all ELFs guarded)
set -euo pipefail
cd "$(dirname "$0")"

OBJDUMP="${OBJDUMP:-arm-none-eabi-objdump}"
if ! command -v "$OBJDUMP" >/dev/null 2>&1; then
    for d in "/c/Program Files (x86)/Arm GNU Toolchain arm-none-eabi"/*/bin \
             "/c/Program Files/Arm GNU Toolchain arm-none-eabi"/*/bin; do
        [ -x "$d/arm-none-eabi-objdump.exe" ] && OBJDUMP="$d/arm-none-eabi-objdump.exe" && break
    done
fi
command -v "$OBJDUMP" >/dev/null 2>&1 || [ -x "$OBJDUMP" ] || {
    echo "verify_tx_guard: arm-none-eabi-objdump not found" >&2; exit 2; }

fail=0
# elf : minimum TXDFE guard sites : minimum CP/TX guard references
for spec in s2_ap_hook.elf:2:2 s2_ap_hook_g3.elf:2:2 s2_sdr_agent.elf:1:2; do
    elf="${spec%%:*}"; rest="${spec#*:}"; want_tx="${rest%%:*}"; want_cp="${rest#*:}"
    if [ ! -f "$elf" ]; then
        echo "FAIL $elf: missing (run build.sh)"; fail=1; continue
    fi
    dis="$("$OBJDUMP" -d "$elf")"
    tx=$(printf '%s\n' "$dis" | grep -cE 'add\.w.*0xad000000' || true)
    cp=$(printf '%s\n' "$dis" | grep -cE 'affeceb0|5001315f' || true)
    if [ "$tx" -ge "$want_tx" ] && [ "$cp" -ge "$want_cp" ]; then
        echo "OK   $elf: TXDFE guard sites=$tx  CP/TX guard refs=$cp"
    else
        echo "FAIL $elf: TXDFE guard sites=$tx (need >=$want_tx)  CP/TX refs=$cp (need >=$want_cp)"
        fail=1
    fi
    bin="${elf%.elf}.bin"
    if [ ! -f "$bin" ] || [ "$bin" -ot "$elf" ]; then
        echo "FAIL $bin: missing or older than $elf"; fail=1
    fi
done
[ "$fail" -eq 0 ] && echo "verify_tx_guard: ALL GUARDED" || echo "verify_tx_guard: REFUSING" >&2
exit "$fail"
