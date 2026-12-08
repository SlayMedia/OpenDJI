# Continuous FM discriminator stream (CMD_FM_SIN_STREAM, cmd 20)

Status 2026-12-08: default analog path on G3 fw 01.00.1400 when the loaded hook
has cmd 20/21; the daemon falls back to the Phase 0 I/Q capture path otherwise.

## Why

The RXDFE ring (0x731d8000, 0x1e0000 bytes, 15.36 MS/s x 8 B = 123 MB/s) can't
be read with word loads (~38 MB/s on the 624 MHz M7), but 8-word LDM bursts do
~258 MB/s. So the M7 can follow the live ring, demodulate FM on the fly and
send 1 byte per 2 input samples (7.68 MB/s), which USB keeps up with.

## Hook (sdr/fm_sin_stream.h, included by s2_ap_hook.c)

- `CMD_FM_SIN_STREAM` (20): a0 = total output bytes (rounded down to 1 KiB),
  a1 = antenna mask (4 = ANT2, 8 = ANT3), a2 = bw code (0 = keep),
  a3 = flags: bit0 invert, bit1 limiter encoding.
- `CMD_FM_SIN_STATS` (21): 11 words: laps, drops, gaps, blocks, max_avail,
  tx_waits, last E, last R/shift, slots written, slots sent, sender error.
- Producer (command task) arms the ring like DEMOD_S8 and demodulates blocks of
  up to 2048 quads. The sender task `odji_fms_tx` ships 4 x 32 KiB slots.
- Output is int8 at 7.68 MS/s. `-128` is used only as a gap marker, written as a
  byte pair (ring lap or dropped buffer); data is clamped to -127..127.
- Encodings:
  - flags bit1 = 0: `s = 127 * (cross01 + cross12) / 2E`, where E is the
    block-mean |x|^2 over 32 samples. Host: phase = 2*asin(s/127).
  - flags bit1 = 1 (default): limiter / pseudo-angle
    `q = 127 * c / (|c| + max(d,0))`, with c = sum of the cross products and
    d = sum of the dot products. One SDIV per output byte. This doesn't depend
    on amplitude, so front-end compression AM doesn't show up as brightness
    streaks. Host: phase = 2*atan(p/(1-|p|)), with p = q/127.
- The deployed hook is built with `-DTARGET_G3_1400 -DODJI_PROBE`: 12012 B,
  md5 802031b9920c65bb2795b812ebe9414f. Both TX guard sites are inlined.

## Daemon (sdr/s2_sdr_daemon.c)

- `set-demod fms` selects limiter mode, which is the default when the hook supports
  it. `set-demod fms-sin` selects the asin encoding, `set-demod arm` selects Phase 0,
  and `--no-fms` keeps Phase 0 at startup.
- The main thread sends 0.5 s bursts (3,840,000 B) and always reads each burst to
  the end, then handles commands between bursts. Chunks of 61,440 B go into a
  24-slot queue.
- The decoder thread (clone, 256 KiB stack) runs `fm_cvbs_process_pa8/sin8`.
  It gates fields on detected H-syncs: good fields have 190-250 and off-signal
  windows have <60, so the threshold is 150. Good fields go to the canvas writer
  thread, which renders and writes the 0.9 MB canvas file (~45 ms). Without the
  threads the decode (0.6x real time on the A53) plus the USB reads fell behind
  and the radio dropped samples.
- On startup it drains EP_IN, so a daemon killed mid-burst doesn't break the next
  start (tested with kill -9).
- Crash handler: SIGSEGV/SIGBUS/SIGILL print pc/lr/sp/addr to the log.
- Debug options: `--fms-file <cap> [sin]` and `--fms-file-thr <cap> [wr]` decode
  a capture on the device. The `fms-save` command writes the next 8 bursts to
  `fms_live.bin`.

## Results (R8 5917 MHz, bench VTX, ANT2)

| path | decoded fields/s | good fields/s | shown fps |
|---|---|---|---|
| Phase 0 (I/Q snapshots) | ~3.5 | ~3.5 | ~3.5 |
| fms limiter | 58 | 37 | 21 |
| fms asin | 53 | 33 | 20 |

Zero laps, zero drops. Hook stats: `max_avail` stays well under 1/4 ring.
About 1/3 of the time is lost to a stock link-search window (gain step and/or
retune: the signal there is not our video). Those fields fail the H-sync gate and are dropped.

## Known limits / next

- Shown fps is limited by writing the canvas file, not by decode. Moving the
  canvas to shared memory or tmpfs on the display side would lift it toward the
  good-field rate (37/s).
- The gain-step windows can't be fixed until gain-table hold works (cmd 18 hangs
  the hook).
- Offline tool: `sdr/fms_decode.c` (host gcc, links fm_cvbs_demod_fast.c).
