# ESP32-P4 + OV9281 vision firmware (Rust, ESP-IDF)

Camera front end for a **minisumo robot** (later also a fast line follower: 2 G, 18 m/s).
An OV9281 global-shutter mono sensor on an ESP32-P4 streams 640x400 frames at 232.7 fps; each
frame is turned, while it is still being received, into a compact "dx, dy, gray" encoding of the
ring-shaped useful area of a downward fisheye image. Edge detection / arena-border and opponent
recognition on that encoding are the next stages (not written yet).

## Robot and optics (design constraints)
- Arena: black disc, 70 cm, white border 2.5-3 cm. Robot and opponent: 10x10 cm.
- Robot: 3 cm solid block (motors, wheels, blade, battery, drivers), ~2 cm clearance, fisheye lens
  at **~5 cm above the floor** pointing down, camera + electronics (P4, IMU, a C3 for telemetry,
  configuration and OTA) above it. The front is a slope, so the blade is visible.
- Assumed lens: 180 degree FOV projected just inside the 400 rows (r = 200 px at 90 degrees).
  Exact lens not chosen yet: the `RING` geometry in `src/main.rs` must be adjusted to it.
- Geometry at h = 5 cm: useful floor only between ~68 and ~86 degrees from the vertical, i.e. a
  thin ring (~150..192 px radius). Radial ground resolution degrades fast (bin 2: ~1.3 cm/px at
  20 cm, ~4 cm at 35 cm, ~15 cm at 70 cm); tangential resolution is fine. Position is estimated
  from the **near** arena border; the far one is of little use. At ~30 cm the white border is
  under one binned pixel radially: the gray level is the more reliable cue there.

## Hardware
- ESP32-P4 rev v1.3 (needs `CONFIG_ESP32P4_SELECTS_REV_LESS_V3`), HP cores at 360 MHz, ~1
  instruction/cycle, **no Zbb** etc., but the **PIE** 128-bit SIMD extension (8 q registers).
- OV9281 on MIPI CSI 2 lanes, RAW8, driven via Espressif's `esp_cam_sensor` component, SCCB on
  GPIO 7/8. Board serial: CH343 USB adapter on `/dev/ttyACM0`.
- Internal RAM is the scarce resource: the 256 KB frame buffer + the ring encoder's 77 KB leave
  a ~120 KB largest free block.

## Program structure
- `src/main.rs`: sensor setup (HTS 728, VTS 471 = 232.7 fps, 2x2 binned 640x400, exposure 200
  lines, gain 0x80), CSI -> DMA into ONE frame buffer in internal RAM, split in `SECTIONS` = 4.
  GPTimer alarms predict when each section is complete and wake the processing task (core 1,
  priority 20, 16 KB stack), which hands each section to the ring encoder. `VERIFY` detects
  early / torn / skipped sections; incomplete frames are dropped. Its module doc explains the
  timing model and the measured sensor limits in detail - read it first.
  At startup the processing task runs `check_ring_encoder()` (PIE vs scalar reference, 6
  synthetic frames, both bin factors) and `benchmark_ring_encoder()` (whole frame + per-kernel
  profile). The main task then logs a report every second (fps, drops, latencies, load, ring
  us/frame, gray stretch) and every 10 s ASCII previews: raw image, ring gray, ring gradient.
- `src/ring.rs`: `RingEncoder` (geometry -> row spans, buffers, `push_rows`, `finish_frame`,
  `pixel`, `decode`, `Companding`, `GrayStretch`, `set_radial_gain`, scalar `reference_pixel`,
  `check_against_reference`, `profile`). Its module doc specifies the format and arithmetic.
- `components/ring_pie/ring_pie.S`: the three PIE kernels `ring_bin_row`, `ring_hpass_row`,
  `ring_encode_span` (assembled by IDF GCC, called via `extern "C"`).
- `src/bin/ov9281_experiments.rs`: measurement harness for binning and frame-rate limits.
  `src/bin/ov9281_psram_ring.rs`: previous firmware (whole frames in a PSRAM ring).
- `scratchpad/` (gitignored): `run.sh` and run logs.

## Ring encoding (the agreed format)
- Extra 2x2 binning (`RING_BIN`, 1 or 2; bin 1 needs ~266 KB, does not fit next to the frame
  buffer without a sensor crop). Binned value g = 2x2 sum / 2 (0..510).
- Separable 5x5 = 3x3 smoothing [1 2 1]^2 combined with 3x3 Sobel:
  dx = [1 4 6 4 1]^T x [-1 -2 0 2 1] g, dy transposed (x right, y down; positive = brighter
  right/below). Gray s = [1 2 1]^T x [1 2 1] g.
- Output: one `u16` per pixel. Low byte: companded dx in the 6 MSBs + gray>>2; high byte:
  companded dy in the 6 MSBs + gray&3. `(byte as i8) >> 2` = derivative (-31..31).
- Companding (default knee 1024, fine 64, coarse 3): 64 per step up to 16, then ~1365 per step,
  saturating at 31 (~21500).
- Gray: per-pixel gain (Q6 u8, for vignetting, flat by default) then an adaptive stretch to 16
  levels, updated after each frame from the output histogram (2nd/98th percentiles + margin).
- Output pixels are stored row by row, span by span (1-2 spans per row, multiples of 8 pixels).
  Current `RING` = r 120..196 px around (320, 200): 196 rows, 21112 pixels.

## Measured performance (bin 2, current ring)
- 1.27 ms per frame (21.7 cycles per output pixel): bin 255 us, horizontal pass 312 us, encode
  770 us. 31% load of core 1 at 232.7 fps, no drops, no torn sections.
- The encode kernel is instruction-bound (~90 instructions per 8 pixels), not memory-bound.
- Earlier experiment: plain 3x3 Sobel, scalar 23 cycles/px vs PIE 3.9 cycles/px.

## Build, flash, run
- `cargo run --release` (flashes via espflash and opens the monitor). Non-interactively:
  `scratchpad/run.sh <logname> [seconds]` (build, flash, capture to `scratchpad/<logname>.log`,
  grep the interesting lines; use >= 50 s, flashing takes ~25 s).
- Plain `espflash` without a terminal needs `--port /dev/ttyACM0 --non-interactive`.
- If the board is re-plugged during a Claude Code session, the sandbox's `/dev` will not see the
  new `ttyACM0`: restart the session.

## Traps (learned the hard way)
- **After editing `components/ring_pie/ring_pie.S` or `[package.metadata.esp-idf-sys]` in
  Cargo.toml, `touch sdkconfig.defaults`** before building: otherwise cargo "finishes" in under a
  second and links the OLD assembly.
- rustc's LLVM cannot emit PIE instructions: they live in `.S` files. PIE scalar operands must be
  x8..x15 (s0, s1, a0..a5); C inline asm with "r" constraints may pick illegal registers.
- PIE semantics verified on the chip: `vldext.u8.ip` (16 B -> 2x8 u16 lanes); `src.q` uses
  SAR_BYTE (`movx.w.sar.bytes`), independent of SAR; `vmul.s16` = (a*b) >> SAR with a 32-bit
  intermediate, arithmetic; `vunzip.8/16` even elements -> first register; `vzip.8`
  interleaves; `vcmp.lt.s16` all-ones mask; `vsat.s16`, `vabs.16`, `vmin.s16`, `xorq`,
  `vld.l.64.ip`, `vldbc.16.ip` (negative increment OK). `srci.2q` behaves oddly: avoid.
- Stacks: the main task has 8 KB. Code inlined into `run()` adds its temporaries to that frame
  (moving 4.6 KB of preview arrays out of a mutex overflowed it). Mark big helpers
  `#[inline(never)]`. The processing task has 16 KB.
- Benchmarks: make sure results are consumed, or the optimizer deletes the work.
- Calling the timer per row (`gptimer_get_raw_count`) is expensive: time whole sections.

## Open items / next steps
- Edge detection and arena border / opponent recognition on the encoded ring.
- Real lens: adjust `RING`, radial gain (vignetting), maybe a polar resampling.
- Double-buffering of the output for a consumer on the other core.
- Optional: sensor crop to 400x400 (frees RAM, would allow bin 1), further encode tuning.
