# Radial processing (ESP32-P4 rev v1.3, OV9281 binned)

Experiment based on `../cell-edgels` (everything below the line is its README, and below that
binned-rects': the camera pipeline, slots and dumps still apply). Idea: the camera looks down
from the robot's centre through a fisheye, so process the image **along rays from the image
centre**, outwards, instead of in rows. Each frame is resampled into a polar buffer (one column
per ray, one row per radius), and detection walks each ray from the robot outwards.

Lens/robot model as in `ring_geometry()` (src/main.rs): equidistant fisheye, 2.14 px/deg
(binned), centred on the 448x400 window, camera 50 mm above the floor, robot shadow = sloped box.
**Assumed to be the real lens** (user decision 2026-12-11).

## 1. Host prototype (`tools/radial.py`, `tools/fisheye_sim.py`)

- `python3 tools/radial.py geometry`: sampling table, ray lengths, slice schedule.
- `python3 tools/radial.py run <png>... [--mode area|nearest] [--edge half|mid]`: per frame
  `scratchpad/radial/<name>_polar.png` (gray | floor runs | derivative edges; robot front in the
  middle column, radius growing downwards), `_overlay.png` (run starts on the frame), `_floor.png`
  (top view in robot-frame mm: floor ends, fitted dohyo, obstacle spans; truth in dark green for
  synthetic frames), and stats (noise vs the other frame of the pair, fit, obstacles vs truth).
- `testdata/*.png`: the cell-edgels frames (NOT fisheye: the arena is not around the centre, so
  they only test the resampling and the detector on real noise/clutter).
- `testdata/synth/`: synthetic fisheye frames from `tools/fisheye_sim.py` (same lens/robot
  model; dohyo r 385 mm with a 25 mm white line, desk around it, an opponent box 100x100x50 mm
  with gray sides 45/36 DN and top 75 DN; gray levels from the real dumps; 3x3 supersampling;
  noise sigma 2.2 DN; two noise draws per scene; `<scene>.json` = the truth).

### Polar layout and sampling

- 512 rays (ray 0 = robot front = image up, clockwise), radii 96..186 px = 45..87 deg =
  50..928 mm of floor (the far side of the dohyo is at most ~750 mm away). Buffer **91 x 512 =
  46.6 KB**, radius-major (16 neighbouring rays at one radius = one PIE load). Each ray starts
  1 px beyond the robot's shadow: front 89 samples, sides 40, back corners 27; 26,925 valid
  samples (the rest of the rectangle is shadow).
- Spacing: rays are 1.2 px apart at r 96 and 2.3 px at r 186. Radially one sample per pixel.

### Radial spacing: pixels, not floor distance

| r px | theta | floor mm | mm per radial px | mm between rays |
|---|---|---|---|---|
| 96 | 45° | 50 | 0.8 | 0.6 |
| 128 | 60° | 86 | 1.6 | 1.1 |
| 160 | 75° | 184 | 5.9 | 2.3 |
| 176 | 82° | 367 | 22 | 4.5 |
| 186 | 87° | 928 | 141 | 11 |

The lens squeezes the floor 170x from the inner to the outer end. Uniform floor spacing would
need ~1080 samples per ray to keep the inner pixels (all but ~90 of them copies of the outer
ones), or with 91 samples skip ~12 px per step near the robot. **Uniform pixel radius (= uniform
viewing angle for this lens) is the only spacing without loss or duplication**; floor distance
is then a 91-entry table per radius (`Geo.dist`), applied only to the few points that matter.
Noise reduction comes from the angular direction instead: rays are 1.2-2.3 px apart, so:

- `area` mode: every ring pixel goes to the polar cell it falls in (round radius, round angle),
  sample = mean (1.3-2.2 px per cell; empty inner cells take the nearest pixel). Uses every
  pixel exactly once. Noise sigma on the floor: 2.2 raw -> **1.7** (1.6 in the outer half);
  real frames the same (2.2 -> 1.7).
- `nearest` mode: one pixel per sample, noise unchanged (2.2), half of the ring's pixels unused.

### Detection along a ray

- Floor level F per sector of 16 rays: median of the sector's samples within +-10 DN of the
  frame's dark peak, smoothed [1 2 1] across sectors (the frame's peak if a sector has no floor).
  First tried the cell-edgels tile thresholds (min/max of the tile neighbourhood): a dark-gray
  opponent next to the bright border fell under them; a looser sector median (< peak + 20) was
  pulled up by the opponent's darker face (36 DN).
- Floor / not-floor with hysteresis: not-floor at >= F + 14, floor again at < F + 8 -> runs.
  A not-floor run whose first 3 samples reach F + 45 is WHITE (border line).
- Run starts at sub-sample precision: crossing of the 50% level between F and the run's peak
  (`--edge half`). The fixed level F + 11 (`--edge mid`) is biased inwards by the bright,
  sub-pixel border line: twice the fit residuals and false obstacle spans.
- The border is ~1 px wide or less beyond ~250 mm (22 mm per radial px at 367 mm): it is rarely
  "white" (it blends with what is behind it), so the useful feature is **where the floor ends**.

### Interpretation (core 0's job; in the prototype to judge the output)

- Floor end of every ray that starts on floor -> robot-frame floor point (x right, y forwards),
  with uncertainty 0.3 radial px in mm.
- Dohyo: RANSAC on pairs of points with the known radius (360 mm, inside the white line), then
  weighted Gauss-Newton on the inliers (tolerance 3 sigma, >= 6 mm). It gives the dohyo centre in
  the robot frame (distance and bearing); the heading is not observable from a circle.
- Obstacles: rays whose floor ends > 3 sigma (>= 10 mm) inside the fitted circle, or that start on
  non-floor inside it, grouped into spans (gaps <= 2 rays, >= 3 rays): bearing range + nearest mm.

Results on the synthetic scenes (area mode, `--edge half`, both noise draws):

| scene | dohyo centre error | fit rms | opponent bearing (truth) | nearest (truth face ~) | false spans |
|---|---|---|---|---|---|
| robot at the centre, opponent at 251 mm | 0.7-0.8 mm | 5.0 mm | 17..44°, centre 30.2° (28.6°) | 195 mm (~201) | 0 |
| robot near the edge, opponent touching the front | 0.8-1.0 mm | 9.5-9.9 mm | -25..20°, centre -2.5° (-0.3°) | 108 mm (~111) | 0 |
| robot near the edge facing out, no opponent | 0.4 mm | 7.0 mm | — | — | 0 |
| opponent far (382 mm) | 1.9-2.0 mm | 6.8 mm | -8..13°, centre 2.1-2.5° (2.1°) | 321 mm (~332) | 0 |

`nearest` mode: same fit errors (0.2-1.1 mm) but ~20% higher residuals and one false 3-ray
span. Real frames (not fisheye): the border is traced where it lies inside the ring, the desk
clutter seen by the cell detector mostly disappears (floor/not-floor only), the lamp reflection
on the floor still reads as not-floor. Host time ~6 ms per frame (unoptimised Python per ray).

### Board cost estimates (before the spike)

Estimated ~0.7 ms for area resampling (scatter-add + normalise) and PIE floor masks over a
radius-major layout. Measured: resampling costs ~4x that (below), and the layout became
compact ray-major.

## 2. Board spike (`src/bin/spike_radial.rs`, `src/radial.rs`, `asm/radial_pie.S`)

The integer spec is `tools/radialref.py` (bit-exact with the board; samples within +-0.5 DN of
the float prototype, same fits and spans). `radialref.py export` writes `src/radial_tables.rs`,
the LUT (`scratchpad/vectors/radial_lut.bin`, also included by the pipeline build) and 4 vector
frames (3 synthetic + dump11a). The spike checks scalar and kernels against them: all MATCH,
core 0 MATCH too.

- Layout: compact ray-major, samples of ray a at OFF[a]..OFF[a]+LEN[a] (the ray starts 1 px
  outside the robot shadow), each 16-ray group padded to a multiple of 16: 27168 samples.
- Area LUT: one u16 sample index per ring pixel in raster span order (51604 entries, 657 spans,
  103 KB) + 6 extras for empty cells. Scatter `sums[d] += px + 4096` (count in bits 12-15);
  PIE normalise `((2t + c) * Q[c]) >> 15` per 16 samples, which also zeroes the sums.
- Floor levels: per-group lower median near the histogram peak, computed on core 0 from the
  published samples (every 4th sample) and handed back for the next frame.
- Runs: per ray, hysteresis vs the group's [1 2 1] level, WHITE test, 50%-level sub-sample start
  (1/256 sample), at most 8 runs per ray.

Cost per frame (kernels; scalar reference ~6.1 ms):

| phase | kcycles | per unit |
|---|---|---|
| resample (scatter) | 890-914 | 17.3-17.7 cycles/px |
| normalise (PIE) | 142-147 | 5.4 cycles/sample |
| runs (scalar, SWAR scans) | 300-366 | 11-13.5 cycles/sample |
| total camera core | 3.7-4.0 ms | slowest slice ~530 us |

- The scatter is instruction-bound at ~10 cycles/px warm, whatever the destination pattern
  (microbench); the other ~7.5 cycles/px are cache misses, mostly the 103 KB LUT, cold every
  frame. SWAR scans barely helped the runs: per-ray and per-run overheads dominate.
- Core 0 (f32): levels ~0.45 ms; circle fit + spans from scratch (64 RANSAC pairs + 6
  Gauss-Newton) 1.9-3.1 ms, from the previous frame's centre 0.35-0.95 ms.

## 3. In the slice pipeline (`src/radial_frame.rs`, `PIPELINE = Radial` in `src/main.rs`)

The camera core scatters each slice and, for each 16-ray group whose last slice is in,
normalises and computes the runs; the frame's `RadialOut` (samples + runs + levels, 40640 B,
double-buffered) goes to core 0's `radial_task`: levels for the next frame (back to the camera
core through a seqlock), interpretation with the previous centre as prior, robot step. Heap:
239 KB for LUT, sums and outputs (169 KB left).

Live, 47 s with the current (non-fisheye) lens: no dohyo, no opponent in view:

- 137 fps, 0 frames dropped or abandoned; 4 torn frames, all in the first seconds.
- Camera core: 4.4-4.6 ms per frame (max 5.0), slowest slice ~620-750 us, load ~65%
  (scatter ~1030 kcycles: the live cache is colder than the spike's).
- Core 0: 0.6-0.85 ms per frame (max 1.7): levels 0.56-0.67 ms, fit + spans 0.05-0.22 ms (max
  1.0 ms; few floor ends, so RANSAC stops early). On the synthetic scenes the fit costs 1.9-3.1 ms
  from scratch, 0.35-0.95 ms from the prior: the budget to plan for.
- Last slice -> robot step ~2.1 ms.
- First live run crashed core 0: when the backward search for the 50% crossing stopped (3
  samples) before it, the fraction left the gap and the u16 position wrapped. Fixed in spec and
  board (fraction clamped to 0..256), and `interp` clamps its table index.

Options if the camera core needs room: move the runs to core 0 (~0.9 ms), delta-compress the LUT
to cut its misses, or nearest sampling (gather, half the pixels; costs some noise).

---

# Cell edgels (ESP32-P4 rev v1.3, OV9281 binned)

Experiment based on `../binned-rects` (everything below the line is its README: the camera
pipeline, slots, dumps and their measurements still apply). The edge detection is replaced:
instead of gradients, thinning and chaining of single-pixel edgels, the raw binned image is cut
into **cells** of 8x8 pixels every 4 px (each half-overlaps its neighbours), and each cell becomes
one byte: empty, or an edgel when a roughly straight edge near its centre splits it into a mostly
black side and, on the other side, white (`WHITE_HALF`), a white strip along the edge
(`WHITE_LINE`) or just not black (`NOT_BLACK`).

Byte: `kind << 6 | offset << 4 | angle`; angle = direction towards the black side in 1/16
turns (0 = +x, 4 = +y, down); offset = edge position along it, {-1.5, -0.5, 0.5, 1.5} px;
kind 0 = empty cell. Input: the raw binned slices (the dx/dy rect encoder is not needed).

## 1. Host prototype (`tools/cells.py`, `tools/cellref.py`, `testdata/`)

- `testdata/`: 12 raw 448x400 frames from the binned-rects dumps (see its README); the lens is
  not the final fisheye. Arena frames: `dump11a_*`, `dump8f_*`.
- `tools/cells.py run testdata/*.png [--rejects] [--lag] [--compare] [--float]`: edgel maps and
  overlays in `scratchpad/cells/` (green white-half, cyan white-line, orange not-black, red tick
  = black side; with `--rejects` dots for the cells rejected at each test).
- `tools/cellref.py` is **the spec**: integer, block-based, bit-exact with the board. Its module
  doc describes the data flow; `tools/cellref.py export` writes `src/cell_tables.rs` (moment
  LUTs, offset LUT, masks and counts per angle/offset, ~4.5 KB) and the board vectors
  (`scratchpad/vectors/`: raw frames + per-row hashes of every stage).
- Thresholds per 32x32 tile from the block sums of the tile and its 8 neighbours (B = darkest,
  H = brightest block mean): black < B + clamp(0.25 (H - B), 8, 20), not black >= black + 8,
  white >= B + max(0.70 (H - B), 40); no black at all where B is > 25 DN above the frame's darkest
  block. Why local: the black floor is ~20 DN everywhere (pedestal ~16), but the white border
  (70-110 DN) and the desk (50-85 DN) overlap across the image.
- Results on the arena frames: the border is traced nearly all round, ~260-290 edgels per frame,
  few false positives. Weak spots: the lamp reflection on the floor (dump11a, left), a dim far
  border classed as not-black, the shadowed box notch (dump8f). The integer spec gives the same
  bytes as the float prototype when given the same thresholds (12 frames, 3552 edgels).

## 2. Board spike (`src/bin/spike_cells.rs`, `src/cells.rs`, `asm/cells_pie.S`)

`python3 tools/cellref.py export` first (the spike embeds the vectors), then
`scratchpad/run.sh spike_cells <log> 90` (flashing the 650 KB image takes ~40 s).

Pipeline per row of 4x4 blocks (4 pixel rows; a real slice of 16 rows = 4 block rows):
- `cell_bits` (PIE) x3: black (px < tb), not-black (px > tn - 1), white (px > tw - 1) bitmaps,
  one u16 per block, bit c*4 + r (column-major: what the kernel builds naturally: per row
  `acc = acc << 1 | (cmp & 0x01/0x10)`, then `vunzip.8` + `orq` packs 8 blocks per 32-column
  tile). The black pass also counts the black pixels per block (`cnt -= cmp`, 2 unzip+add rounds).
- `cell_sums` (PIE): block sums (u16) and the running per-tile min/max (`vmin/vmax.u16`) that
  the next frame's thresholds come from (`TileStats`, `Thresholds::from_stats`).
- `cell_cand` (PIE): per cell row, the black count of 16 cells per step (column sums + `src.q`
  by one byte) and the range test NB_MIN..NB_MAX -> one byte per cell.
- `cell_row` (scalar): scans the candidate bytes 4 at a time; per candidate (`cell`, not
  inlined): moments from the 4 blocks' bitmaps via two byte LUTs, centroid test, angle by integer
  tangent compares, offset LUT, then AND + popcount against the masks of that angle/offset.

Check: every stage of the scalar reference and of the PIE path is bit-exact with the host on all
3 frames (thresholds byte for byte, every block row's bitmaps and sums, every cell row, counts).

Cost on the whole 448x400 frame, cache-hot (360 MHz):

| frame | candidates | blocks (PIE) | prefilter (PIE) | cells (scalar) | total | thresholds |
|---|---|---|---|---|---|---|
| dump11a (arena) | 830 | 375k cycles, 2.09/px | 32k, 2.9/cell | 273k | 1.89 ms | 61k (0.17 ms) |
| dump8f (arena) | 895 | 376k | 32k | 285k | 1.92 ms | 45k |
| dump7f (monitor) | 2023 | 375k | 32k | 516k | 2.56 ms | 44k |

- The minisumo ring covers ~1/3 of the window (~60k of 179k px), so ~0.7 ms per frame is
  expected there, vs ~4.9 ms for the rect encoder + ~4.7 ms for the old edge detector.
- Scalar is ~18x slower for the block pass (39 cycles/px) and 10x for the prefilter.
- Per candidate ~240 cycles in `cell` (~150-200 instructions, IPC ~0.7).
- Measured dead ends and traps:
  - tables in RAM instead of flash: no change;
  - `fill` / `copy_from_slice` call the ROM's slow memset/memcpy (cost 60k cycles per frame in
    the tile-stats reset);
  - branchy scalar min/max over the block sums: 23 cycles per sum (mispredictions), hence the
    PIE `vmin/vmax`;
  - an inlined candidate body made the compiler spill the scan loop's registers on every word.

## 3. In the slice pipeline (`src/cell_frame.rs`, `PIPELINE` in `src/main.rs`)

`PIPELINE = Pipeline::Cells` (default; `Rects` = the binned-rects pipeline, unchanged):
- **Camera core:** at each frame's start, the thresholds come from the previous complete
  frame's tile stats (after a dropped frame the last thresholds stay; the first frame has none:
  no edgels). Each 16-row slice runs 4 block rows of the cell pass as soon as it lands, over the
  whole 448x400 window. The rect encoder is reduced to one dummy 8x8 rectangle that never runs
  (the frame state still needs one), and its self-test, benchmarks and edge detector are skipped.
- **Output per frame (`CellOut`, 47 KB, double-buffered):** the edgel map, the non-black bitmap of
  the whole frame (1 bit per pixel, px >= tn, one u16 per 4x4 block, bit c*4 + r), the black
  count of every block (0..16), and the thresholds used.
- **Hand-off:** lock-free with generations, like `edge_task`'s jobs; core 0 has one frame period
  to read a buffer.
- **Core 0:** `cells_task` sums per-kind edgel counts and all-black / no-black blocks, then runs the
  robot step (latency statistics as before).
- **Slots:** a processed capture saves the `CellOut` as is (`proc_format` 1 in the header).
  `tools/slots.py analyze` checks it against `cellref` on the saved raw frame, with the board's
  own thresholds, and writes `*_cells.png` (overlay), `*_notblack.png` (the bitmap) and
  `*_blackcount.png`.

Measured, 448x400 at 137 fps (desk scene with a monitor, ~1650 candidates per frame):

| | value |
|---|---|
| frames | all processed, none dropped or torn; core 0 gets every frame, none abandoned |
| camera core, cell pass | 3.31 ms/frame = 49% load (blocks 524k cycles, prefilter 43k, candidates 607k) |
| thresholds at frame start | <= 0.14 ms |
| last slice -> processed | avg 0.27 ms |
| core 0 summary | 0.93 ms/frame (scalar scans of the maps, report statistics only) |
| live check | 3 raw + processed frames x 3 runs: bit-exact (edgels, bitmap, counts, stats) |

- **Slower than the spike:**
  - blocks 524k vs 375k cycles: the slices arrive cold (just written by DMA);
  - ~370 cycles per candidate vs ~330, and this scene has twice the candidates.
  - Tables in RAM: no gain here either.
- **Moved to core 0:** counting all-black / no-black blocks at frame end (0.43 ms of the camera
  core).

Not done yet: restricting the pass to the ring area (~1/3 of the pixels), chaining edgels into
segments, opponent "clouds" from the non-black map.

---

# OV9281 binned, racing the beam, rectangular outputs, PSRAM slots, Embassy (ESP32-P4 rev v1.3)

Merge of `../plain-esp32-hal` (2x2 sensor binning, 640x400) and `../no-hardware-binning` (DMA into
a small ring of slice buffers, each slice processed as soon as it lands). Read their READMEs for
the esp-hal port, the rev < v3 problems, the camera register sequence and the DMA findings: all
still apply. Every number below was measured on the board unless marked as computed.

Goals (agreed plan):
- hardware binning + the DMA slice ring, but the whole processed output of a frame is kept;
- the processed output is a set of rectangles (16 bpp dx/dy/gray images), with a bin factor per
  rectangle and positions that can change at frame boundaries;
- horizontal and vertical sensor crop;
- ~10 (or more) full-size "slot frames" in PSRAM: a raw frame, or a frame's processed
  rectangles, saved instead of / besides normal processing;
- Embassy on both cores: core 1 drives the camera, processes, detects edges and sends results
  through a channel to core 0, which runs the robot logic.

Steps: 1. PSRAM spike, 2. Embassy two-core spike, 3. binned slice pipeline in Embassy,
4. rectangle encoder, 5. slot pool and capture modes, 6. results channel + edge-detection
placeholder, 7. USB dump of slots to the host, host decoder, noise analysis (ota-test protocol
integration later).

## 1. PSRAM on rev v1.3 (`src/bin/spike_psram.rs`)

esp-hal 1.2.3's P4 PSRAM driver works on the rev v1.3 unchanged, given an MPLL of 400 MHz (the
application's clock config set `mpll_clk: None` before; esp-hal's presets use 500 MHz, for
rev >= v3's 250 MHz PSRAM) and `PsramTimingParams::MHZ_200`, which is ESP-IDF's rev < v3 setting.

| | 200 MHz | 80 MHz |
|---|---|---|
| detected size | 32 MB at 0x4800_0000 | same |
| init time | 0.8 ms | |
| memory test (whole 32 MB, 2 patterns, written in full before reading) | 0 bad words | 0 bad words |
| CPU write, sequential, 2.5 MB of distinct addresses (memset, memcpy, word loop) | 86-89 MB/s | 54-67 MB/s |
| CPU read (PSRAM -> internal memcpy) | 106 MB/s | 89 MB/s |
| 256 KB frame internal -> PSRAM | 2.9 ms | 3.8 ms |
| 6656 B slice (416 x 16) internal -> PSRAM | 74 us | 96 us |
| write back + invalidate 256 KB (L1 + L2), lines already clean / dirty | 7 / 38 us | |
| internal -> internal memcpy, for comparison | 360 MB/s | |

CPU access goes through L1 and the 128 KB L2 cache line by line, and is bound by the miss latency
rather than by the PSRAM bus (2.5x the clock gives 1.3x the speed). Consequences:
- A raw capture of a cropped binned frame (~416 x 400 = 166 KB) costs ~1.9 ms of the camera core
  per frame: affordable, since a raw capture skips the processing.
- A processed capture (~140 KB of rectangles) costs ~1.6 ms per frame on top of the processing.
- To try in step 5: a memory-to-memory DMA copy (no cache line fills), if CPU copies are too slow.

## 2. Embassy on both cores (`src/bin/spike_embassy.rs`)

esp-rtos 0.4 (`esp_rtos::start` on core 0, `esp_rtos::start_second_core` for core 1) with an
Embassy executor on each core. Core 1 plays the camera core: PIE on, a TIMG1 periodic interrupt
bound from core 1 (so routed to core 1) every 146 us standing in for the DMA's per-slice interrupt
(16 binned rows at 9.1 us), one task that waits for each tick with a 50 ms timeout (the stall
watchdog), does 100 us of busy work, and every 25 ticks sends a message to a task on core 0
through an `embassy_sync` channel.

**Bug found (esp-hal, any multi-core chip): `SoftwareInterrupt::raise` hangs when the interrupt
goes to the other core.** It writes the software interrupt and then spins, with interrupts
disabled, until it reads it back as pending. Routed to the other core, the interrupt can be taken
and reset there before the raising core ever sees it pending: the loop never ends. esp-rtos raises
the other core's software interrupt whenever a task is woken across cores (a channel send from
core 1 to core 0, or core 0's timer interrupt waking core 1's executor), so both cores froze: the
raising core spins inside a critical section and the other blocks on the next one. Fix (in
`patches/esp-hal-1.2.3.patch`, `src/interrupt/software.rs`): wait for "pending" only if the
interrupt is routed to the current core. Not a rev < v3 problem; it only shows with two cores.

On the way: interrupts on core 1 themselves were fine (also with plain esp-hal,
`src/bin/spike_core1_irq.rs`); the CLIC set-up of both cores is identical. Handlers must not take
the cross-core critical section if they can be avoided (the spike clears the timer interrupt by
register; esp-hal's TIMG `clear_interrupt` also re-arms the alarm, which a raw clear must do too).
The ASSIST_DEBUG PC recording registers read 0 here even with the bus-monitor clock enabled.

With the fix (13 s run, ~6,850 interrupts/s on core 1):

| | |
|---|---|
| interrupt -> task running (core 1, same-core wake) | 9 us avg, 16-24 us max |
| PIE q registers intact across awaits, interrupts and the scheduler | 177,249 checks, 0 errors |
| missed ticks | 0 |
| stall watchdog (core 0 stops the timer once): 50 ms timeout on core 1, timer restarted | works |
| channel core 1 -> core 0 | 7 us avg when core 0 is idle (max 23 us); ~2 ms max while core 0's receiving task prints its report (blocking 115200 baud console) |

Consequences for the pipeline: the camera core can run one Embassy task woken by the DMA
interrupt; 9 us per wake is ~25 slices x 9 us = 0.23 ms per frame (to be measured with the real
work, and reduced by handling every ready slice per wake). Only that one task may use PIE on core
1 (esp-rtos does not save the q registers; nothing else touches them there).

## 3. Binned slice pipeline in Embassy (`src/main.rs`)

The no-hardware-binning pipeline moved to Embassy and to the binned sensor mode:
- core 1 runs one Embassy task (`camera_task`). It sets up the sensor, the CSI receiver and the
  DMA slice ring, then awaits slices. The DMA interrupt is bound on core 1, so it is also routed
  there; it publishes `READY` and wakes `SLICE_WAKER`. When it wakes, the task processes every
  slice that is ready. If nothing arrives for 50 ms (`STALL_US`), the task itself restarts the
  receiver: the core-0 watchdog loop is gone.
- core 0 (`#[esp_rtos::main]`) only reports: a 1 s `Ticker`, plus the preview hand-off every 10 s.
- encoder: still the no-hardware-binning ring encoder (the rectangle encoder is step 4), on
  16-row slices (16 ring slots of 7 KB).

**Binned mode with both crops** (`Sensor::set_mode_binned(w, h, x_shift, y_shift)`), on the
648x408 binned image, with the 640x400 table at offset (4,4):
- The output offset registers count binned pixels: a shift of 32 moved the preview by 32 px.
- The horizontal crop only crops the output: line time does not change.
- The vertical crop must also shrink the sensor's array window (0x3802..0x3807, plus a 4-row
  border). With an output-only crop, the sensor still reads all 408 rows, and VTS cannot go
  below ~430 whatever the output height.
- With the window cropped, a 208-row window streams at the same rates at y shifts -96, 0 and
  +96. A 208-row window is 97° of vertical field of view at 2.14 px/deg. The preview of the
  centred 208-row window matches rows 96..304 of the 400-row image.

Sensor limits, from the `SWEEP` switch with HTS 728 (= 9.10 us per line; HTS 700 never streams):

| window | VTS (blanking lines) | result |
|---|---|---|
| 448x400 | 410, 420 (+10, +20) | no stream, CSI errors |
| 448x400 | 430 (+30) | 254.8 fps |
| 448x400 | 471 (+71) | 232.9 fps |
| 448x208 | 218, 228 (+10, +20) | no stream, CSI errors |
| 448x208 | 238 (+30) | 458.9 fps |
| 448x208 | 258 (+50) | 423.8 fps |
| 448x208 | 279 (+71) | 391.8 fps |

So the sensor needs at least ~30 lines of blanking, at any height.

**Processing limits** (core 1, 448-wide window, existing encoder):

| window, VTS | fps | load | dropped frames | notes |
|---|---|---|---|---|
| 448x400, 471 | 232.7 | >100% | every other frame torn | encoder 4.8 ms/frame (27 cycles/px); with a preview requested, processing fell to 0 fps |
| 448x400, 650 | 169 | 88% | 0 | lag max 10-13 of 15 slices |
| 448x400, 700 (step-3 default) | 156.7 | 82% | 0 | lag max 10; preview at report 10 costs ~1 ms of latency, no drops |
| 448x208, 279 | 391.9 | 95% | 0 | lag max 4; frame latency 0.61 ms |

The processing work per frame is:
- encoder: profile bin 427 us, high-pass 1164 us, encode 3171 us;
- cache invalidation: 44 us;
- histogram: 154 us.

At 157 fps:
- slices take 208 us on average (384 us at most);
- the time from the last pixel in memory to the processed frame is 1.85 ms on average;
- a slice waits at most ~1.8 ms from ready to processing start. Most of that is queueing behind
  earlier slices (lag max 10): the slice ring absorbs the heavy rows at the top of the image.

Stall watchdog (`TEST_STALL_AT_REPORT`): the receiver was stopped once. The camera task
restarted it after 50 ms, losing 1 frame, and the next second was back to 157 fps.

Choices and open points:
- **Step-3 minisumo default: 448x400 at VTS 700, 157 fps** (step 4: VTS 800). That leaves ~18% of core 1 for edge
  detection; the rectangle encoder of step 4 (fewer pixels) should leave more.
- The 208-row line-follower window reaches 392 fps, but at 95% load. That load must come down,
  with fewer pixels (rectangles), a cheaper encoder or a lower rate, before edge detection fits.
- **Known weakness:** when processing is overloaded, extra work per frame (the preview copy)
  stops every frame from completing. A real overload policy (skip whole frames on purpose) comes
  with the capture modes of step 5.

## 4. Rectangle encoder (`src/rects.rs`)

The output of a frame is now a set of rectangles (`Rect { x, y, w, h, bin }`).
- **Rectangle shape and constraints:**
  - each rectangle covers window pixels x .. x + bin·w, y .. y + bin·h;
  - its output is a w x h image of the same 16 bpp dx/dy/gray pixels as before;
  - x must be a multiple of 8·bin, w of 8 and y of bin;
  - the 5x5 filter's reach and the lanes the kernels read must stay inside the window: 8 columns
    and 2 rows at the rectangle's bin;
  - overlaps are allowed.
- **Layers:**
  - each bin factor used gets its own layer: the window binned by it, with its own filter buffer
    (a rolling 5-row buffer over the layer's whole width);
  - per row, the layer bins and filters only the union of the columns of its rectangles within 2
    rows, then encodes row v − 2 of every rectangle containing it.
- **Completion:** a rectangle is complete as soon as its last row is encoded (`is_done`), while
  the rest of the frame is still arriving. The pipeline already consumes rectangles then: the
  histogram for the gray stretch and the preview.
- **Double-buffered outputs:**
  - each rectangle has two output buffers;
  - the last complete frame (`last(i)`, with its own layout) stays intact while the next is
    encoded;
  - an incomplete frame is overwritten.
- **Moving rectangles:**
  - `set_position(i, x, y)` takes effect at the next frame start (sizes and bins are fixed);
  - the per-row work is then re-planned.
- **Planning:**
  - the plan is computed once per segment between rectangle start and end rows, not per row;
  - the first, per-row version took 2.5–3.9 ms; per segment it takes 0.24–0.35 ms for the minisumo
    set and 0.03 ms for the line-follower bands.
- **Gain:**
  - the gain is flat, folded into the gray offset and scale;
  - the per-pixel gain map of the ring encoder is gone;
  - removing that stage from the kernel (8 instructions and 2 shift-register writes per block)
    took the encode kernel from 131 to 120 cycles per 8 pixels.
- **Self-test:** the PIE output is compared with the scalar reference.
  - The synthetic frames are 192x96, pushed in 16-row slices.
  - The 7 rectangles include bin 1 and bin 2 ones at all four window limits, nested overlaps and an
    8-px-wide one.
  - There are 3 pixel patterns, each with its own gain, stretch and companding settings.
  - Each rectangle is checked as soon as it reports complete.
  - A second frame moves 3 rectangles, and frame 0's outputs are checked to be byte-identical
    halfway through frame 1.
  - Result: all match. The first run found the wrong rolling-buffer slot (dy had the wrong sign).

### Rectangle sets
- **Minisumo:** `band_cover` covers the ring (lens and shadow model) with 16-row bands.
  - In each band, the runs of 8-column blocks that hold ring pixels become rectangles.
  - With `BIN2_BELOW_DEG`, blocks whose ring pixels are all nearer than that angle from the
    vertical are encoded at bin 2, in pairs of blocks.
  - Generating the set takes 0.2 s at start-up.
- **Line follower:** `column_bands` makes `LF_BANDS` = 6 bands, `LF_WIDTH` = 192 px wide (about 90°)
  over the 208-row window.
  - `HEAD_SWEEP` (a test) moves them 8 px every frame, back and forth across the window.

Covers of the 59,744-pixel ring (448x400; computed, and the first two confirmed on the board):

| bands | bin 2 below | rectangles | output px | of which bin 2 | memory (2 buffers) |
|---|---|---|---|---|---|
| 16 rows | — | 39 | 73,536 (1.23x the ring) | 0 | 287 KB |
| 16 rows | 70° (**default**) | 59 | 64,704 | 2,944 | 253 KB |
| 16 rows | 75° | 71 | 58,944 | 4,864 | 230 KB |
| 8 rows | — | 80 | 67,648 (1.13x) | 0 | 264 KB |
| 8 rows | 70° | 118 | 58,816 | 2,944 | 230 KB |
| 32 rows | — | 19 | 83,616 (1.40x) | 0 | 327 KB |

- **Bin 2 saves less than expected.** Most of the oversampled near floor is under the robot's
  shadow: only the front blade area (45–70°) and the inner edge of the sides are left. Bin 2 below
  70° saves 12% of the pixels.
- **Heap:** the minisumo encoder takes 308 KB of internal heap, with 129 KB left free. Everything
  is allocated per rectangle, so the three heap regions are no problem.

### Cost

Kernels on cache-hot buffers, in cycles per 8 output pixels: bin 1: 8.3, bin 2: 16.9, horizontal
pass: 43.7, encode: 120.1.
- The encode kernel is compute-bound: about 77 instructions in ~120 cycles.

Whole frames (benchmark, before streaming):

| set | px | us per frame | cycles per px |
|---|---|---|---|
| ring encoder of step 3 (448x400) | 63,728 | 4,800 | 27.1 |
| minisumo, all bin 1 | 73,536 | 5,211 | 25.5 |
| minisumo, bin 2 below 70° | 64,704 | 4,948 | 27.5 |
| line follower, 6 x 192 x 34 at bin 1 | 39,168 | 2,687 | 24.7 |
| line follower, 6 x 96 x 16 at bin 2 | 9,216 | 793 | 31.0 |

Streaming (core-1 load, including the histogram and the preview every 10 s):

| set, window, VTS | fps | load | dropped frames |
|---|---|---|---|
| minisumo bin 2 < 70°, 448x400, 700 | 156.6 | 86.5% | 0 (lag max 10 of 15) |
| **minisumo bin 2 < 70°, 448x400, 800 (default)** | **137.0** | **75.8%** | **0** |
| line follower bin 1, 448x208, 279 | 391.9 | 97.9% | ~40% torn |
| **line follower bin 2, 448x208, 279, re-planned every frame** | **392.0** | **35.3%** | **0** (frame start 32 µs) |

- **Minisumo:** 137 fps leaves ~24% of core 1 (1.7 ms per frame) for edge detection. 157 fps
  leaves 13%.
- **Line follower:** bin 1 needs ≤ ~300 fps. Bin 2 runs at 392 fps with two thirds of core 1 free.
- **Preview:** sampling only the rows that fall in each rectangle and slice made the preview cheap.
  The step-3 weakness (an overloaded frame with extra preview work never completes) remains for
  overloaded settings only.

## 5. Slot pool and capture modes (`src/slots.rs`)

**The pool** holds 106 slots of 308 KB in the 32 MB of PSRAM. A slot holds a 4 KB header, then
the raw frame (448 x 400 = 179,200 B), then the processed rectangles (129,408 B). Every slot has
room for both, so any slot can hold any kind of capture.
- **Header** (`SlotHeader`): magic and version, kind, capture number and index, frame number,
  time stamps of the first and last slice, the sensor window and timing, exposure, gain, the
  encoder's kernel parameters for that frame (enough to decode it or recompute it), the data
  offsets and sizes, and the rectangle table.
- **Slot states:** FREE → WRITING (the camera core allocates it) → FULL (published) → FREE
  (core 0 is done with it).
- **Commands** (`Command`): core 0 sends them through a channel, and the camera core applies them
  at the next frame start.
  - `Process` is normal processing.
  - `Capture { kind, frames }` saves the next n frames. `kind` is raw, processed, or both;
    raw-only skips the processing.
  - `Recorder { kind, frames }` keeps the last n frames in a ring of slots, until `Freeze`
    publishes them oldest first.
  - The camera core sends `CaptureDone` back, with the frame count, gaps, drops, "out of slots"
    and cancellation.

**Copies go by DMA** (DW-GDMA channel 1, memory to memory, linked-list chains).
- The camera core queues one copy per raw slice as the slice lands, and one per rectangle as it
  completes. It polls the chain at every slice, and every 100 µs while copies are pending.
- A slot is published only once its copies are done.
- Rectangle outputs are written back from the L1 cache before the DMA reads them.
- A raw slice copy that finishes after its ring slot has been reused is counted; the count was 0
  throughout.

| copy of 112 KB internal RAM → PSRAM | time | rate |
|---|---|---|
| DMA (channel 1), checked byte for byte: 0 differences | 311 µs | 368 MB/s |
| CPU (`memcpy` + write-back) | 1,644 µs | 69 MB/s |

Camera-core cost per saved frame, at 137 fps on the minisumo set:

| mode | CPU copies (first version) | DMA |
|---|---|---|
| raw (no processing) | 2.5 ms | 0.12 ms |
| processed | 1.7 ms: every other frame torn | 0.25 ms, 0 drops |
| raw + processed | every frame torn | 0.30 ms, 0 drops |
| recorder (processed) | — | 0.24 ms, 0 drops |

**End-to-end test** (`CAPTURE_TEST`): core 0 runs it while streaming and the report continues.
Result: PASSED.
1. **Raw, 10 frames:** 10 consecutive frames (gapless), frame period 7,292–7,293 µs.
2. **Processed, 10 frames:** 10 consecutive frames.
3. **Raw + processed, 5 frames:** core 0 runs the scalar reference on each saved raw frame with the
   saved kernel parameters. It reproduces all 64,704 saved rectangle pixels, in every frame.
   This checks the whole chain: sensor, DMA ring, PIE encoder, DMA copies, headers and caches.
4. **Recorder of 30 processed frames, frozen after 1 s:** the last 30 frames, consecutive, oldest
   first.
5. **More frames than slots:** 106 consecutive raw frames, then "out of slots".

**First noise figures** come from the raw captures: the binned sensor at 8x analog gain and
1.82 ms exposure, 10 frames, an indoor scene, 3 runs.
- Temporal σ is 3.3–4.3 levels at a mean of 59–63 (centre 64x64 patch), and 3.5–4.9 over the
  whole window (mean 77–81).
- The "spatial" figure (28 in the centre, 57 over the window) is mostly the scene itself. Fixed
  pattern noise needs a flat target; that's for step 7.

**Policies:**
- **Commands:** before a command is applied, the copy queue is drained, so a recorder's frames are
  complete when it is published or freed.
- **Freeze:** it patches only each slot's index and flags, in the first cache line of the header.
  Re-reading and rewriting 30 headers cost a torn frame.
- **Overload:**
  - a frame whose first slice is already 8 slices behind is skipped whole;
  - after a torn frame, the next frame is skipped whole too.
  - An overload then costs a fraction of the frames instead of all of them. This replaces the
    step-3 weakness, where a preview under overload stopped every frame from completing.

**Core 0's memory traffic and the camera core** (`STRESS_TEST`, 3 s each, at 137 fps):

| core 0 does | camera core |
|---|---|
| streaming reads of PSRAM through the cache (8 MB, ~120 MB/s) | collapses: 3 frames/s processed, all others torn or skipped |
| cache invalidation of 8 MB, repeated (34 µs each) | unaffected |
| streaming reads of internal RAM (256 KB, ~1 GB/s) | unaffected |
| PSRAM reads throttled to 64 KB per 10 ms (5 MB/s) | unaffected |
| computing in cache | unaffected |

- The stall is specific to core 0's PSRAM cache misses, not to cache thrashing in general.
- **Rule:** core 0 reads slots in bursts of at most 64 KB with a pause in between
  (`PSRAM_BURST`, `PSRAM_PAUSE`), or by DMA. The test's own header scan and noise analysis do
  this. **Corrected in step 7:** throttling is not enough. Reads at only ~300 KB/s still tear
  about one frame every 3 s, which the 3 s stress window was too short to show. Bulk reads must
  go by DMA (`dump::dma_read`).
- The one torn frame left in the test came from an unthrottled read: the sparse preview of a
  saved slot.
- A USB dump (step 7) needs far less than 5 MB/s.

## 6. Results channel and edge-detection placeholder (`src/results.rs`)

**Interface:** every processed frame produces a `FrameResult`:
- sequence number, frame number;
- times: last slice in memory, result published, and the camera core's encode, edge and copy times;
- gray stretch range;
- per rectangle (first 64): position, edge count and edge centroid.

It is published through an embassy-sync `Signal`, `RESULTS`: the latest result wins, and core 0
detects missed results from gaps in `seq`. Core 0 sends commands back through `COMMANDS`; the new
one is `Command::MoveX { first, last, x }` (move rectangles to column x from the next frame).

**Placeholder "edge detection":** per rectangle, the pixels with |q(dx)| + |q(dy)| ≥ 8 (companded
units), their count and centroid. It runs on the camera core as soon as a rectangle is complete.
- **Scalar** (`edge_stats`, kept as the reference): 27.7 cycles/px, 5.0 ms per minisumo frame,
  as much as the encoder. Every minisumo frame was then torn.
- **PIE** (`edge_count_rows` in `asm/ring_pie.S`, wrapped by `edge_stats_pie`): 8 pixels per
  vector, 14 instructions. Per-lane counts plus two running sums give the exact centroid sums in
  Rust (calls are split by rows so the 16-bit lanes cannot overflow). It matches the scalar
  reference in all 56 start-up cases (random outputs, 7 shapes, 8 thresholds including 0 and 63).
  Cost: **3.3–3.8 cycles/px**: 0.69 ms per minisumo frame (64,704 px), 0.09 ms per line-follower
  frame (9,216 px).

**Core 0:** `robot_task` consumes the results (statistics now, robot logic later). It runs on its
own interrupt executor (`InterruptExecutor<2>`, `FROM_CPU_INTR2`, priority 2). In the thread-mode
executor it shared core 0 with the report printing and the capture test, and it missed 5–6
results per second (up to 61 during the capture test), with hand-off delays up to 7 ms.

*Superseded (edge detection on core 0):* the robot logic is now `robot::Logic::step`, a plain
function the edge task calls as soon as a frame's last rectangle is detected, in the same loop
(no triple buffer, no robot executor). The robot can only decide on a whole frame, so there is
nothing to preempt the detector for, and no hand-off to wait for.

**Measured** (30 s runs, capture test included and PASSED):

| | Minisumo, 59 rects, 137 fps | Line follower, 6 rects bin 2, 392 fps |
|---|---|---|
| frame period | 7.29 ms | 2.55 ms |
| encode / edges per frame | 5.02 ms / 0.73 ms | 0.76 ms / 0.09 ms |
| camera-core load | 86% | 40% |
| results missed on core 0 | 0 | 0 |
| last slice in memory → result on core 0 | avg 2.92 ms, max 3.0–4.3 ms | avg 94 µs, max 98–149 µs |
| result published → core 0 (hand-off) | 14 µs (max 80 µs under the capture test) | 14 µs |
| core-0 move → applied | — | always the next frame |
| dropped / torn frames | 0 (4 during the capture test) | 0 |

- **Minisumo latency:** the 2.9 ms is a processing backlog, not the channel. The top slices
  (image top = far floor) are the heaviest, so processing runs up to 12 slices behind the DMA and
  catches up only after the frame ends.
- **Line follower:** the core-0 head sweep (`HEAD_SWEEP`, now driven by `MoveX` after each result
  instead of inside the camera core) moves all 6 bands by 16 px every frame. The camera core
  re-plans 392 times per second (32 µs max), and every move lands on the next frame: the shortest
  possible loop.
- **Budget:** the minisumo at 137 fps keeps 13–15% of core 1 idle, with 0.12–0.30 ms of slot
  copies per saved frame on top. A real edge detector must stay close to the placeholder's cost,
  or the frame rate must come down (157 fps was already 86% load without edges).

## 7. USB dump of slots, host decoder, noise analysis (`src/dump.rs`, `tools/slots.py`)

**Scene:** the camera sat on a desk looking at a monitor (70° lens): text, a bright lamp, the
screen bezel. That is nothing like the robot's floor, but none of the checks below depend on the
scene. The photon-transfer analysis uses only flat pixels, so scene edges cannot inflate it.

**Link:** the console is UART0 through the board's CH343, at 115200 baud from the bootloader.
That is ~11 KB/s: 16 s per raw frame.
- At start-up the app reprograms UART0 to **4 Mbaud** (`CONSOLE_BAUD`), using esp-hal's `UartTx`
  and then forgetting it. Printing still goes through the ROM, and the bootloader's lines are
  lost.
- `scratchpad/run.sh` monitors at that rate (`espflash --monitor-baud`).
- Measured: **292 KB/s of slot data** (390 KB/s of base64 on the wire, the line's limit): 0.6 s
  per raw frame, 1.0 s per raw + processed frame.

**Format:** text lines between the log lines. Each slot is a `#S` line, then `#D` lines (≤ 768
bytes of a section each: header, raw, processed), then `#E`. The data is base64 with `.` for
`x`, because espflash's monitor rewrites `0x…` addresses. Each line carries a CRC-32, and the
whole slot carries one at the end. `DUMP_TEST` captures 16 raw frames, then 3 raw + processed
frames, and dumps each capture.

**Reading slots without disturbing the camera core:** the first version read the slot through
the cache at the console's pace (~300 KB/s, in 768-byte bursts).

| core 0 during the dump | torn frames on the camera core |
|---|---|
| no dump (baseline) | 0 in 17 s |
| CPU reads of the slots + printing | 4 in 14 s |
| CPU reads of the slots, no printing | 5 in 14 s |
| no reads (encoding zeros), with printing pace and the same cache invalidations | 0 in 14 s |
| **DMA reads (DW-GDMA channel 2) into a 12 KB internal buffer** + printing | **0 in 45 s** |

- Even sparse PSRAM reads through the cache by core 0 tear frames. The step-5 rule ("throttle
  to 64 KB per 10 ms") was too weak.
- Confirmed again after the revert (run step7-h): DMA reads, 0 torn frames, 19 of 19 slots,
  0 reference mismatches.
- **Why reads from internal RAM don't hurt, but PSRAM reads through the cache do.** I first
  suspected instruction fetch: the camera core's code runs from flash through the same cache.
  Experiment: the whole hot path in internal RAM (an esp-hal `rwtext_hook.x`, ~39 KB of `.rwtext`: the
  slice task, the encoder, the PIE kernels, the DMA handler, the executor, timer and lock code),
  then the CPU-read dump, 3 times over (41 s).
  - **Result: 17 torn frames, the same rate as with the code in flash.** The lag rose from 12 to
    14–15 slices (16 = torn), and the slowest slice from ~355 to 500–790 µs. Average load was
    unchanged: core 1 was stalled now and then, not slowed throughout.
  - **Cause, according to ESP-IDF's P4 cache code:** each core has its own L1 instruction cache
    (`Cache_*_L1_CORE0_ICache`…), but there is one L1 data cache for both cores
    (`Cache_*_L1_DCache_*`, no core id), and internal RAM is also reached through it
    (`SOC_CACHE_INTERNAL_MEM_VIA_L1CACHE`). Every data access of the camera core, slices and
    encoder buffers included, goes through the cache that core 0's PSRAM misses occupy.
  - **This explains all the measurements so far:**
    - core 0's internal-RAM misses are short, so they are harmless;
    - core 0's PSRAM misses are long, so they stall core 1;
    - a DMA doesn't use the cache, so it is harmless.
  - Reverted and removed: it cost ~36 KB of heap and changed no timing (kernel cycles within 0.6
    per 8 lanes).
  - What remains from the experiment: the steady state is now its own task (`slice_task`), with
    the frame state boxed. The camera task's static future shrank from 11.9 KB to 0.5 KB; the main
    stack grew from 17.7 to 23 KB.
- Channel 2 is configured anew for every block (`camera::m2m2_*`), because `csi_init` resets the
  whole controller. A read in flight during a receiver restart times out and is retried.

**Host tool:**

```
scratchpad/run.sh binned-rects step7-f 48
tools/slots.py extract scratchpad/step7-f.log scratchpad/dump7f   # -> c<capture>_<index>.npz
tools/slots.py analyze scratchpad/dump7f                          # -> report.md, PNGs
```

`analyze` writes:
- the first frame of each capture as PNGs: raw, mean and σ maps, and gray/dx/dy mosaics of the
  rectangles at window scale;
- a capture check: consecutive frames, follows flags, frame periods;
- an independent **numpy port of the encoder reference**, compared pixel by pixel with each saved
  processed frame;
- the noise analysis below.

**Results** (run step7-f; 0 bad lines, 19 of 19 slots complete):
- **Reference check:** 3 × 64,704 processed pixels, **0 differ**. A host implementation now agrees
  with the PIE encoder, on top of the board's own scalar reference (step 5).
- **Captures:** 16 + 3 consecutive frames, follows flags consistent, periods 7,291–7,293 µs.
- **Noise** (binned 448x400, exposure 199 lines = 1.82 ms, analog gain 0x80 = 8x; 16 frames):

| measure | value |
|---|---|
| frame-mean fluctuation (screen flicker, global gain) | 0.04–0.08 DN: negligible at this exposure |
| temporal σ, flat pixels (45% of the window) | 2.57 DN |
| temporal σ on scene edges (≥ 6 DN/px) | 4.4–5.4 DN: sub-pixel motion (desk, screen), not sensor noise |
| photon transfer, flat pixels, means 29–148 DN | variance = −1.0 + 0.138 × mean: **0.138 DN per electron (7.2 e⁻/DN)**, zero at 7.5 DN (≈ black level) |
| row noise (std of per-frame row means) | 0.165 DN, white-noise expectation 0.155: no row noise |
| column noise | 0.159 DN vs 0.164 (another run: 0.34 vs 0.17, an unstable component) |
| encoder derivatives, bin 1 | σ ≈ 118–120 filter units: q ≈ 1 / 3 / 5 at 1 / 2 / 3 σ |
| encoder derivatives, bin 2 | σ ≈ 55 filter units: q ≈ 0 / 1 / 2 |

- The derivative noise is ~3x what the companding was designed for (the code assumed ~40). The
  fine step of 64 is ~0.5 σ at bin 1, so the lowest levels of q mostly encode noise.
- Placeholder threshold |q(dx)| + |q(dy)| ≥ 8, with noise alone (simulated from the measured σ):
  0.24% of pixels at bin 1 (~150 per minisumo frame), none at bin 2. At bin 2 a threshold of 4
  would still be clean (0.06%).
- **Decision for later:** the companding (knee 1024, fine 64) should become coarser at bin 1, or
  the gain lower, or bin 1 accepted as noisier. These numbers say how much.
- Not measured: fixed-pattern noise (needs a flat target) and a dark frame (needs the lens
  covered).
