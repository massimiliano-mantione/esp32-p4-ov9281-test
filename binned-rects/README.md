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
placeholder, 7. USB dump of slots to the host (ota-test protocol integration later).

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
