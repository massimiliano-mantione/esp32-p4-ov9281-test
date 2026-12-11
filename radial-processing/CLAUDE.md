# radial-processing: polar (ray-wise) processing of the fisheye image (P4 rev v1.3)

Copy of `../cell-edgels` (everything below the line is its CLAUDE.md, then binned-rects'). README.md's
first sections describe this experiment.
- Host prototype: `tools/radial.py` (float; polar resampling, runs per ray, dohyo circle fit +
  obstacle spans), `tools/fisheye_sim.py` (synthetic fisheye frames with truth in
  `testdata/synth/`; regenerate after changing the lens/robot model). The lens/robot constants
  mirror `ring_geometry()` in src/main.rs: keep them in step.
- The spec is `tools/radialref.py` (integer, bit-exact with the board). `radialref.py export`
  regenerates `src/radial_tables.rs` (do not edit), `scratchpad/vectors/radial_lut.bin` (needed
  by the main build too) and the spike vectors. Re-export after any spec change and keep the
  constants in `src/radial.rs` / `src/radial_fit.rs` in step.
- The test frames in `testdata/*.png` are not fisheye: use `testdata/synth/` for geometry and
  accuracy, the real frames for noise and clutter.
- Board: `src/radial.rs` (scatter, normalise, runs, floor stats), `src/radial_fit.rs` (core 0
  circle fit + spans, f32, `fsqrt.s` via asm), kernels `asm/radial_pie.S`. `spike_radial` checks
  scalar + kernels + core 0 against the vectors and prints costs (give run.sh 100 s).
- `PIPELINE = Radial` (default): `src/radial_frame.rs` (camera-core `RadialState`, double-buffered
  `RadialOut` to core 0's `radial_task`, levels back via a seqlock). Big core-0 structs are built
  in place on the heap (`interp_boxed`): a `Box::new` of `Interp` overflowed core 0's stack.
- Building all bins needs `python3 tools/cellref.py export` (spike_cells' vectors).

---

# cell-edgels: cell-based edge detection on raw binned slices (P4 rev v1.3)

Copy of `../binned-rects` (everything below the line is its CLAUDE.md and still applies to the
camera pipeline). README.md's first sections describe this experiment: read them first.
- The spec is `tools/cellref.py` (integer, bit-exact with the board); `tools/cells.py` is the
  host prototype/visualiser; `testdata/` the raw test frames.
- `python3 tools/cellref.py export` regenerates `src/cell_tables.rs` (do not edit it) and the
  board vectors in `scratchpad/vectors/` (needed to build `spike_cells`). Re-export after any
  change to the spec's tables or parameters, and keep `src/cells.rs` constants in step.
- Board code: `src/cells.rs` (no_std, core only), kernels `asm/cells_pie.S` (in build.rs's list).
  `spike_cells` checks scalar + PIE against the vectors and prints cycles per phase.
- In-block bit order is column-major (bit c*4 + r): the PIE kernel's natural order.
- `PIPELINE` in main.rs: `Cells` (default) runs the cell pass on each slice (`src/cell_frame.rs`:
  camera-core `CellState`, double-buffered `CellOut` handed to core 0's `cells_task`); `Rects`
  is the old encoder + edge detector. In Cells mode the encoder holds one dummy rect, never run.
- `CellOut` is saved as is in processed slots (`proc_format` 1): keep `tools/slots.py
  decode_cells` in step with its layout. `slots.py analyze` checks live frames vs cellref.
- Avoid per-frame scalar scans of whole maps on the camera core (0.4 ms each): do them on core 0.
- Spike flashing (~650 KB) needs ~40 s: give run.sh >= 90 s.

---

# binned-rects: OV9281 binned, racing the beam, rectangle outputs, PSRAM slots, Embassy (P4 rev v1.3)

Merge of `../plain-esp32-hal` (2x2 sensor binning) and `../no-hardware-binning` (DMA slice ring),
being built step by step (plan and results in README.md: read it first). Steps 1-7 are done
(spikes, binned slice pipeline in Embassy, rectangle encoder, PSRAM slot pool and capture modes,
results channel + edge placeholder, USB dump + host decoder + noise analysis). Next steps are the
user's call (ota-test protocol integration, real edge detection, companding retune).

## Program structure (steps 4-7)
- Core 0 `#[esp_rtos::main]`: clocks (MPLL 400), heaps, `esp_rtos::start`, starts core 1
  (`start_second_core`: PIE on, Embassy executor, `camera_task`), waits for `STREAMING`, then
  `report_loop` (1 s Ticker, preview every 10 s via `PREVIEW_STATE`). No watchdog loop here.
- Core 1 `camera_task(hw, spawner)` -> `camera_main` (set-up), which spawns `slice_task` (the
  steady state, `slice_loop`, with the boxed `FrameState`, which keeps the set-up's static future
  small). Set-up in `camera_main`: rectangle encoder self-test, kernel cycles, benchmarks
  (the other bin choice first, dropped: both do not fit), LDO, sensor, binds `on_dma`/`on_csi_error`
  (bound on core 1 = routed to core 1), `configure_sensor` + `start_receiver` + stream, then the
  slice loop: `wait_ready` (SLICE_WAKER, 50 ms timeout -> `restart_receiver`, READY renumbered to a
  multiple of `RESTART_ALIGN`). Slice n -> ring slot n % SLOTS, frame n / slices_per_frame.
  `FrameState`: `start` (position changes, re-plan), `process` (push rows, consume completed
  rectangles: histogram, preview), `finish`.
- `rects.rs`: `Rect`, `RectEncoder` (layers per bin, per-segment plan, double-buffered per-rect
  outputs, `is_done`, `last`, `set_position`), parameters (companding, stretch, flat gain folded
  into OFF/SC), scalar reference, set generators `band_cover` (minisumo) and `column_bands` (line
  follower), `kernel_cycles`. Kernels in `asm/ring_pie.S` (names kept from the ring encoder).
- `slots.rs`: PSRAM slot pool (106 x 308 KB: header + raw + processed), states FREE/WRITING/FULL,
  `SlotHeader` (incl. kernel params and rect table), `Command` (Process/Capture/Recorder/Freeze,
  via `COMMANDS`) and `CaptureDone` (via `EVENTS`). PSRAM is set up on core 0 (`Psram::new`,
  MHZ_200) and handed to core 1 in `CameraHw`.
- Capture on the camera core: `Capture` (state machine, deferred publishing), `Copier` (DW-GDMA
  channel 1 mem2mem chains, `camera::m2m_*`, polled each slice and every `COPY_POLL_US` while
  pending; `COPY_DMA = false` = CPU copies). Commands are applied at frame starts after draining
  the copier. Overload policy: skip a frame whose first slice lags >= `SKIP_LAG`, and the frame
  after a torn one.
- Core 0 `capture_test` task (`CAPTURE_TEST`): raw, processed, both (reference check of the saved
  rects against the saved raw frame), recorder + freeze, pool limit; `STRESS_TEST`.
- `results.rs`: `FrameResult`/`RectResult` (per-rect counts + up to 160 segments; one boxed
  result in the edge task, built in place and handed to the robot step), `FrameEdges`
  (detector + params + tables + edgel budget), `check_edges` (PIE vs scalar masks at start-up). `Command::MoveX` moves rectangles (applied in `FrameState::start`).
- Edge detection (step 8, `edges.rs`, kernels in `asm/edges_pie.S`) runs on core 0: `edge_task.rs`
  (`InterruptExecutor<3>` on FROM_CPU_INTR3, priority 1; PIE enabled on core 0). The camera core
  describes each frame in a `Job` per encoder output buffer (`JobWriter`: start / rect_done +
  notify / finish), with a generation per job; core 0 abandons a frame whose job changes under it.
  Core 0 also writes the segments into saved slots (sets `edges_bytes` after the camera core's
  header). The detector is built and benchmarked on the camera core at set-up, then handed over
  (`set_detector`). `tools/slots.py edges` checks board vs host (`tools/edges-host`, same edges.rs).
- Robot logic: `robot.rs`, `Logic::step(&FrameResult)`, synchronous, called by `edge_task` right
  after a frame's last rectangle (same loop: no executor, no channel, no preemption of the
  detector; the step must stay short and never wait). It keeps the statistics the report prints
  (`robot::STEPS`, latency last slice -> step, step time) and drives the line-follower
  `HEAD_SWEEP` via `MoveX` (applied on the next frame). The robot used to be a separate task on an
  `InterruptExecutor<2>` (priority 2) fed by a triple buffer.
- Console (step 7): UART0 (CH343) reprogrammed to `CONSOLE_BAUD` = 4 Mbaud at start-up (esp-hal
  `UartTx`, forgotten; printing stays on the ROM). `scratchpad/run.sh` passes `--monitor-baud`
  for binned-rects only (spikes stay at 115200). Bootloader lines are lost.
- `dump.rs` (step 7): `dump_slot` prints `#S/#D/#E` lines (base64 with `.` for `x`, CRC-32 per
  line and per slot), reading slots by DMA channel 2 (`dma_read`, `camera::m2m2_*`) 12 KB at a
  time into a heap buffer. Core 0 `dump_test` (`DUMP_TEST`): 16 raw + 3 raw+processed frames.
- `tools/slots.py`: `extract <log> <dir>` (npz per slot), `analyze <dir>` (PNGs, numpy port of
  the encoder reference vs saved processed pixels, noise + photon transfer + derivative noise,
  `report.md`). Needs numpy + Pillow. Give run.sh >= 45 s for a whole dump test.
- `ring.rs`: only the lens/robot model now (`RingGeometry`, `Occluder`, `scan_row`).
- `sensor.rs`: `set_mode_binned(w, h, x_shift, y_shift)` on the 648x408 binned image (offsets in
  binned px); the vertical crop also shrinks the array window (needed to raise the frame rate).
- Config consts at the top of main.rs: `ROBOT` (Minisumo 448x400 VTS 800 = 137 fps / LineFollower
  448x208 VTS 279 = 392 fps) selects HEIGHT/VTS/rect set; `BAND_ROWS`, `BIN2_BELOW_DEG`, `LF_*`,
  `HEAD_SWEEP`; HTS 728, SLICE_ROWS 16, SLOTS 16; switches `SWEEP`, `TEST_STALL_AT_REPORT`.
- Minimum blanking: ~30 lines (VTS >= height + 30) at any height; HTS < 728 never streams.
- Rect constraints: x multiple of 8*bin, w of 8, y of bin; x/bin >= 8, x/bin + w + 8 <= W/bin,
  y/bin >= 2, y/bin + h + 2 <= H/bin. Rolling H buffer slot for encoding layer row v-2 after
  filtering row v starts at (v - 4) % 5.

## Spikes (separate binaries: `scratchpad/run.sh <bin> <log> [seconds]`)
- `spike_psram`: esp-hal PSRAM driver on rev v1.3 (needs `mpll_clk: Some(MpllClkConfig::_400)` and
  `PsramTimingParams::MHZ_200`), memory test, copy bandwidth.
- `spike_embassy`: esp-rtos + Embassy on both cores, core 1 = camera core (PIE, own interrupt,
  stall timeout, channel to core 0). `spike_core1_irq`: core-1 interrupt with plain esp-hal.
- `asm/pie_spike.S`: q-register load/store helpers; build.rs assembles every listed asm/*.S.

## New traps
- Edge detection cost (step 8): ~1.17 ms per frame fixed (59 rects: PIE masks ~1 ms, the rest
  per rect), plus ~1.5 us per edgel (scalar chaining: ~280 instructions per edgel at IPC ~0.5;
  floats vs integers, opt-level 3 vs "s", a branchless neighbour mask and inlining `join` made no
  difference or were slower). Too much for the camera core at 137 fps; core 0 ~64% at ~2260
  edgels (4.7 ms per frame). `edges::PROFILE_PHASES` turns on the phase counters.
- memset/memcpy link to the ROM's (0x4fc0_02xx): ~700 B of `fill`s and array zeroing per rect in
  the edge detector cost ~1400 cycles per rect; removing them (row tags for the label rows, border
  rows zeroed by the PIE kernel, a kept `found`) saved ~80k cycles per frame. Avoid small
  per-call fills in hot paths.
- On core 0 a priority-2 interrupt executor did not preempt the priority-1 one (hand-off 3.7 ms
  until the edge task yielded; cause not found): don't count on executor preemption on core 0.
- PIE scalar operands are x8..x15 only (a0-a5, s0, s1): `esp.movx.w.sar t0` does not assemble.
- Scalar loops over encoder outputs cost ~28 cycles/px even cache-hot: per-pixel work on a whole
  frame must be PIE.
- Core 0 reading PSRAM through the cache disturbs the camera core: streaming (~120 MB/s) stalls
  it, and even ~300 KB/s in small bursts tears ~1 frame every 3 s (step 7). Cause: the L1 data
  cache is shared by both cores (internal RAM goes through it too), so core 0's slow PSRAM
  misses stall core 1's data accesses. Moving the camera core's code to RAM (tried with an esp-hal
  rwtext hook, removed) did not help. Bulk slot reads on
  core 0 go by DMA channel 2 (`dump::dma_read`). The capture test's CPU reads (headers, noise,
  reference check, slot preview) still tear the odd frame: test code only. Internal-RAM traffic
  and cache invalidations are harmless.
- A static buffer of 12 KB in .bss made the link fail ("Main stack is smaller than 8192 bytes"):
  big core-0 buffers go on the heap.
- Slot cache rules: data in slots is written by DMA, so readers invalidate L1+L2 (never write
  back over it); the camera core writes headers by CPU and writes them back (L1+L2); rect outputs
  are written back (L1) before the DMA reads them. `csi_init` resets the whole DW-GDMA (ch 1 too:
  `Copier::reset` after a receiver restart).
- Core 0 heap is the shared heap (~129 KB free with the minisumo encoder): don't collect
  `SlotHeader`s (2.6 KB each) in Vecs.
- esp-hal's `SoftwareInterrupt::raise` hung when raising the other core's interrupt (froze both
  cores on any cross-core Embassy wake): fixed in patches/esp-hal-1.2.3.patch. Re-run
  `./vendor.sh` only with that patch in place.
- Avoid the cross-core critical section in interrupt handlers; a raw TIMG interrupt clear must
  also re-set `alarm_en` (esp-hal's `clear_interrupt` re-arms the alarm).
- The camera task's `seen = TICKS.load()` starts after the ticks: don't infer a hang from a
  missing "first tick" print.

---

(Below: the no-hardware-binning CLAUDE.md. Its program structure is superseded by the section
above (the ring encoder, `ring.rs` encoder parts and probe.rs are gone); camera.rs notes and the
traps still apply.)

# OV9281 full resolution "racing the beam" (ESP32-P4 rev v1.3, bare metal, esp-hal)

Variant of `../plain-esp32-hal` (its CLAUDE.md and README apply: esp-hal port, rev < v3 traps,
build). Here: no sensor binning, 832x800 crop, DMA into a ring of slice buffers, full-resolution
ring encoder on one core. README.md has all the measurements and the reasons: read it first.

## Program structure
- Core 0 (`main`): init (clocks, heaps, ring encoder set-up ~0.55 s, LDO, sensor full-res mode),
  starts core 1, then CSI/ISP + DMA slice ring (`start_receiver`) and streaming, then
  `report_loop` (1 s report, previews every 10 s, stall watchdog every 5 ms). Interrupts on core
  0: `on_dma` (block done = one slice in memory -> `READY`), `on_csi_error`.
- Core 1 (`processing_core`): PIE on, self-test (10 cases, 4 of them sliced output with an
  occluder), benchmark (per-slice times, overheads, kernel profile), then polls `READY`: slice n
  is in slot n % SLOTS, frame n / SLICES. Skipped/torn slices drop the frame.
- `camera.rs`: DMA has two modes: `dma_single` (one block per frame/bridge block) and `dma_ring`
  (circular linked list; `dma_isr` re-validates each consumed item). Bridge: `burst_words`,
  `block_bursts` (= `dmablk_size`), ISP clock divider in `CsiConfig`.
- `ring.rs`: `RingGeometry` + `Occluder` (lens + robot shadow model) -> spans; `out_slice_rows`
  > 0 = ping-pong output slices (`out_slices_done`, `out_slice`, `sample_out_slice`), flat gain.
- `sensor.rs`: `set_mode_full(width, x_shift)` = 640x400 table with the 720p table's
  binning/BLC registers and a crop by output size/offset.
- `probe.rs`: the DMA probes that established how the bridge splits blocks (`PROBE`).
- Memory: slots + heap in `.high_ram`, heap in `.bss` (100 KB) and in `.dram2` (the
  bootloader's 60 KB, NOLOAD, new `ld/p4v1.x` section).

## Build, flash, run
- `scratchpad/flash.sh <logname> [seconds]` (builds, flashes, captures `scratchpad/<logname>.log`).
  Flashing takes ~15-25 s: give >= 25 s for a first report, >= 40 s for a preview.
- Switches in `main.rs`: `SWEEP` (sensor limits), `PROBE`, `TEST_STALL_AT_REPORT`, `DEBUG_DMA`.

## Traps (learned the hard way)
- Full resolution needs >= ~840..870 VTS (40..70 lines of blanking): below that the stream does
  not slow down, it stops for good (the bridge never flushes the tail of a frame without end; the
  DMA waits forever). The watchdog restarts the receiver after 50 ms without slices.
- HTS < 728 never streams. The frame-rate limit is processing, not the sensor: shorter lines make
  the heavy front slices (image top) outrun the 10-slice slack even with lots of blanking.
- DMA/bridge registers fault until `csi_init` has enabled their clocks: no `csi_stop` before it.
- DW-GDMA status bits 3/4 (transaction complete) fire per burst: keep them out of the enabled
  status (`dma_init`), or polling sees hundreds of events per block.
- The DMA clears each link-list item's valid bit when it writes it back: set it again (dma_isr).
- Heap: the big encoder buffers (2 x 40.5 KB output, 48 KB filter rows) need contiguous blocks;
  40-row slices did not fit. Check `encoder.memory()` / heap stats when changing slices or ring.
- Scalar loops over the encoder output miss the cache (~54 cycles per sample): the histogram
  samples 1 pixel in 64 (1 in 8 cost 1.7 ms per frame).
