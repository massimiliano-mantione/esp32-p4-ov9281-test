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
