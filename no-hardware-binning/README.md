# OV9281 at full resolution, processed "racing the beam" (ESP32-P4 rev v1.3, bare metal)

A variant of `../plain-esp32-hal` (read its README for the esp-hal port, the rev < v3 problems and
the camera register sequence: all still apply). The goal of this experiment: drop the sensor's
2x2 binning to get the full resolution far from the robot, which makes a frame too big for RAM,
so the DMA writes it in slices into a small ring of buffers and each slice is processed as soon
as it lands. The question was how fast this can run on one core, on the pixels the robot will
really use. Every number below was measured on the board unless marked as computed.

## 1. Results

| | value |
|---|---|
| sensor mode | 832x800 RAW8, full resolution (no binning, no skipping), cropped to the image circle |
| receive path alone (sensor + CSI + DMA slices) | up to **129.2 fps** (HTS 728, VTS 850), 0 errors |
| ring encoded | 247,600 output pixels per frame (the floor the robot does not hide, out to the horizon) |
| ring encoder, one frame, one core | **12.05 ms** (17.7 cycles per output pixel; bin 2 at 640x400 was 21.8) |
| highest rate with every frame processed | **78.4 fps** (HTS 1200, VTS 850): 0 dropped frames over 126 s, core 1 at 98.5 % |
| with margin | 74.1 fps (VTS 900): 0 drops, core 1 at 93 % |
| latency, last pixel in memory -> frame encoded | 1.27 ms avg, 1.31 ms max (at 74-78 fps) |
| latency, slice in memory -> slice encoded | 1.71 ms avg, 2.64 ms max |
| slot ring occupancy, max | 5 of the 10 slices of slack |
| memory | 11 slices of 32 rows (26,624 B each, 293 KB); encoder 190 KB; 69 KB of heap left |

What limits the frame rate is processing, not the sensor: one core needs 12.05 ms for the
encoder plus ~0.5 ms of per-slice overhead per frame, so ~80 fps is the ceiling at 100 % load.
And because the work is very uneven along the frame (the front of the robot, at the top of the
image, carries 3x the pixels of the sides), the line time has to be stretched (15 us instead of
the possible 9.1 us) so that the heavy slices do not outrun the slot ring.

## 2. Build and run

As in `../plain-esp32-hal`: `./vendor.sh` once (the `vendor/` copy is already there if this
directory was copied with it), then `cargo run --release`, or non-interactively
`scratchpad/flash.sh <logname> [seconds]` (gitignored). Use >= 40 s for a run that should
include a preview (first report ~2.3 s after boot, previews every 10 s). Switches in `main.rs`:

| constant | what it does |
|---|---|
| `SWEEP` | measure the sensor/receiver limits over `SWEEP_HTS` x `SWEEP_VTS` instead of running the pipeline |
| `PROBE` | the DMA probes of `probe.rs` (in the 640x400 binned mode), instead of the pipeline |
| `TEST_STALL_AT_REPORT` | stop the receiver once at that report, to test the stall watchdog |
| `DEBUG_DMA` | log DMA channel and CSI bridge state with every report |
| `HTS`, `VTS`, `EXPOSURE_US`, `GAIN`, `ISP_DIV` | sensor timing, exposure, ISP clock |
| `SLICE_ROWS`, `SLOTS` | slice size and ring depth |
| `PX_PER_DEG`, `CAMERA_HEIGHT`, `ROBOT_*`, `SLOPE_FROM` | lens and robot model of the ring |

## 3. Optics and the encoded area

Lens: M12, f = 0.76 mm, 222 degrees on 1/3.2". On the OV9281 (3 um pixels) it gives 187 degrees
over the 800 rows: **4.28 px per degree** (computed; equidistant model, r = 245.2 px x angle),
90 degrees at r = 385 px. The circle (r ~467 px at its edge) is clipped at the top and bottom
of the sensor only beyond ~93 degrees, i.e. above the horizon.

Model (all in `ring_geometry`): camera at the centre of the robot, 50 mm above the floor; robot
a 100x100 mm block 30 mm high; its front slopes from the centre line down to the blade tip on the
floor. The robot's outline projected from the camera onto the floor is its shadow (a convex
polygon: lines project to lines): (+-125, -125), (+-125, 0), (+-50, 50) mm. A pixel is encoded if
the floor point it sees is outside the shadow and it is below the horizon. This gives (computed):

| direction | floor visible from | angle | r (px) |
|---|---|---|---|
| ahead (blade tip) | 50 mm | 45 deg | 193 |
| front corners | 71 mm | 55 deg | 234 |
| sides | 125 mm | 68 deg | 292 |
| back corners | 177 mm | 74 deg | 318 |
| everywhere, out to | horizon | 90 deg | 385 |

Ground resolution, radial (computed, 245 px/rad, h = 50 mm): 1.5 mm/px at 125 mm, 3.5 mm/px at
200 mm, 10 mm/px at 350 mm (the arena radius: the binned 640x400 mode gave 20), 40 mm/px at
700 mm. The band 86..90 degrees (beyond the arena's diameter) is kept for the opponent: a robot 25
mm high or more at distance d covers atan(d/50)..atan(d/25), and up to and beyond the horizon if it
is taller than the camera.

Robot front = image up, so the expensive part of the ring is at the top of the frame. Output rows
770, 247,600 pixels, at most 2 spans per row, set-up 0.55 s (the per-pixel lens/shadow test costs
~1800 cycles, so the spans are found coarse to fine: every 8 px, and per pixel only where the
result changes; 3.3 s when testing every pixel).

The crop: 832 columns centred on the array (`X_SHIFT` moves it for a decentred lens; the lens
centre in crop coordinates follows). The encoder keeps 24 px from the edges, the ring reaches
31..801. 832 = 13 cache lines per row.

## 4. Sensor: full-resolution mode and its limits

`Sensor::set_mode_full` loads esp_cam_sensor's 640x400 table with the registers that its
1280x720 table changes set to the 720p values (binning off: 0x3820 = 0x40, 0x3821 = 0x00; no
skipping: 0x3814/0x3815 = 0x11; BLC lines 0x4008/0x4009/0x400d; 0x3778, 0x4507, 0x4509), but with
the whole 816-row array as window (like the 640x400 table), output 832x800 at offset
(232, 8). The crop through the output offset works (image and ring previews are right).

Measured limits (`SWEEP`, 0.3 s per setting, the receive path restarted for each; "frame rate"
from the DMA's slice count):

| HTS (line time) | lowest VTS streaming at the nominal rate | fps there | VTS tried that never streamed |
|---|---|---|---|
| 650 (8.1 us), 700 (8.75 us) | none | - | 810..1100 |
| 728 (9.1 us) | 840 (850: also without the start-up error) | 130.5 (129.2) | 810..830 |
| 800 (10 us) | 840 | 118.8 | 810..830 |
| 850 (10.6 us) | 870 | 107.9 | 810..850 |
| 900 (11.25 us) | 870 | 101.9 | 810..850 |
| 1000 (12.5 us) | 870 | 91.9 | 810..850 |
| 1200 (15 us, not swept) | 850 ran for 126 s | 78.4 | - |

- The line-time limit is the same as in binned mode (HTS 728); shorter lines kill the stream.
- Full resolution needs 40..100 lines of vertical blanking (binned mode: 71 lines at VTS 471,
  and it worked with less). Below that the stream does not slow down, it **stops**: CSI "frame
  boundary" errors (FS/FE packets), the first frame never ends, the CSI bridge keeps the frame's
  last 2 KB in its FIFO (no end of frame, so no flush) and the DMA waits for them forever. In the
  first try (HTS 728, VTS 830) there were also packet and CRC errors (flags 0xe) on every frame.
- A single CSI frame error right after a (re)start is normal (seen in many settings, never
  repeated).
- At HTS 728 an 832-byte line takes 8.3 us on 2 lanes at the nominal 400 Mbps, so the crop is
  what makes full width at the minimum line time possible at all (1280 bytes would not fit if
  the lanes really run at 400 Mbps).
- ISP (bypass) clock: 120 MHz (PLL_F240M / 2; the binned version used 80) works at all rates
  above, including 129 fps (86 Mpx/s). 80 MHz was not tried at full resolution.

Exposure is kept at 1.82 ms with gain 0x80: the raw image is about half as bright as in binned
mode (binning summed row pairs) and the preview is dark (mostly below 25/255 in the room's
light). The 16-level gray stretch adapts, but for a real arena the exposure and gain need to be
set again (and per-pixel SNR is lower than binned: the 5x5 filter recovers part of it).

## 5. DMA in slices: what the hardware does (`probe.rs`)

The DW-GDMA channel reads the CSI bridge's FIFO with the bridge as flow controller. Probed in the
known 640x400 mode, where a frame (256,000 B) fits in the buffer whatever happens:

1. **The bridge ends a DMA block after `dmablk_size` bursts** (register 0x30 of the bridge, 13
   bits, default 8191, never set by ESP-IDF), the burst being `dma_burst_len` 64-bit words:
   with (512 words, 10 bursts) exactly 40,960 B were written, with (64, 100) exactly 51,200 B,
   then a block-done interrupt. With the default, a block is a whole frame (it also ends at the
   end of a frame).
2. **A circular linked list of slice buffers runs by itself**: 4 slots of 51,200 B, 5 blocks per
   frame, 55 blocks in 50 ms with no error; block-done interrupts every 728 us (80 rows x 9.1 us),
   with the frame's 5 blocks adding up to exactly the frame period, so blocks stay aligned to
   frames. All four slots were written in full.
3. **The controller clears the valid bit of each item when it writes it back** (as ESP-IDF's DPI
   driver suggests by setting it again before each reuse); `dma_isr` sets it again in the
   block-done interrupt, long before the item comes round again. No "invalid item" error was ever
   seen (the handler would resume the channel if one were).
4. Interrupt status bits 3 and 4 ("source/destination transaction complete") are set for every
   burst: with all status bits enabled, a poller sees hundreds of events per block. Only block
   done, transfer done and the error bits are enabled now.
5. The completed-size field of the channel status reads one less than the items transferred
   (6399 for 6400).

Item format (64 bytes, aligned, written through the non-cacheable alias +0x4000_0000): SAR, DAR,
BLOCK_TS, LLP (| 1: items fetched through master 1), CTL (with `ioc_blktfr`, `lli_valid`).
Channel CFG0 = 0b1111 (linked list on both sides). The burst size of the DMA follows the bridge's
(msize = log2(burst) - 1).

Slice geometry at 832x800: the frame is 1300 bursts of 64 words (512 B); slices of 32 rows are
26,624 B = 52 bursts, 25 per frame.

## 6. The pipeline

- **Slots:** 11 slice buffers of 32 rows in the upper RAM; slice n of the stream (frame n / 25,
  slice n % 25) lands in slot n % 11. Once block n + 10 is complete the DMA writes slice n + 11
  into slice n's slot, so each slice must be processed within 10 slice periods of landing (4.8 ms
  at 15 us per line) plus any blanking in between.
- **Ready signal:** the DMA's block-done interrupt (core 0) increments `READY` and time-stamps the
  slice: exact, no timing model and no alarms (the binned version predicted section ends with
  SYSTIMER alarms). The interrupt-to-processing delay is part of "wake" (2.2 ms max at 78 fps,
  that is the lag behind the heavy slices, not interrupt latency).
- **Processing (core 1):** polls `READY`, invalidates the slot in the L1 cache (2.5 us per slot),
  pushes the rows into the encoder, then consumes the output slices that became complete.
- **Checks:** skipped (the slot is already being rewritten when its turn comes: the frame is
  dropped and processing waits for the next frame start); torn (the READY count shows that the
  DMA may have started on the slot during processing, or the slot's first cache line changed).
  The "early" check of the binned version is gone: the DMA itself says when a slice is complete.
- **Output:** the encoder writes into two output buffers in turn, one per output slice of 32
  rows (20,272 pixels max, 40.5 KB each): output slice j is complete after input slice j + 1
  (the 5x5 filters need 2 rows below) and readable until slice j + 2 is written. Here its only
  consumers are the gray-stretch histogram (1 pixel in 64) and the preview. This is the hand-off
  point for an edge detector on the other core (see section 9).
- **Gain:** flat (one value for all pixels): a per-pixel vignetting map of the whole ring would
  take 248 KB. The kernel cost is the same.
- **Stall watchdog (core 0, every 5 ms):** if no slice arrives for 50 ms (a frame whose end the
  bridge never saw, see section 4), the sensor is stopped, the receive path re-initialised and
  restarted, and `READY` advanced to a multiple of lcm(25, 11) = 275, so that the next slice is
  the first of a frame and lands in slot 0. Tested by stopping the receiver once
  (`TEST_STALL_AT_REPORT`): 1 restart, 1 frame dropped, ~4 frames not received, then 0 drops
  again.

Memory (768 KB L2MEM, 128 KB of which is the L2 cache on rev < v3):

| region | size | use |
|---|---|---|
| `.bss` heap | 100 KB | encoder (registered first) |
| 2nd-stage bootloader area (`.dram2`, NOLOAD) | 60 KB | heap: free once the app runs (new here) |
| upper RAM (`.high_ram`, NOLOAD) | 293 KB + 96 KB | the 11 slots, heap |
| encoder buffers | 190 KB | 2 x 40.5 KB output, 20 KB gain, 48 KB filter rows (800 px wide x 5 rows x 3 x 2 copies), 12 KB row spans, 28 KB per-row work lists |

40-row slices did not fit: the two output buffers (51 KB each) and the 48 KB filter buffer
could not all find a contiguous block (83 KB free, 41 KB at most in one piece).

## 7. Processing cost and frame rate

Encoder on one frame (start-up benchmark, slices pushed from the slots; the same while
streaming: 12.05 ms):

| | |
|---|---|
| whole frame | 12,160 us, 17.7 cycles per output pixel |
| per kernel (profile) | bin (bin 1: widening) 766 us (cache hot 589), horizontal pass 2,865 us, encode 8,339 us |
| per 32-row slice, us | 134, 472, 641, 762, 872, 958, 919, 609, 533, 467, 423, 357, 336, 313, 322, 317, 319, 323, 326, 330, 417, 624, 652, 489, 158 |

At 15 us per line a slice arrives every 480 us: slices 2..7 (the front: rows 64..255, where the
floor is visible down to the blade) take up to 2x that; the sides take 0.7x. The slot ring absorbs
the difference (lag max 5 of 10 slices).

Per-slice overhead: the first version sampled 1 output pixel in 8 for the gray histogram, which
cost 1.67 ms per frame (~54 cycles per sample: the samples miss the cache); 1 in 64 is enough
for a 16-level stretch. Cache invalidation of the slots: 61 us per frame. The rest of the
bookkeeping: ~0.3 ms per frame.

Runs (HTS 1200, 15 us per line, unless noted):

| VTS | fps | histogram | processed / dropped per s | core 1 load | lag max (slices) | frame latency avg/max (us) |
|---|---|---|---|---|---|---|
| 1100 (HTS 1000) | 72.6 | 1/8 | 0 / 71 (all torn) | 56 % | 9 | - |
| 900 | 74.1 | 1/8 | 59 / 15 (torn) | 91.6 % | 10 | 3,370 / 4,100 |
| 950 | 70.2 | 1/8 | 70 / 0 | 97.9 % | 7 | 2,806 / 2,850 |
| 900 | 74.1 | 1/64 | 74 / 0 | 93.0 % | 5 | 1,269 / 1,310 |
| 870 | 76.6 | 1/64 | 77 / 0 | 96.3 % | 5 | 1,269 / 1,310 |
| **850** | **78.4** | 1/64 | **78 / 0** (126 s) | 98.5 % | 5 | 1,266 / 1,310 |

The first line: at HTS 1000 the data comes in 25 % faster than at HTS 1200, and even with lots of
blanking every frame tears in its front slices. A simulation with the measured slice times (and 8
% overhead) gave the same picture: with lines of 9.1..11.25 us no VTS works (the lag inside one
frame outgrows the 10 slices of slack), from 12.5 us on the limit is ~77 fps whatever the line
time. Flipping the image vertically (front rows last, so that the lag runs into the blanking) gains
only ~1 fps in the simulation: the limit is the total work, not its order.

Not tried: 80 fps and up (HTS 1100 / VTS 900 = 80.8 fps is beyond 100 % load).

## 8. What this means for the robot

- At full resolution the ring needs ~12 ms of one core per frame: one core can do ~78 fps with
  nothing left, ~74 fps with 7 % to spare. The binned version did 232 fps at 30 % load, but
  with half the radial resolution (20 mm/px at the arena radius instead of 10).
- The pixels are not equally useful: the inner ring is oversampled (1.5 mm/px radially at 125 mm,
  and tangentially far finer), the outer ring is what needs the resolution. A mixed-resolution
  ring (bin 2 inside ~77 degrees / ~220 mm, full resolution outside), or a polar resampling with
  fewer rays near the robot, would cut the work by 2-3x and bring back the frame rate.
- The front (image top) is the expensive region: anything that makes the visible floor in front of
  the blade smaller (a less steep slope, a shorter view down to the blade) directly lowers the
  peak load.
- The camera height trade-off (computed): radial resolution far away grows with h, and a higher
  camera also shrinks the blind zone beside the robot (the 30 mm block hides the floor up to 75
  mm beyond its sides at h = 50 mm, ~37 mm at h = 70 mm). An opponent pressed against our side is
  hidden if it is lower than our top edge allows: at h = 50 a 25 mm tall opponent is only visible
  from 62 mm from our centre. Chamfering the top edges helps.

## 9. Edge detection on the other core

As discussed: with core 1 at 93..98 % for the encoder alone, edge detection cannot go there; on
the other core it can consume the output slices. The interface is in place: `out_slices_done`,
`out_slice(j)` (valid until slice j + 2 is written: two buffers, ping-pong), at 78 fps one output
slice every ~510 us. The consumer has to finish each output slice within one slice period, and
non-maximum suppression across slice boundaries needs the last rows of the previous slice (keep
them, or add a third buffer). Memory traffic should be modest: the encoder is instruction-bound,
the output is 2 B per pixel (~39 MB/s at 78 fps) and the L1 data cache is shared by both cores,
so a slice just written is cheap to read from the other core; what they compete for is L1
capacity (the encoder's working set is ~50 KB of filter rows plus the slice being read).

## 10. Open caveats

- Slice numbering assumes every frame produces exactly 25 blocks. A frame cut short (a CSI error
  mid-frame) would end its last block early and shift the numbering until the next watchdog
  restart; the torn/skipped checks would not notice. Not seen in any run (0 CSI errors after
  start-up), but a frame-start resynchronisation (e.g. from the block sizes written back into the
  items, or from the vertical blanking gap) would make it robust.
- At 78.4 fps there is no processing margin at all: anything added to core 1, or a slower
  scene-dependent path, drops frames. 74 fps is the safer setting.
- The lens model is nominal (4.28 px/deg, centred). The real centre and projection need a
  calibration, and the robot model is a guess (in particular where the front slope starts).
- Exposure/gain not re-tuned for full resolution (dark image).
- The shadow test can miss features narrower than 8 px (the coarse step); fine for this convex
  shape, not for arbitrary masks.
