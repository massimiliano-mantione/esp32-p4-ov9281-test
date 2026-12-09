//! OV9281 at full resolution (no sensor binning) on ESP32-P4 rev v1.3, bare metal on esp-hal,
//! processed "racing the beam": the frame never exists whole in memory.
//!
//! Derived from `../plain-esp32-hal` (same sensor, CSI/ISP path, ring encoder and report); what
//! changes (see README.md for the measurements):
//!   - the sensor runs without binning, cropped to the image circle of the fisheye: `WIDTH` x 800;
//!   - the DMA writes the frame in `SLICES` slices of `SLICE_ROWS` rows into a ring of `SLOTS`
//!     slice buffers (DW-GDMA linked-list mode, the CSI bridge ending a DMA block every
//!     `SLICE_BURSTS` bursts): slice n of the stream lands in slot n % SLOTS;
//!   - the block-done interrupt of each slice publishes it (`READY`): no timing model, no alarms;
//!   - the ring encoder runs at full resolution (`RING_BIN` = 1) on the floor area the robot does
//!     not hide (`ring_geometry`: lens and robot model), and writes its output into two output
//!     slices in turn (ping-pong), for a consumer on the other core (not written yet).
//!
//! Pipeline (no ISP processing: the ISP is only set up as the input stage, in bypass mode):
//!   OV9281 --(2-lane MIPI CSI, RAW8)--> CSI host + bridge --> DW-GDMA --> SLOTS slice buffers
//!
//! Slot reuse: once block n + SLOTS - 1 is complete, the DMA writes slice n + SLOTS into slice n's
//! slot. So slice n can be processed while fewer than SLOTS - 1 slices after it are complete, i.e.
//! within SLOTS - 1 slice periods (plus the vertical blanking if it falls in between). Each slice
//! is checked: skipped (already being overwritten when its turn came) and torn (overwritten while
//! it was processed: by the READY count, and by its first cache line changing). A frame with such a
//! slice is dropped, and processing resumes with the first slice of a later frame.
//!
//! Core 0 runs initialisation, the interrupt handlers (DMA, CSI errors) and the report loop; core 1
//! only processing, polling `READY`.

#![no_std]
#![no_main]

extern crate alloc;

mod camera;
mod console;
mod fmath;
mod probe;
mod ring;
mod sensor;

use alloc::string::String;
use core::cell::UnsafeCell;
use core::mem::MaybeUninit;
use core::ptr;
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU8, Ordering::SeqCst};

use esp_hal::{
    clock::{ClockConfig, ll::*},
    handler,
    i2c::master::{Config as I2cConfig, I2c},
    interrupt::{self, Priority},
    main,
    peripherals::Interrupt,
    system::{CpuControl, Stack},
    time::{Duration, Instant, Rate},
};

#[allow(unused_imports)]
use fmath::F32Ext;
use ring::{Occluder, RingEncoder, RingGeometry};
use sensor::Sensor;

esp_bootloader_esp_idf::esp_app_desc!();

// ---------------------------------------------------------------------------------------------
// Board configuration (ESP32-P4-Function-EV-Board style CSI connector wiring).
// ---------------------------------------------------------------------------------------------

const SCCB_FREQ_KHZ: u32 = 400;
/// 7-bit addresses the OV9281 can answer on; the first one with the right chip ID is used.
const SCCB_CANDIDATE_ADDRS: [u8; 3] = [0x60, 0x70, 0x10];
const MIPI_PHY_LDO_MV: i32 = 2500;

// ---------------------------------------------------------------------------------------------
// Sensor mode: full resolution, cropped to the image circle.
// ---------------------------------------------------------------------------------------------

/// Columns of the crop (a multiple of 16), centred on the array (plus `X_SHIFT`). The image circle
/// of the lens up to 90 degrees has a radius of ~385 px; the encoder keeps 24 px from the edges.
const WIDTH: u32 = 832;
const X_SHIFT: i16 = 0;
const HEIGHT: u32 = sensor::FULL_HEIGHT as u32;

/// Line length (register units: 2 pixel clocks at 160 MHz -> 9.1 us at 728, 15 us at 1200).
/// Measured (`SWEEP`): below 728 the stream never starts; at 728 the receive path alone runs up
/// to 129 fps (VTS 850). The line is made longer than that on purpose: the processing of a slice
/// of the front (image top) takes up to 2x its arrival time even at 15 us per line, and the slack
/// of the slot ring (10 slices) must absorb the lag (README.md, "Frame rate").
const HTS: u16 = 1200;
/// Frame length in lines; frame rate = 1 / (VTS * line time). Measured: at least ~840..900
/// lines (40..100 lines of blanking, depending on HTS), else the first frame never ends (frame
/// boundary errors, the bridge never flushes the frame's tail) and the DMA waits forever.
/// HTS 1200 / VTS 850 = 78.4 fps: the highest rate at which every frame is processed (98.5 %
/// load of core 1); VTS 900 = 74.1 fps leaves 7 % of margin.
const VTS: u16 = 850;
/// Exposure time; must stay below (VTS - 10) lines.
const EXPOSURE_US: u32 = 1820;
/// Analog gain, 0x3509 (0x10 = 1x, 4 fractional bits).
const GAIN: u8 = 0x80;
const MAX_EXPOSURE_MARGIN: u32 = 10;
/// ISP (bypass) clock: PLL_F240M / (ISP_DIV + 1).
const ISP_DIV: u32 = 1;

const fn line_ns() -> u32 {
    2 * HTS as u32 * 1000 / 160
}

// ---------------------------------------------------------------------------------------------
// Slice pipeline.
// ---------------------------------------------------------------------------------------------

/// CSI bridge burst in 64-bit words (512 B): slices must be whole bursts.
const BURST_WORDS: u32 = 64;
const ROW_BYTES: usize = WIDTH as usize;
/// Rows per slice (must divide HEIGHT; a slice must be whole bursts and whole cache lines).
const SLICE_ROWS: usize = 32;
const SLICE_BYTES: usize = SLICE_ROWS * ROW_BYTES;
const SLICES: usize = HEIGHT as usize / SLICE_ROWS;
const SLICE_BURSTS: u32 = (SLICE_BYTES / (BURST_WORDS as usize * 8)) as u32;
/// Slice buffers in the DMA ring.
const SLOTS: usize = 11;
const CACHE_LINE: usize = 64;
const _: () = assert!(
    HEIGHT as usize % SLICE_ROWS == 0
        && SLICE_BYTES % (BURST_WORDS as usize * 8) == 0
        && SLICE_BYTES % CACHE_LINE == 0
        && SLOTS >= 2
        && SLOTS <= camera::RING_MAX,
    "slices must be whole rows, bursts and cache lines; 2..=RING_MAX slots"
);
const S: u32 = SLICES as u32;
const fn gcd(a: usize, b: usize) -> usize {
    if b == 0 { a } else { gcd(b, a % b) }
}
/// After a receiver restart, slice numbering resumes at a multiple of this: the first slice of a
/// frame, in slot 0.
const RESTART_ALIGN: u32 = (SLICES / gcd(SLICES, SLOTS) * SLOTS) as u32;
/// The receiver is restarted when no slice has arrived for this long (the CSI bridge never
/// flushes the tail of a frame whose end it did not see: the DMA then waits forever).
const STALL_US: u64 = 50_000;
/// Ready-time slots, indexed by slice sequence number (a power of 2 so that it divides 2^32).
const READY_SLOTS: usize = (2 * SLOTS).next_power_of_two();

/// Check every slice for torn reads (overwritten while processed) by its first cache line.
const VERIFY: bool = true;
/// Measure the sensor's limits instead of running the pipeline: stream each (HTS, VTS) of
/// `SWEEP_HTS` x `SWEEP_VTS` for `SWEEP_MS` and log the frame rate and the errors.
const SWEEP: bool = false;
const SWEEP_HTS: &[u16] = &[650, 700, 728, 800, 850, 900, 1000];
const SWEEP_VTS: &[u16] = &[810, 820, 830, 840, 850, 870, 900, 950, 1000, 1100];
const SWEEP_MS: u64 = 300;
/// Test of the stall watchdog: stop the receiver once, at this report.
const TEST_STALL_AT_REPORT: Option<u32> = None;
/// Log the DMA and CSI bridge state with every report.
const DEBUG_DMA: bool = false;
/// Run the DMA probes (`probe.rs`, in the 640x400 binned mode) instead of the pipeline.
const PROBE: bool = false;

/// Priority of the pipeline's interrupts.
const ISR_PRIORITY: Priority = Priority::Priority2;

const REPORT_EVERY: Duration = Duration::from_secs(1);
const PREVIEW_EVERY_REPORTS: u32 = 10;

// ---------------------------------------------------------------------------------------------
// Ring: the floor area the robot does not hide, from the lens and robot model.
// ---------------------------------------------------------------------------------------------

/// Extra binning of the encoded ring: none, the whole point of this version.
const RING_BIN: usize = 1;
/// Lens: equidistant fisheye, 187 degrees over the 800 rows (4.28 px per degree, 90 degrees at
/// r = 385 px), centred on the crop.
const PX_PER_DEG: f32 = 4.28;
/// Robot model (mm): camera above the centre of a square robot, a block `ROBOT_TOP` high whose
/// front slopes from the centre line (`SLOPE_FROM`) down to the blade tip on the floor.
const CAMERA_HEIGHT: f32 = 50.0;
const ROBOT_HALF: f32 = 50.0;
const ROBOT_TOP: f32 = 30.0;
const SLOPE_FROM: f32 = 0.0;

/// Sides: floor visible from 68 degrees (125 mm from the centre), back corners from 74 degrees,
/// straight ahead from 45 degrees (the blade tip), out to the horizon (90 degrees).
fn ring_geometry() -> RingGeometry {
    let px_per_rad = PX_PER_DEG * 180.0 / core::f32::consts::PI;
    RingGeometry {
        cx: (WIDTH as f32 - 1.0) / 2.0 - X_SHIFT as f32, // the lens is centred on the array
        cy: (HEIGHT as f32 - 1.0) / 2.0,
        r_in: 0.0,
        r_out: PX_PER_DEG * 90.0,
        occluder: Some(Occluder::sloped_box(px_per_rad, CAMERA_HEIGHT, ROBOT_HALF, ROBOT_TOP, SLOPE_FROM)),
    }
}

/// One in this many pixels of each output slice feeds the gray-stretch histogram.
const HISTOGRAM_STEP: usize = 64;

// ---------------------------------------------------------------------------------------------
// Memory: slice buffers and the heap. The low RAM (`.bss`), the bootloader's area once the app
// runs (`.dram2`) and the upper part (`.high_ram`) are all used; the last two are NOLOAD.
// ---------------------------------------------------------------------------------------------

#[repr(C, align(64))]
struct SlotMem([u8; SLOTS * SLICE_BYTES]);

#[unsafe(link_section = ".high_ram")]
static mut SLOT_MEM: MaybeUninit<SlotMem> = MaybeUninit::uninit();

/// The rest of the upper region: heap.
const HEAP_BYTES: usize = 384 * 1024 - ((SLOTS * SLICE_BYTES).next_multiple_of(1024)) - 1024;
#[repr(C, align(16))]
struct HeapMem([u8; HEAP_BYTES]);
#[unsafe(link_section = ".high_ram")]
static mut HEAP_MEM: MaybeUninit<HeapMem> = MaybeUninit::uninit();

/// Heap in the main internal RAM (`.bss`, taken from the main stack's space).
const HEAP2_BYTES: usize = 100 * 1024;
static mut HEAP2_MEM: HeapMem2 = HeapMem2([0; HEAP2_BYTES]);
#[repr(C, align(16))]
struct HeapMem2([u8; HEAP2_BYTES]);

/// Heap in the 2nd-stage bootloader's area (free once the app runs).
const HEAP3_BYTES: usize = 60 * 1024;
#[repr(C, align(16))]
struct HeapMem3([u8; HEAP3_BYTES]);
#[unsafe(link_section = ".dram2")]
static mut HEAP3_MEM: MaybeUninit<HeapMem3> = MaybeUninit::uninit();

fn slot_buf(slot: usize) -> *mut u8 {
    unsafe { (&raw mut SLOT_MEM).cast::<u8>().add(slot * SLICE_BYTES) }
}

/// Stack of core 1 (processing).
const PROCESSING_STACK: usize = 16 * 1024;
static mut APP_CORE_STACK: Stack<PROCESSING_STACK> = Stack::new();

// ---------------------------------------------------------------------------------------------
// Interrupt side: DMA block done, CSI errors (core 0).
// ---------------------------------------------------------------------------------------------

/// Number of slices complete in memory since start (wrapping): slice number `n` (from 0) is frame
/// `n / SLICES`, slice `n % SLICES`, in slot `n % SLOTS`.
static READY: AtomicU32 = AtomicU32::new(0);
/// Time (us, low 32 bits) at which each slice became complete.
static READY_AT: [AtomicU32; READY_SLOTS] = [const { AtomicU32::new(0) }; READY_SLOTS];

static CSI_ERRORS: AtomicU32 = AtomicU32::new(0);
static CSI_ERROR_FLAGS: AtomicU32 = AtomicU32::new(0);
static DMA_ERRORS: AtomicU32 = AtomicU32::new(0);
static DMA_ERROR_FLAGS: AtomicU32 = AtomicU32::new(0);
/// Interrupts that completed more than one block (a late interrupt; the time stamp is shared).
static DMA_MULTI: AtomicU32 = AtomicU32::new(0);
/// Receiver restarts by the stall watchdog.
static RESTARTS: AtomicU32 = AtomicU32::new(0);
/// Slice numbers skipped by the restarts (not received: excluded from the frame rate).
static JUMPED: AtomicU32 = AtomicU32::new(0);

#[inline(always)]
fn timer_now() -> u64 {
    Instant::now().duration_since_epoch().as_micros()
}

fn now_us() -> u32 {
    timer_now() as u32
}

/// DW-GDMA: one (or more) slice blocks are complete; their link-list items are valid again.
#[handler(priority = ISR_PRIORITY)]
fn on_dma() {
    let ev = camera::dma_isr();
    let errors = ev.status & 0x003f_7fe0;
    if errors != 0 {
        DMA_ERRORS.fetch_add(1, SeqCst);
        DMA_ERROR_FLAGS.fetch_or(errors, SeqCst);
    }
    if ev.blocks == 0 {
        return;
    }
    if ev.blocks > 1 {
        DMA_MULTI.fetch_add(1, SeqCst);
    }
    let now = now_us();
    let r = READY.load(SeqCst);
    for i in 0..ev.blocks {
        READY_AT[r.wrapping_add(i) as usize % READY_SLOTS].store(now, SeqCst);
    }
    READY.store(r.wrapping_add(ev.blocks), SeqCst);
}

#[handler(priority = ISR_PRIORITY)]
fn on_csi_error() {
    CSI_ERRORS.fetch_add(1, SeqCst);
    CSI_ERROR_FLAGS.fetch_or(camera::csi_host_take_errors(), SeqCst);
}

// ---------------------------------------------------------------------------------------------
// Processing (core 1).
// ---------------------------------------------------------------------------------------------

// Statistics for the report, reset at every report (`swap(0)`).
static PROCESSED: AtomicU32 = AtomicU32::new(0); // complete frames processed
static INCOMPLETE: AtomicU32 = AtomicU32::new(0); // frames dropped: a slice was skipped or torn
static SKIPPED: AtomicU32 = AtomicU32::new(0);
static TORN: AtomicU32 = AtomicU32::new(0);
static LAG_MAX: AtomicU32 = AtomicU32::new(0); // slices complete but not processed yet, at the start of one
static WAKE_MAX: AtomicU32 = AtomicU32::new(0); // slice ready -> processing starts, us
static LATENCY_MAX: AtomicU32 = AtomicU32::new(0); // slice ready -> processed, us
static LATENCY_SUM: AtomicU32 = AtomicU32::new(0);
static LATENCY_N: AtomicU32 = AtomicU32::new(0);
static FRAME_LATENCY_MAX: AtomicU32 = AtomicU32::new(0); // last pixel in memory -> frame processed
static FRAME_LATENCY_SUM: AtomicU32 = AtomicU32::new(0);
static FRAME_LATENCY_N: AtomicU32 = AtomicU32::new(0);
static BUSY_US: AtomicU32 = AtomicU32::new(0);
static BUSY_N: AtomicU32 = AtomicU32::new(0); // slices processed (BUSY_US is their total time)
static BUSY_MAX: AtomicU32 = AtomicU32::new(0); // longest slice, us
static ENCODE_US: AtomicU32 = AtomicU32::new(0); // ring encoding time of the processed frames
static STRETCH: AtomicU32 = AtomicU32::new(0); // gray stretch range of the last frame: lo | hi << 16

/// Set by core 1 once its self-test and benchmark are done and it is polling for slices.
static PROCESSING_READY: AtomicBool = AtomicBool::new(false);

const PREVIEW_COLS: usize = 64;
const PREVIEW_ROWS: usize = 24;
type PreviewSamples = [u8; PREVIEW_COLS * PREVIEW_ROWS];
const OUTSIDE: u8 = 255;

/// Preview handoff between the report loop (core 0) and processing (core 1): IDLE -> WANTED
/// (core 0) -> READY (core 1, after filling `PREVIEW`) -> IDLE (core 0, after printing it). Whoever
/// moved the state last owns `PREVIEW`.
static PREVIEW_STATE: AtomicU8 = AtomicU8::new(PREVIEW_IDLE);
const PREVIEW_IDLE: u8 = 0;
const PREVIEW_WANTED: u8 = 1;
const PREVIEW_READY: u8 = 2;
/// Samples of one frame: raw image, and encoded ring gray level and gradient (`OUTSIDE` if the
/// sample is not in the ring).
struct Preview {
    raw: PreviewSamples,
    gray: PreviewSamples,
    gradient: PreviewSamples,
}

struct IsrCell<T>(UnsafeCell<T>);
unsafe impl<T> Sync for IsrCell<T> {}

static PREVIEW: IsrCell<Preview> = IsrCell(UnsafeCell::new(Preview {
    raw: [0; PREVIEW_COLS * PREVIEW_ROWS],
    gray: [OUTSIDE; PREVIEW_COLS * PREVIEW_ROWS],
    gradient: [OUTSIDE; PREVIEW_COLS * PREVIEW_ROWS],
}));

fn read_line(p: *const u8) -> [u8; CACHE_LINE] {
    core::array::from_fn(|i| unsafe { ptr::read_volatile(p.add(i)) })
}

/// Image row sampled for preview row `r`: the middle of its band.
fn preview_y(r: usize) -> usize {
    r * HEIGHT as usize / PREVIEW_ROWS + HEIGHT as usize / (2 * PREVIEW_ROWS)
}

/// Image column sampled for preview column `c`: the middle of its cell.
fn preview_x(c: usize) -> usize {
    c * WIDTH as usize / PREVIEW_COLS + WIDTH as usize / (2 * PREVIEW_COLS)
}

/// Results accumulated over the slices of one frame.
struct FrameState {
    complete: bool,

    encoder: RingEncoder,
    encode_us: u32,
    /// Output slices of this frame already consumed (histogram, preview).
    out_done: usize,

    want_preview: bool,
    preview: Preview,
}

impl FrameState {
    fn start(&mut self) {
        self.complete = true;
        self.encoder.start_frame();
        self.encode_us = 0;
        self.out_done = 0;
        self.want_preview = PREVIEW_STATE.load(SeqCst) == PREVIEW_WANTED;
        if self.want_preview {
            self.preview.gray.fill(OUTSIDE);
            self.preview.gradient.fill(OUTSIDE);
        }
    }

    /// The application's per-slice work: ring encoding, then whatever consumes the completed
    /// output slices (here: the gray-stretch histogram and the preview), and preview sampling.
    fn process(&mut self, k: usize, pixels: &[u8]) {
        let t = now_us();
        self.encoder.push_rows(k * SLICE_ROWS, pixels);
        self.encode_us += now_us().wrapping_sub(t);

        while self.out_done < self.encoder.out_slices_done() {
            let j = self.out_done;
            self.encoder.sample_out_slice(j, HISTOGRAM_STEP);
            if self.want_preview {
                self.ring_preview(j);
            }
            self.out_done += 1;
        }

        if self.want_preview {
            let base = k * SLICE_BYTES;
            for r in 0..PREVIEW_ROWS {
                let y = preview_y(r);
                for c in 0..PREVIEW_COLS {
                    let x = preview_x(c);
                    if let Some(&p) = (y * ROW_BYTES + x).checked_sub(base).and_then(|o| pixels.get(o)) {
                        self.preview.raw[r * PREVIEW_COLS + c] = p.min(OUTSIDE - 1);
                    }
                }
            }
        }
    }

    /// Samples of output slice `j` at the preview points: gray level (0..15) and gradient
    /// magnitude (|dx| + |dy|, 0..62, companded).
    fn ring_preview(&mut self, j: usize) {
        let rows = self.encoder.out_slice_rows();
        let b = self.encoder.bin();
        for r in 0..PREVIEW_ROWS {
            let v = preview_y(r) / b;
            if v / rows != j {
                continue;
            }
            for c in 0..PREVIEW_COLS {
                if let Some(p) = self.encoder.pixel(preview_x(c) / b, v) {
                    let (dx, dy, level) = ring::decode(p);
                    self.preview.gray[r * PREVIEW_COLS + c] = level;
                    self.preview.gradient[r * PREVIEW_COLS + c] = (dx.unsigned_abs() + dy.unsigned_abs()).min(62);
                }
            }
        }
    }

    fn finish(&mut self) {
        if !self.encoder.finish_frame() {
            return; // cannot happen when all slices were processed
        }
        PROCESSED.fetch_add(1, SeqCst);
        ENCODE_US.fetch_add(self.encode_us, SeqCst);
        let s = &self.encoder.stretch;
        STRETCH.store(s.lo as u32 | (s.hi as u32) << 16, SeqCst);
        if self.want_preview && PREVIEW_STATE.load(SeqCst) == PREVIEW_WANTED {
            // WANTED: this core owns PREVIEW until it publishes READY.
            let p = unsafe { &mut *PREVIEW.0.get() };
            p.raw = self.preview.raw;
            p.gray = self.preview.gray;
            p.gradient = self.preview.gradient;
            PREVIEW_STATE.store(PREVIEW_READY, SeqCst);
        }
    }
}

/// Process slice number `n` (frame slice `k`), which became complete at `ready_at`.
fn process_slice(n: u32, k: usize, ready_at: u32, frame: &mut FrameState) {
    let start = now_us();
    WAKE_MAX.fetch_max(start.wrapping_sub(ready_at), SeqCst);

    let slice = slot_buf(n as usize % SLOTS);
    // Lines of this slot may still be cached from an earlier slice (or prefetched): drop them.
    camera::cache_invalidate(slice, SLICE_BYTES);
    let first_line = if VERIFY { read_line(slice) } else { [0; CACHE_LINE] };

    frame.process(k, unsafe { core::slice::from_raw_parts(slice, SLICE_BYTES) });

    // Torn: the DMA has (or may have) started writing slice n + SLOTS into this slot.
    let mut torn = READY.load(SeqCst).wrapping_sub(n) as usize >= SLOTS;
    if VERIFY {
        camera::cache_invalidate(slice, CACHE_LINE);
        torn |= read_line(slice) != first_line;
    }
    if torn {
        TORN.fetch_add(1, SeqCst);
        frame.complete = false;
    }

    let end = now_us();
    let latency = end.wrapping_sub(ready_at);
    LATENCY_MAX.fetch_max(latency, SeqCst);
    LATENCY_SUM.fetch_add(latency, SeqCst);
    LATENCY_N.fetch_add(1, SeqCst);
    if k == SLICES - 1 {
        FRAME_LATENCY_MAX.fetch_max(latency, SeqCst);
        FRAME_LATENCY_SUM.fetch_add(latency, SeqCst);
        FRAME_LATENCY_N.fetch_add(1, SeqCst);
    }
    BUSY_US.fetch_add(end.wrapping_sub(start), SeqCst);
    BUSY_MAX.fetch_max(end.wrapping_sub(start), SeqCst);
    BUSY_N.fetch_add(1, SeqCst);
}

/// Check the PIE ring encoder against its scalar reference on synthetic frames: both bin factors,
/// noise, extreme 0/255 patterns (saturated derivatives) and non-trivial gains and parameters;
/// whole-frame output (cases 0..6) and sliced ping-pong output with an occluder (cases 6..10).
#[inline(never)]
fn check_ring_encoder() -> bool {
    const W: usize = 192;
    const H: usize = 96;
    let Some(mut raw) = ring::InternalBuf::<u8>::zeroed(W * H) else {
        log::error!("ring encoder check: out of memory");
        return false;
    };
    let mut seed = 0x2545_f491u32;
    let mut rnd = move || {
        seed ^= seed << 13;
        seed ^= seed >> 17;
        seed ^= seed << 5;
        seed
    };
    let mut all_ok = true;
    for case in 0..10 {
        let bin = 1 + case % 2;
        let sliced = case >= 6;
        for y in 0..H {
            for x in 0..W {
                let (fx, fy) = (x as f32 - 96.0, y as f32 - 48.0);
                let r = (fx * fx + fy * fy).sqrt();
                raw[y * W + x] = match (case % 6) / 2 {
                    0 => ((rnd() >> 29) as f32 + 40.0 + 120.0 * (r > 30.0 && r < 34.0) as u8 as f32
                        + 30.0 * ((x / 7 + y / 5) % 2) as f32) as u8, // noisy dark floor, a bright ring, a checkerboard
                    1 => if (rnd() >> 30) == 0 { 255 } else { 0 }, // extreme noise: saturates everything
                    _ => (rnd() >> 24) as u8,                         // full-range noise
                };
            }
        }
        let occluder = sliced.then(|| Occluder::sloped_box(40.0 / 1.4, 50.0, 50.0, 30.0, 0.0));
        let geometry = RingGeometry { cx: 96.0, cy: 48.0, r_in: if sliced { 0.0 } else { 12.0 }, r_out: 40.0, occluder };
        let slice_rows = 8; // binned rows per output slice; raw rows pushed per call: 8 * bin
        let mut encoder = match RingEncoder::new(W, H, bin, geometry, if sliced { slice_rows } else { 0 }) {
            Ok(e) => e,
            Err(e) => {
                log::error!("ring encoder check: {e}");
                return false;
            }
        };
        encoder.set_radial_gain(|r| 0.5 + 3.0 * (r * 0.37).sin().abs());
        (encoder.stretch.lo, encoder.stretch.hi) = [(300.0, 3000.0), (0.0, 256.0), (2000.0, 9000.0)][(case % 6) / 2];
        if case % 6 >= 4 {
            encoder.companding = ring::Companding { knee: 4000, fine: 30, coarse: 10 };
        }
        encoder.update_params();
        encoder.start_frame();
        let mut mismatches = 0;
        if sliced {
            // As the pipeline does: push one slice, check the output slices it completed.
            let mut checked = 0;
            for first in (0..H).step_by(slice_rows * bin) {
                encoder.push_rows(first, &raw[first * W..(first + slice_rows * bin) * W]);
                while checked < encoder.out_slices_done() {
                    mismatches += encoder.check_out_slice_against_reference(&raw, checked);
                    checked += 1;
                }
            }
        } else {
            encoder.push_rows(0, &raw[..40 * W]); // in 2 parts, as slices would come
            encoder.push_rows(40, &raw[40 * W..]);
            mismatches = encoder.check_against_reference(&raw);
        }
        if mismatches > 0 {
            log::error!("ring encoder check case {case} (bin {bin}): {mismatches} of {} pixels differ", encoder.pixels());
            all_ok = false;
        }
        if !encoder.finish_frame() {
            log::error!("ring encoder check case {case}: frame incomplete");
            all_ok = false;
        }
    }
    if all_ok {
        log::info!("ring encoder (PIE) matches its scalar reference (10 synthetic frames, 4 of them sliced)");
    }
    all_ok
}

/// Time the ring encoder on a whole frame pushed slice by slice from the slot buffers (whatever
/// they hold: the kernels' timing does not depend on the data), before streaming starts.
#[inline(never)]
fn benchmark_ring_encoder(encoder: &mut RingEncoder) {
    // Noise in the slots, so that the gray stretch and histogram see something.
    let mut seed = 0x1234_5678u32;
    for slot in 0..SLOTS {
        let p = slot_buf(slot);
        for i in 0..SLICE_BYTES {
            seed ^= seed << 13;
            seed ^= seed >> 17;
            seed ^= seed << 5;
            unsafe { *p.add(i) = (seed >> 24) as u8 };
        }
        camera::cache_writeback_invalidate(p, SLICE_BYTES);
    }
    let mut per_slice = [0u32; SLICES];
    let t = now_us();
    encoder.start_frame();
    for k in 0..SLICES {
        let slot = slot_buf(k % SLOTS);
        camera::cache_invalidate(slot, SLICE_BYTES);
        let t = now_us();
        encoder.push_rows(k * SLICE_ROWS, unsafe { core::slice::from_raw_parts(slot, SLICE_BYTES) });
        per_slice[k] = now_us().wrapping_sub(t);
    }
    let us = now_us().wrapping_sub(t);
    // Per-slice overheads of the pipeline: cache invalidation of a slot, histogram sampling.
    let t = now_us();
    for slot in 0..SLOTS {
        camera::cache_invalidate(slot_buf(slot), SLICE_BYTES);
    }
    let invalidate_us = now_us().wrapping_sub(t) as f32 / SLOTS as f32;
    let t = now_us();
    for j in 0..encoder.out_slices_done() {
        encoder.sample_out_slice(j, HISTOGRAM_STEP);
    }
    let histogram_us = now_us().wrapping_sub(t);
    log::info!(
        "overheads: cache invalidation {invalidate_us:.1} us per slot ({:.0} us per frame), \
         histogram (1 in {HISTOGRAM_STEP} pixels) {histogram_us} us per frame",
        invalidate_us * SLICES as f32
    );
    let mhz = esp_hal::clock::cpu_clock().as_mhz();
    let cycles = us as f32 * mhz as f32 / encoder.pixels() as f32;
    log::info!("ring encoder: {us} us per frame ({cycles:.1} cycles per output pixel at {mhz} MHz)");
    log::info!(
        "ring encoder per slice ({SLICE_ROWS} rows, arriving every {} us at HTS {HTS}), us: {per_slice:?}",
        SLICE_ROWS as u32 * line_ns() / 1000
    );
    let raw = |v: usize| -> *const u8 {
        let n = v / SLICE_ROWS;
        unsafe { slot_buf(n % SLOTS).add((v % SLICE_ROWS) * ROW_BYTES) }
    };
    let [bin, hpass, encode, bin_hot] = encoder.profile(raw, now_us);
    log::info!("ring encoder profile, us: bin {bin} (cache hot {bin_hot}), horizontal {hpass}, encode {encode}");
}

/// Enable the PIE (Espressif's 128-bit SIMD extension) on the calling core.
fn enable_pie() {
    unsafe { core::arch::asm!("csrwi 0x7f2, 1") };
}

/// Moves the encoder (which holds raw pointers to its heap buffers) to core 1.
struct SendCell<T>(T);
unsafe impl<T> Send for SendCell<T> {}

fn processing_core(mut encoder: RingEncoder) -> ! {
    enable_pie();
    check_ring_encoder();
    benchmark_ring_encoder(&mut encoder);
    let mut frame = FrameState {
        complete: false,
        encoder,
        encode_us: 0,
        out_done: 0,
        want_preview: false,
        preview: Preview {
            raw: [0; PREVIEW_COLS * PREVIEW_ROWS],
            gray: [OUTSIDE; PREVIEW_COLS * PREVIEW_ROWS],
            gradient: [OUTSIDE; PREVIEW_COLS * PREVIEW_ROWS],
        },
    };
    PROCESSING_READY.store(true, SeqCst);
    // Next slice to process (number as in READY, wrapping); starts at the first frame boundary.
    let mut next: Option<u32> = None;
    loop {
        let ready = READY.load(SeqCst);
        if ready == 0 {
            continue;
        }
        let n = *next.get_or_insert(ready.next_multiple_of(S));
        let ahead = ready.wrapping_sub(n) as i32;
        if ahead <= 0 {
            core::hint::spin_loop();
            continue;
        }
        let k = (n % S) as usize;
        if k == 0 {
            frame.start();
        }
        LAG_MAX.fetch_max(ahead as u32, SeqCst);
        let ready_at = READY_AT[n as usize % READY_SLOTS].load(SeqCst);
        if ahead as usize >= SLOTS {
            // The DMA is already writing a later slice into this one's slot: drop the frame and
            // wait for the next frame that is not overwritten yet.
            SKIPPED.fetch_add(1, SeqCst);
            INCOMPLETE.fetch_add(1, SeqCst);
            next = Some(ready.next_multiple_of(S));
            continue;
        } else {
            process_slice(n, k, ready_at, &mut frame);
        }
        if !frame.complete {
            // Drop the rest of this frame and resynchronise on the first slice of the next one.
            INCOMPLETE.fetch_add(1, SeqCst);
            next = Some(n.wrapping_sub(k as u32).wrapping_add(S));
            continue;
        }
        if k == SLICES - 1 {
            frame.finish();
        }
        next = Some(n.wrapping_add(1));
    }
}

// ---------------------------------------------------------------------------------------------
// Start-up (core 0).
// ---------------------------------------------------------------------------------------------

/// CPU 360 MHz from CPLL, memory and system bus 180 MHz, APB 90 MHz.
fn clock_config_360() -> ClockConfig {
    ClockConfig {
        cpu_root_clk: Some(CpuRootClkConfig::Cpll),
        cpll_clk: Some(CpllClkConfig::_360),
        mpll_clk: None,
        cpu_clk: Some(CpuClkConfig::new(0)),
        mem_clk: Some(MemClkConfig::new(1)),
        sys_clk: Some(SysClkConfig::new(0)),
        apb_clk: Some(ApbClkConfig::new(1)),
        iomux_function_clock: Some(IomuxFunctionClockConfig::new(IomuxFunctionClockSource::PllF80m, 0)),
        lp_fast_clk: Some(LpFastClkConfig::RcFast),
        lp_slow_clk: Some(LpSlowClkConfig::RcSlow),
        timg_calibration_clock: None,
    }
}

#[main]
fn main() -> ! {
    console::init_logger(log::LevelFilter::Info);
    let p = esp_hal::init(esp_hal::Config::default().with_cpu_clock(clock_config_360()));
    log::info!(
        "ESP32-P4 rev {:?}, CPU {} MHz",
        esp_hal::efuse::chip_revision(),
        esp_hal::clock::cpu_clock().as_mhz()
    );

    // ---- Heap (low RAM first, then the bootloader's area, then the upper RAM) and slots ------
    unsafe {
        esp_alloc::HEAP.add_region(esp_alloc::HeapRegion::new(
            (&raw mut HEAP2_MEM).cast(),
            HEAP2_BYTES,
            esp_alloc::MemoryCapability::Internal.into(),
        ));
        esp_alloc::HEAP.add_region(esp_alloc::HeapRegion::new(
            (&raw mut HEAP3_MEM).cast(),
            HEAP3_BYTES,
            esp_alloc::MemoryCapability::Internal.into(),
        ));
        esp_alloc::HEAP.add_region(esp_alloc::HeapRegion::new(
            (&raw mut HEAP_MEM).cast(),
            HEAP_BYTES,
            esp_alloc::MemoryCapability::Internal.into(),
        ));
        ptr::write_bytes(slot_buf(0), 0, SLOTS * SLICE_BYTES);
    }
    camera::cache_writeback_invalidate(slot_buf(0), SLOTS * SLICE_BYTES);
    log::info!(
        "{SLOTS} slots of {SLICE_BYTES} B at {:p}, heap {} B",
        slot_buf(0),
        HEAP_BYTES + HEAP2_BYTES + HEAP3_BYTES
    );

    let mut cpu_control = CpuControl::new(p.CPU_CTRL);
    let result = (|| -> Result<_, String> {
        if PROBE {
            return run_probes(p.I2C0, p.GPIO7, p.GPIO8);
        }
        // ---- Ring encoder ---------------------------------------------------------------------
        let t = Instant::now();
        let encoder = RingEncoder::new(WIDTH as usize, HEIGHT as usize, RING_BIN, ring_geometry(), SLICE_ROWS / RING_BIN)?;
        log::info!(
            "ring encoder: {:?}, bin {RING_BIN}: {} output rows, {} pixels, output slices of {} rows ({} pixels max), \
             {} B of heap (free now {} B), set up in {} ms",
            encoder.geometry(),
            encoder.rows().len(),
            encoder.pixels(),
            encoder.out_slice_rows(),
            encoder.out_capacity(),
            encoder.memory(),
            esp_alloc::HEAP.free(),
            t.elapsed().as_millis()
        );

        // ---- MIPI PHY power -------------------------------------------------------------------
        let (dref, mul) = camera::ldo_enable(MIPI_PHY_LDO_MV);
        log::info!("MIPI PHY LDO on, {MIPI_PHY_LDO_MV} mV (dref {dref}, mul {mul})");

        // ---- SCCB and sensor ------------------------------------------------------------------
        let i2c = I2c::new(p.I2C0, I2cConfig::default().with_frequency(Rate::from_khz(SCCB_FREQ_KHZ)))
            .map_err(|e| alloc::format!("I2C: {e:?}"))?
            .with_sda(p.GPIO7)
            .with_scl(p.GPIO8);
        let mut sensor = Sensor::detect(i2c, &SCCB_CANDIDATE_ADDRS)?;
        log::info!("OV9281 found at 0x{:02x}", sensor.addr);

        // Full-resolution table (it ends by starting the stream), then our timing in standby.
        sensor.set_mode_full(WIDTH as u16, X_SHIFT)?;
        sensor.write(sensor::REG_MODE_SELECT, 0)?;
        sensor.write16(sensor::REG_HTS, HTS)?;
        sensor.write16(sensor::REG_VTS, VTS)?;
        let line_us = line_ns() as f32 / 1000.0;
        let exposure = ((EXPOSURE_US as f32 / line_us) as u32).min(VTS as u32 - MAX_EXPOSURE_MARGIN);
        sensor.set_exposure_lines(exposure)?;
        sensor.write(sensor::REG_GAIN, GAIN)?;

        let frame_us = line_us * VTS as f32;
        log::info!(
            "{WIDTH}x{HEIGHT} full resolution (crop shift {X_SHIFT}), HTS {HTS} VTS {VTS}: line {line_us:.2} us, \
             frame {:.3} ms ({:.1} fps), exposure {exposure} lines ({:.2} ms), gain 0x{GAIN:02x}, ISP clock {} MHz",
            frame_us / 1000.0,
            1e6 / frame_us,
            line_us * exposure as f32 / 1000.0,
            240 / (ISP_DIV + 1)
        );
        log::info!(
            "{SLICES} slices of {SLICE_ROWS} rows ({SLICE_BYTES} B, {SLICE_BURSTS} bursts, {:.0} us of readout each) \
             in {SLOTS} slots: each must be processed within {} slice periods ({:.0} us) of becoming ready",
            SLICE_ROWS as f32 * line_us,
            SLOTS - 1,
            (SLOTS - 1) as f32 * SLICE_ROWS as f32 * line_us
        );

        if SWEEP {
            sweep(&mut sensor)?;
            return Ok((None, sensor));
        }

        // ---- Processing on core 1 -------------------------------------------------------------
        let encoder = SendCell(encoder);
        let guard = cpu_control
            .start_app_core(unsafe { &mut *(&raw mut APP_CORE_STACK) }, move || {
                let encoder = encoder;
                processing_core(encoder.0)
            })
            .map_err(|e| alloc::format!("cannot start core 1: {e:?}"))?;
        let t = Instant::now();
        while !PROCESSING_READY.load(SeqCst) {
            if t.elapsed() > Duration::from_secs(10) {
                return Err("core 1 did not get ready".into());
            }
            idle_us(50);
        }

        // ---- CSI receiver + ISP bypass, DMA slice ring ---------------------------------------
        start_receiver()?;
        interrupt::bind_handler(Interrupt::DMA, on_dma);
        interrupt::bind_handler(Interrupt::CSI, on_csi_error);

        // ---- Stream ---------------------------------------------------------------------------
        camera::csi_start();
        sensor.stream(true)?;
        Ok((Some(guard), sensor))
    })();

    match result {
        // The guard keeps core 1 running (dropping it would park the core), the sensor its bus.
        Ok((Some(_guard), sensor)) => report_loop(sensor),
        Ok((None, _)) => loop {
            core::hint::spin_loop();
        },
        Err(e) => {
            log::error!("camera failed: {e}\n{}", esp_alloc::HEAP.stats());
            loop {
                core::hint::spin_loop();
            }
        }
    }
}

/// The receive path set up for the slice ring (`csi_init` resets everything it touches).
fn start_receiver() -> Result<(), String> {
    let csi = camera::CsiConfig {
        width: WIDTH,
        height: HEIGHT,
        lanes: sensor::LANES,
        lane_mbps: sensor::LANE_MBPS,
        line_sync: false,
        burst_words: BURST_WORDS,
        block_bursts: SLICE_BURSTS,
        isp_div: ISP_DIV,
    };
    camera::csi_init(&csi)?;
    let slots: [*mut u8; SLOTS] = core::array::from_fn(slot_buf);
    camera::dma_ring(&slots, SLICE_BYTES, BURST_WORDS);
    Ok(())
}

/// Sensor limits at full resolution: for each (HTS, VTS), the measured frame rate (from the slice
/// count) against the nominal one, and the CSI errors. Core 1 is not started.
fn sweep(sensor: &mut Sensor) -> Result<(), String> {
    interrupt::bind_handler(Interrupt::DMA, on_dma);
    interrupt::bind_handler(Interrupt::CSI, on_csi_error);
    log::info!("SWEEP: {WIDTH}x{HEIGHT}, exposure {EXPOSURE_US} us (or VTS - 10 lines), {SWEEP_MS} ms per setting");
    let mut started = false; // the DMA and bridge registers fault until csi_init enables them
    for &hts in SWEEP_HTS {
        let mut line = String::new();
        for &vts in SWEEP_VTS {
            sensor.stream(false)?;
            if started {
                camera::csi_stop();
            }
            started = true;
            idle_us(5000);
            sensor.write16(sensor::REG_HTS, hts)?;
            sensor.write16(sensor::REG_VTS, vts)?;
            let line_us = 2.0 * hts as f32 / 160.0;
            sensor.set_exposure_lines(((EXPOSURE_US as f32 / line_us) as u32).min(vts as u32 - MAX_EXPOSURE_MARGIN))?;
            start_receiver()?;
            READY.store(0, SeqCst);
            CSI_ERRORS.store(0, SeqCst);
            CSI_ERROR_FLAGS.store(0, SeqCst);
            camera::csi_start();
            sensor.stream(true)?;
            let t0 = Instant::now();
            idle_us(50_000); // first frame
            let r0 = READY.load(SeqCst);
            let t1 = Instant::now();
            sleep_until(t1 + Duration::from_millis(SWEEP_MS));
            let (r1, dt) = (READY.load(SeqCst), (Instant::now() - t1).as_micros() as f32);
            let _ = t0;
            let fps = r1.wrapping_sub(r0) as f32 / S as f32 * 1e6 / dt;
            let nominal = 1e6 / (line_us * vts as f32);
            let (errors, flags) = (CSI_ERRORS.load(SeqCst), CSI_ERROR_FLAGS.load(SeqCst));
            let ok = errors == 0 && (fps - nominal).abs() < 0.02 * nominal;
            log::info!(
                "SWEEP HTS {hts} ({line_us:.2} us) VTS {vts}: {fps:6.1} fps (nominal {nominal:6.1}), CSI errors {errors} (0x{flags:x}) {}",
                if ok { "OK" } else { "BAD" }
            );
            line += &alloc::format!(" {vts}:{}", if ok { "ok" } else { "--" });
        }
        log::info!("SWEEP summary HTS {hts}:{line}");
    }
    sensor.stream(false)?;
    camera::csi_stop();
    log::info!("SWEEP done");
    Ok(())
}

/// The DMA probes of `probe.rs`, in the 640x400 binned mode (one frame = 256000 B, which fits in
/// the slot memory whatever the bridge does).
fn run_probes<'d>(
    i2c0: esp_hal::peripherals::I2C0<'d>,
    sda: esp_hal::peripherals::GPIO7<'d>,
    scl: esp_hal::peripherals::GPIO8<'d>,
) -> Result<(Option<esp_hal::system::AppCoreGuard<'d>>, Sensor<'d>), String> {
    const BYTES: usize = 640 * 400;
    const _: () = assert!(SLOTS * SLICE_BYTES >= BYTES);
    camera::ldo_enable(MIPI_PHY_LDO_MV);
    let i2c = I2c::new(i2c0, I2cConfig::default().with_frequency(Rate::from_khz(SCCB_FREQ_KHZ)))
        .map_err(|e| alloc::format!("I2C: {e:?}"))?
        .with_sda(sda)
        .with_scl(scl);
    let mut sensor = Sensor::detect(i2c, &SCCB_CANDIDATE_ADDRS)?;
    sensor.set_mode_640x400()?;
    sensor.write(sensor::REG_MODE_SELECT, 0)?;
    sensor.write16(sensor::REG_HTS, 728)?;
    sensor.write16(sensor::REG_VTS, 471)?;
    sensor.set_exposure_lines(200)?;
    let cfg = |burst_words, block_bursts| camera::CsiConfig {
        width: 640,
        height: 400,
        lanes: sensor::LANES,
        lane_mbps: sensor::LANE_MBPS,
        line_sync: false,
        burst_words,
        block_bursts,
        isp_div: 2,
    };
    let buf = slot_buf(0);
    for (burst, block) in [(512, 8191), (512, 10), (64, 100)] {
        probe::single_block(&mut sensor, &cfg(burst, block), buf, BYTES)?;
    }
    probe::ring(&mut sensor, &cfg(64, 100), buf, 4, 51200)?;
    log::info!("PROBE done");
    Ok((None, sensor))
}

/// Burn `us` microseconds without touching memory or peripherals, only the cycle counter CSR.
#[inline(never)]
fn idle_us(us: u32) {
    let cycles = || {
        let c: u32;
        unsafe { core::arch::asm!("csrr {0}, mcycle", out(reg) c) };
        c
    };
    let n = us * esp_hal::clock::cpu_clock().as_mhz();
    let c0 = cycles();
    while cycles().wrapping_sub(c0) < n {}
}

fn sleep_until(t: Instant) {
    while Instant::now() < t {
        idle_us(50);
    }
}

/// Stall watchdog: if no slice arrived for `STALL_US`, restart the receive path (sensor stopped
/// meanwhile) and renumber the slices from a frame start in slot 0.
fn watchdog(sensor: &mut Sensor, last: &mut (u32, Instant)) {
    let r = READY.load(SeqCst);
    if r != last.0 {
        *last = (r, Instant::now());
        return;
    }
    if last.1.elapsed() < Duration::from_micros(STALL_US) {
        return;
    }
    let _ = sensor.stream(false);
    camera::csi_stop();
    idle_us(2000);
    if start_receiver().is_ok() {
        // The DMA is stopped: no interrupt can update READY now.
        let restart_at = r.wrapping_add(1).next_multiple_of(RESTART_ALIGN);
        JUMPED.fetch_add(restart_at.wrapping_sub(r), SeqCst);
        READY.store(restart_at, SeqCst);
        camera::csi_start();
    }
    let _ = sensor.stream(true);
    RESTARTS.fetch_add(1, SeqCst);
    *last = (READY.load(SeqCst), Instant::now());
}

/// Once a second: frame rate, processing results, pipeline health and latency; in between, the
/// stall watchdog every 5 ms.
#[inline(never)]
fn report_loop(mut sensor: Sensor) -> ! {
    let mut last = (READY.load(SeqCst), Instant::now());
    let mut reports = 0u32;
    let (mut total_incomplete, mut total_skipped, mut total_torn) = (0, 0, 0);
    let mut window_start = Instant::now();
    let mut window_slices = READY.load(SeqCst);
    let mut window_jumped = JUMPED.load(SeqCst);
    loop {
        while Instant::now() < window_start + REPORT_EVERY {
            idle_us(5000);
            watchdog(&mut sensor, &mut last);
        }
        let now = Instant::now();
        let (slices, jumped) = (READY.load(SeqCst), JUMPED.load(SeqCst));
        let elapsed_us = (now - window_start).as_micros() as f32;
        let received = slices.wrapping_sub(window_slices).wrapping_sub(jumped.wrapping_sub(window_jumped));
        let fps = received as f32 / S as f32 * 1e6 / elapsed_us;
        let processed = PROCESSED.swap(0, SeqCst);
        let incomplete = INCOMPLETE.swap(0, SeqCst);
        let skipped = SKIPPED.swap(0, SeqCst);
        let torn = TORN.swap(0, SeqCst);
        let lag_max = LAG_MAX.swap(0, SeqCst);
        let latency_n = LATENCY_N.swap(0, SeqCst).max(1);
        let latency_avg = LATENCY_SUM.swap(0, SeqCst) / latency_n;
        let frame_latency_avg = FRAME_LATENCY_SUM.swap(0, SeqCst) / FRAME_LATENCY_N.swap(0, SeqCst).max(1);
        let busy_us = BUSY_US.swap(0, SeqCst);
        let busy = busy_us as f32 / elapsed_us * 100.0;
        let busy_per_slice = busy_us / BUSY_N.swap(0, SeqCst).max(1);
        let busy_max = BUSY_MAX.swap(0, SeqCst);
        let encode_us = ENCODE_US.swap(0, SeqCst) / processed.max(1);
        let stretch = STRETCH.load(SeqCst);
        (total_incomplete, total_skipped, total_torn) =
            (total_incomplete + incomplete, total_skipped + skipped, total_torn + torn);
        let (gray_lo, gray_hi) = (stretch & 0xffff, stretch >> 16);
        let (wake_max, latency_max) = (WAKE_MAX.swap(0, SeqCst), LATENCY_MAX.swap(0, SeqCst));
        let frame_latency_max = FRAME_LATENCY_MAX.swap(0, SeqCst);
        let (csi_errors, csi_flags) = (CSI_ERRORS.load(SeqCst), CSI_ERROR_FLAGS.load(SeqCst));
        let (dma_errors, dma_flags, dma_multi) =
            (DMA_ERRORS.load(SeqCst), DMA_ERROR_FLAGS.load(SeqCst), DMA_MULTI.load(SeqCst));
        log::info!(
            "{fps:6.1} fps | processed {processed}, dropped {incomplete} ({total_incomplete}) | \
             slices skipped {skipped} ({total_skipped}), torn {torn} ({total_torn}), lag max {lag_max} | \
             latency us: wake max {wake_max}, slice avg {latency_avg} max {latency_max}, \
             frame avg {frame_latency_avg} max {frame_latency_max} | \
             load {busy:.1}% ({busy_per_slice} us/slice, max {busy_max}) | ring {encode_us} us/frame, gray {gray_lo}..{gray_hi} | \
             CSI errors {csi_errors} (0x{csi_flags:x}), DMA errors {dma_errors} (0x{dma_flags:x}), late {dma_multi}, restarts {}",
            RESTARTS.load(SeqCst)
        );
        if DEBUG_DMA {
            let (status, llp, dar) = camera::dma_debug();
            let (depth, brg_int) = camera::bridge_debug();
            log::info!(
                "  DMA: slices {slices}, status 0x{status:08x}, llp 0x{llp:08x} (item {}), dar 0x{dar:08x}, int 0x{:08x}; \
                 bridge FIFO {depth} words, int_raw 0x{brg_int:x}",
                (llp & !63).wrapping_sub(camera::lli_base()) / 64,
                camera::dma_status()
            );
        }
        window_start = now;
        window_slices = slices;
        window_jumped = jumped;

        reports += 1;
        if TEST_STALL_AT_REPORT == Some(reports) {
            log::warn!("TEST: stopping the receiver (the watchdog must restart it)");
            camera::csi_stop();
        }
        if reports % PREVIEW_EVERY_REPORTS == 0 {
            let _ = PREVIEW_STATE.compare_exchange(PREVIEW_IDLE, PREVIEW_WANTED, SeqCst, SeqCst);
        }
        if PREVIEW_STATE.load(SeqCst) == PREVIEW_READY {
            // READY: this core owns PREVIEW until it sets IDLE.
            let p = unsafe { &*PREVIEW.0.get() };
            print_preview("image", &p.raw, 255);
            print_preview("ring gray", &p.gray, 15);
            print_preview("ring gradient", &p.gradient, 40);
            PREVIEW_STATE.store(PREVIEW_IDLE, SeqCst);
        }
    }
}

/// Low-resolution ASCII rendering, for checking the image over a serial console: values 0..full
/// on a ramp; `OUTSIDE` (not in the ring) blank.
fn print_preview(label: &str, samples: &PreviewSamples, full: usize) {
    const RAMP: &[u8] = b".,:;-=+*#%@";
    let mut out = String::with_capacity((PREVIEW_COLS + 1) * PREVIEW_ROWS + 1);
    out.push('\n');
    for row in samples.chunks(PREVIEW_COLS) {
        out.extend(row.iter().map(|&p| match p {
            OUTSIDE => ' ',
            p => RAMP[(p as usize).min(full) * (RAMP.len() - 1) / full] as char,
        }));
        out.push('\n');
    }
    log::info!("{label}:{out}");
}
