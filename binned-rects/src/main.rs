//! OV9281 2x2 binned (by the sensor) on ESP32-P4 rev v1.3, esp-hal + Embassy on both cores,
//! processed "racing the beam" (step 3 of the plan in README.md).
//!
//! - The sensor outputs a `WIDTH` x `HEIGHT` window of its binned image (horizontal and vertical
//!   crop, `Sensor::set_mode_binned`).
//! - The DMA writes each frame in `SLICES` slices of `SLICE_ROWS` rows into a ring of `SLOTS` slice
//!   buffers (DW-GDMA linked-list mode, the CSI bridge ending a block every `SLICE_BURSTS`
//!   bursts): slice n of the stream lands in slot n % SLOTS. The block-done interrupt publishes it
//!   (`READY`) and wakes the camera task.
//! - Core 1 is the camera core: it owns the sensor (SCCB), the receive path and its interrupts,
//!   and runs one Embassy task that processes every slice as soon as it lands (for now the ring
//!   encoder of ../no-hardware-binning, at the sensor's binned resolution) and restarts the receive
//!   path when no slice arrives for `STALL_US` (the stall watchdog).
//! - Core 0 runs the report (once a second, previews every 10 s); later the robot logic.
//!
//! Slot reuse: once block n + SLOTS - 1 is complete, the DMA writes slice n + SLOTS into slice n's
//! slot, so slice n must be processed within SLOTS - 1 slice periods. Skipped (overwritten before
//! its turn) and torn (overwritten while processed) slices drop their frame.
//!
//! Only the camera task uses the PIE on core 1 (esp-rtos does not save the q registers).

#![no_std]
#![no_main]

extern crate alloc;

mod camera;
mod console;
mod fmath;
mod ring;
mod sensor;

use alloc::string::String;
use core::cell::UnsafeCell;
use core::future::poll_fn;
use core::mem::MaybeUninit;
use core::ptr;
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU8, Ordering::SeqCst};
use core::task::Poll;

use embassy_executor::Spawner;
use embassy_futures::select::{Either, select};
use embassy_sync::waitqueue::AtomicWaker;
use embassy_time::{Duration as EDuration, Ticker, Timer};
use esp_hal::{
    clock::{ClockConfig, ll::*},
    handler,
    i2c::master::{Config as I2cConfig, I2c},
    interrupt::{self, Priority},
    peripherals::{GPIO7, GPIO8, I2C0, Interrupt},
    system::Stack,
    time::{Instant, Rate},
    timer::timg::TimerGroup,
};
use esp_rtos::embassy::Executor;
use static_cell::StaticCell;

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
// Sensor mode: 2x2 binned, cropped.
// ---------------------------------------------------------------------------------------------

/// Output window in binned pixels (width a multiple of 32, so that 16-row slices are whole
/// 512-byte bursts), centred on the binned image plus the shifts. Minisumo: the ring out to the
/// horizon is r = 193 (2.14 px per degree), and the encoder keeps 24 px from the left and right
/// edges: 448 x 400.
const WIDTH: u32 = 448;
const HEIGHT: u32 = 400;
const X_SHIFT: i16 = 0;
const Y_SHIFT: i16 = 0;

/// Line length (register units: 2 pixel clocks at 160 MHz -> 9.1 us at 728). Shorter lines never
/// stream (measured in both binned and full-resolution modes).
const HTS: u16 = 728;
/// Frame length in lines (frame rate = 1 / (VTS x line time)): 471 = 232.7 fps at 400 rows.
const VTS: u16 = 700;
/// Exposure time; must stay below (VTS - 10) lines.
const EXPOSURE_US: u32 = 1820;
/// Analog gain, 0x3509 (0x10 = 1x, 4 fractional bits).
const GAIN: u8 = 0x80;
const MAX_EXPOSURE_MARGIN: u32 = 10;
/// ISP (bypass) clock: PLL_F240M / (ISP_DIV + 1).
const ISP_DIV: u32 = 1;

const fn line_ns(hts: u16) -> u32 {
    2 * hts as u32 * 1000 / 160
}

// ---------------------------------------------------------------------------------------------
// Slice pipeline.
// ---------------------------------------------------------------------------------------------

/// CSI bridge burst in 64-bit words (512 B): slices must be whole bursts.
const BURST_WORDS: u32 = 64;
const ROW_BYTES: usize = WIDTH as usize;
/// Rows per slice (must divide HEIGHT; a slice must be whole bursts and whole cache lines).
const SLICE_ROWS: usize = 16;
const SLICE_BYTES: usize = SLICE_ROWS * ROW_BYTES;
const SLICES: usize = HEIGHT as usize / SLICE_ROWS;
const SLICE_BURSTS: u32 = (SLICE_BYTES / (BURST_WORDS as usize * 8)) as u32;
/// Slice buffers in the DMA ring.
const SLOTS: usize = 16;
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
/// Measure the sensor's limits instead of running the pipeline: for each window of
/// `SWEEP_WINDOWS`, stream each (HTS, VTS) of `SWEEP_HTS` x (rows + `SWEEP_BLANKING`) for
/// `SWEEP_MS` and log the frame rate and the errors.
const SWEEP: bool = false;
/// (width, height, y_shift).
const SWEEP_WINDOWS: &[(u16, u16, i16)] = &[(448, 400, 0), (448, 208, 0), (448, 208, -96), (448, 208, 96)];
const SWEEP_HTS: &[u16] = &[728];
const SWEEP_BLANKING: &[u16] = &[10, 20, 30, 40, 50, 71];
const SWEEP_MS: u64 = 300;
/// Test of the stall watchdog: the camera core stops the receiver once, at this report.
const TEST_STALL_AT_REPORT: Option<u32> = None;
/// Log the DMA and CSI bridge state with every report.
const DEBUG_DMA: bool = false;

/// Priority of the pipeline's interrupts (core 1). esp-rtos' scheduler uses priority 1.
const ISR_PRIORITY: Priority = Priority::Priority2;

const REPORT_EVERY: EDuration = EDuration::from_secs(1);
const PREVIEW_EVERY_REPORTS: u32 = 10;

// ---------------------------------------------------------------------------------------------
// Ring: the floor area the robot does not hide, from the lens and robot model.
// ---------------------------------------------------------------------------------------------

/// Extra binning in the encoder: none (the sensor bins).
const RING_BIN: usize = 1;
/// Lens: equidistant fisheye, 4.28 px per degree at full resolution, 2.14 binned (90 degrees at
/// r = 193), centred on the binned image.
const PX_PER_DEG: f32 = 2.14;
/// Robot model (mm): camera above the centre of a square robot, a block `ROBOT_TOP` high whose
/// front slopes from the centre line (`SLOPE_FROM`) down to the blade tip on the floor.
const CAMERA_HEIGHT: f32 = 50.0;
const ROBOT_HALF: f32 = 50.0;
const ROBOT_TOP: f32 = 30.0;
const SLOPE_FROM: f32 = 0.0;

/// Sides: floor visible from 68 degrees, back corners from 74, straight ahead from 45 (the blade
/// tip), out to the horizon (90 degrees).
fn ring_geometry() -> RingGeometry {
    let px_per_rad = PX_PER_DEG * 180.0 / core::f32::consts::PI;
    RingGeometry {
        cx: (WIDTH as f32 - 1.0) / 2.0 - X_SHIFT as f32,
        cy: (HEIGHT as f32 - 1.0) / 2.0 - Y_SHIFT as f32,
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

/// Stack of core 1's main thread, which runs the camera core's executor.
const CAMERA_STACK: usize = 16 * 1024;
static mut CAMERA_CORE_STACK: Stack<CAMERA_STACK> = Stack::new();

// ---------------------------------------------------------------------------------------------
// Interrupt side: DMA block done, CSI errors (core 1).
// ---------------------------------------------------------------------------------------------

/// Number of slices complete in memory since start (wrapping): slice number `n` (from 0) is frame
/// `n / SLICES`, slice `n % SLICES`, in slot `n % SLOTS`.
static READY: AtomicU32 = AtomicU32::new(0);
/// Time (us, low 32 bits) at which each slice became complete.
static READY_AT: [AtomicU32; READY_SLOTS] = [const { AtomicU32::new(0) }; READY_SLOTS];
/// Woken when `READY` changes.
static SLICE_WAKER: AtomicWaker = AtomicWaker::new();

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
    SLICE_WAKER.wake();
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
static WAKES: AtomicU32 = AtomicU32::new(0); // times the camera task waited for a slice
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

/// Set by the camera core once the stream runs (the report starts then).
static STREAMING: AtomicBool = AtomicBool::new(false);
/// Set by the report (core 0) to make the camera core stop the receiver once (watchdog test).
static STOP_RECEIVER: AtomicBool = AtomicBool::new(false);

const PREVIEW_COLS: usize = 64;
const PREVIEW_ROWS: usize = 24;
type PreviewSamples = [u8; PREVIEW_COLS * PREVIEW_ROWS];
const OUTSIDE: u8 = 255;

/// Preview handoff between the report (core 0) and the camera core: IDLE -> WANTED (core 0) ->
/// READY (core 1, after filling `PREVIEW`) -> IDLE (core 0, after printing it). Whoever moved the
/// state last owns `PREVIEW`.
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

impl Preview {
    const fn new() -> Self {
        Self {
            raw: [0; PREVIEW_COLS * PREVIEW_ROWS],
            gray: [OUTSIDE; PREVIEW_COLS * PREVIEW_ROWS],
            gradient: [OUTSIDE; PREVIEW_COLS * PREVIEW_ROWS],
        }
    }
}

struct SyncCell<T>(UnsafeCell<T>);
unsafe impl<T> Sync for SyncCell<T> {}

static PREVIEW: SyncCell<Preview> = SyncCell(UnsafeCell::new(Preview::new()));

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

    /// The per-slice work: ring encoding, then whatever consumes the completed output slices
    /// (here: the gray-stretch histogram and the preview), and preview sampling.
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
        SLICE_ROWS as u32 * line_ns(HTS) / 1000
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

/// The receive path set up for the slice ring of a `width` x `height` window (`csi_init` resets
/// everything it touches).
fn start_receiver(width: u32, height: u32) -> Result<(), String> {
    let slice_bytes = SLICE_ROWS * width as usize;
    if slice_bytes > SLICE_BYTES || height as usize % SLICE_ROWS != 0 || slice_bytes % (BURST_WORDS as usize * 8) != 0 {
        return Err(alloc::format!("window {width}x{height} does not fit the slices"));
    }
    let csi = camera::CsiConfig {
        width,
        height,
        lanes: sensor::LANES,
        lane_mbps: sensor::LANE_MBPS,
        line_sync: false,
        burst_words: BURST_WORDS,
        block_bursts: (slice_bytes / (BURST_WORDS as usize * 8)) as u32,
        isp_div: ISP_DIV,
    };
    camera::csi_init(&csi)?;
    let slots: [*mut u8; SLOTS] = core::array::from_fn(slot_buf);
    camera::dma_ring(&slots, slice_bytes, BURST_WORDS);
    Ok(())
}

/// Program the sensor's window, timing, exposure and gain, in standby.
fn configure_sensor(sensor: &mut Sensor, width: u16, height: u16, y_shift: i16, hts: u16, vts: u16) -> Result<u32, String> {
    // The table ends by starting the stream: stop it, then set our timing in standby.
    sensor.set_mode_binned(width, height, X_SHIFT, y_shift)?;
    sensor.write(sensor::REG_MODE_SELECT, 0)?;
    sensor.write16(sensor::REG_HTS, hts)?;
    sensor.write16(sensor::REG_VTS, vts)?;
    let line_us = line_ns(hts) as f32 / 1000.0;
    let exposure = ((EXPOSURE_US as f32 / line_us) as u32).min(vts as u32 - MAX_EXPOSURE_MARGIN);
    sensor.set_exposure_lines(exposure)?;
    sensor.write(sensor::REG_GAIN, GAIN)?;
    Ok(exposure)
}

/// Wait until `READY` differs from `seen`, for at most `STALL_US`: false on timeout.
async fn wait_ready(seen: u32) -> bool {
    let changed = poll_fn(|cx| {
        SLICE_WAKER.register(cx.waker());
        if READY.load(SeqCst) != seen { Poll::Ready(()) } else { Poll::Pending }
    });
    WAKES.fetch_add(1, SeqCst);
    matches!(select(changed, Timer::after(EDuration::from_micros(STALL_US))).await, Either::First(()))
}

/// Stall watchdog: restart the receive path (sensor stopped meanwhile) and renumber the slices
/// from a frame start in slot 0. Returns the new `READY`.
async fn restart_receiver(sensor: &mut Sensor<'_>) -> u32 {
    let r = READY.load(SeqCst);
    let _ = sensor.stream(false);
    camera::csi_stop();
    Timer::after(EDuration::from_millis(2)).await;
    if start_receiver(WIDTH, HEIGHT).is_ok() {
        // The DMA is stopped: no interrupt can update READY now.
        let restart_at = r.wrapping_add(1).next_multiple_of(RESTART_ALIGN);
        JUMPED.fetch_add(restart_at.wrapping_sub(r), SeqCst);
        READY.store(restart_at, SeqCst);
        camera::csi_start();
    }
    let _ = sensor.stream(true);
    RESTARTS.fetch_add(1, SeqCst);
    READY.load(SeqCst)
}

/// Peripherals the camera core owns.
struct CameraHw {
    i2c: I2C0<'static>,
    sda: GPIO7<'static>,
    scl: GPIO8<'static>,
}

/// The camera core: set-up, self-test and benchmark, then the slice loop (never returns unless
/// the set-up fails or `SWEEP` is on).
#[embassy_executor::task]
async fn camera_task(hw: CameraHw) {
    if let Err(e) = camera_main(hw).await {
        log::error!("camera failed: {e}\n{}", esp_alloc::HEAP.stats());
    }
}

async fn camera_main(hw: CameraHw) -> Result<(), String> {
    // ---- Ring encoder, self-test, benchmark ---------------------------------------------------
    let t = Instant::now();
    let mut encoder = RingEncoder::new(WIDTH as usize, HEIGHT as usize, RING_BIN, ring_geometry(), SLICE_ROWS / RING_BIN)?;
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
    check_ring_encoder();
    benchmark_ring_encoder(&mut encoder);

    // ---- MIPI PHY power, SCCB and sensor ------------------------------------------------------
    let (dref, mul) = camera::ldo_enable(MIPI_PHY_LDO_MV);
    log::info!("MIPI PHY LDO on, {MIPI_PHY_LDO_MV} mV (dref {dref}, mul {mul})");
    let i2c = I2c::new(hw.i2c, I2cConfig::default().with_frequency(Rate::from_khz(SCCB_FREQ_KHZ)))
        .map_err(|e| alloc::format!("I2C: {e:?}"))?
        .with_sda(hw.sda)
        .with_scl(hw.scl);
    let mut sensor = Sensor::detect(i2c, &SCCB_CANDIDATE_ADDRS)?;
    log::info!("OV9281 found at 0x{:02x}", sensor.addr);

    // Bound from this core: the interrupts are routed to core 1.
    interrupt::bind_handler(Interrupt::DMA, on_dma);
    interrupt::bind_handler(Interrupt::CSI, on_csi_error);

    if SWEEP {
        return sweep(&mut sensor).await;
    }

    let exposure = configure_sensor(&mut sensor, WIDTH as u16, HEIGHT as u16, Y_SHIFT, HTS, VTS)?;
    let line_us = line_ns(HTS) as f32 / 1000.0;
    let frame_us = line_us * VTS as f32;
    log::info!(
        "{WIDTH}x{HEIGHT} binned (shift {X_SHIFT}, {Y_SHIFT}), HTS {HTS} VTS {VTS}: line {line_us:.2} us, \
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

    // ---- Stream -------------------------------------------------------------------------------
    start_receiver(WIDTH, HEIGHT)?;
    camera::csi_start();
    sensor.stream(true)?;
    STREAMING.store(true, SeqCst);

    let mut frame = FrameState {
        complete: false,
        encoder,
        encode_us: 0,
        out_done: 0,
        want_preview: false,
        preview: Preview::new(),
    };
    // Next slice to process (number as in READY, wrapping); starts at the first frame boundary.
    let mut next: Option<u32> = None;
    loop {
        if STOP_RECEIVER.swap(false, SeqCst) {
            log::warn!("TEST: stopping the receiver (the watchdog must restart it)");
            camera::csi_stop();
        }
        let ready = READY.load(SeqCst);
        let ahead = next.map_or(0, |n| ready.wrapping_sub(n) as i32);
        if ready == 0 || ahead <= 0 {
            if !wait_ready(ready).await {
                // Nothing for STALL_US: restart, and resume at the first slice after the restart.
                if next.is_some_and(|n| n % S != 0) {
                    INCOMPLETE.fetch_add(1, SeqCst);
                }
                next = Some(restart_receiver(&mut sensor).await);
                continue;
            }
            if next.is_none() {
                next = Some(READY.load(SeqCst).next_multiple_of(S));
            }
            continue;
        }
        let n = next.unwrap();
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
        }
        process_slice(n, k, ready_at, &mut frame);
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

/// Sensor limits: for each window and (HTS, VTS), the measured frame rate (from the slice count)
/// against the nominal one, and the CSI errors.
async fn sweep(sensor: &mut Sensor<'_>) -> Result<(), String> {
    log::info!("SWEEP: exposure {EXPOSURE_US} us (or VTS - 10 lines), {SWEEP_MS} ms per setting");
    let mut started = false; // the DMA and bridge registers fault until csi_init enables them
    for &(w, h, y_shift) in SWEEP_WINDOWS {
        let slices = h as u32 / SLICE_ROWS as u32;
        for &hts in SWEEP_HTS {
            let mut line = String::new();
            for &blank in SWEEP_BLANKING {
                let vts = h + blank;
                if started {
                    camera::csi_stop();
                }
                started = true;
                configure_sensor(sensor, w, h, y_shift, hts, vts)?;
                Timer::after(EDuration::from_millis(5)).await;
                start_receiver(w as u32, h as u32)?;
                READY.store(0, SeqCst);
                CSI_ERRORS.store(0, SeqCst);
                CSI_ERROR_FLAGS.store(0, SeqCst);
                camera::csi_start();
                sensor.stream(true)?;
                Timer::after(EDuration::from_millis(50)).await; // first frame (and its start-up error)
                let (r0, e0) = (READY.load(SeqCst), CSI_ERRORS.load(SeqCst));
                let t1 = Instant::now();
                Timer::after(EDuration::from_millis(SWEEP_MS)).await;
                let (r1, dt) = (READY.load(SeqCst), (Instant::now() - t1).as_micros() as f32);
                let fps = r1.wrapping_sub(r0) as f32 / slices as f32 * 1e6 / dt;
                let line_us = line_ns(hts) as f32 / 1000.0;
                let nominal = 1e6 / (line_us * vts as f32);
                let (errors, flags) = (CSI_ERRORS.load(SeqCst) - e0, CSI_ERROR_FLAGS.load(SeqCst));
                let ok = errors == 0 && (fps - nominal).abs() < 0.02 * nominal;
                log::info!(
                    "SWEEP {w}x{h} (y shift {y_shift}) HTS {hts} ({line_us:.2} us) VTS {vts} (+{blank}): {fps:6.1} fps (nominal {nominal:6.1}), \
                     CSI errors {errors} after start-up (flags 0x{flags:x}) {}",
                    if ok { "OK" } else { "BAD" }
                );
                line += &alloc::format!(" +{blank}:{}", if ok { "ok" } else { "--" });
                sensor.stream(false)?;
            }
            log::info!("SWEEP summary {w}x{h} (y shift {y_shift}) HTS {hts}:{line}");
        }
    }
    camera::csi_stop();
    log::info!("SWEEP done");
    Ok(())
}

// ---------------------------------------------------------------------------------------------
// Start-up and report (core 0).
// ---------------------------------------------------------------------------------------------

/// CPU 360 MHz from CPLL, memory and system bus 180 MHz, APB 90 MHz; MPLL 400 MHz (PSRAM).
fn clock_config_360() -> ClockConfig {
    ClockConfig {
        cpu_root_clk: Some(CpuRootClkConfig::Cpll),
        cpll_clk: Some(CpllClkConfig::_360),
        mpll_clk: Some(MpllClkConfig::_400),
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

#[esp_rtos::main]
async fn main(_spawner: Spawner) {
    console::init_logger(log::LevelFilter::Info);
    let p = esp_hal::init(esp_hal::Config::default().with_cpu_clock(clock_config_360()));
    log::info!(
        "ESP32-P4 rev {:?}, CPU {} MHz",
        esp_hal::efuse::chip_revision(),
        esp_hal::clock::cpu_clock().as_mhz()
    );

    // ---- Heap (low RAM first, then the bootloader's area, then the upper RAM) and slots ----------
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

    let timg0 = TimerGroup::new(p.TIMG0);
    esp_rtos::start(timg0.timer0, p.FROM_CPU_INTR0);

    // ---- The camera core ------------------------------------------------------------------------
    let hw = CameraHw { i2c: p.I2C0, sda: p.GPIO7, scl: p.GPIO8 };
    let stack = unsafe { &mut *(&raw mut CAMERA_CORE_STACK) };
    esp_rtos::start_second_core(p.CPU_CTRL, p.FROM_CPU_INTR1, stack, move || {
        enable_pie();
        static EXECUTOR: StaticCell<Executor> = StaticCell::new();
        EXECUTOR.init(Executor::new()).run(|spawner| {
            spawner.spawn(camera_task(hw).expect("camera task"));
        });
    });

    while !STREAMING.load(SeqCst) {
        Timer::after(EDuration::from_millis(10)).await;
    }
    report_loop().await;
}

/// Once a second: frame rate, processing results, pipeline health and latency.
async fn report_loop() -> ! {
    let mut reports = 0u32;
    let (mut total_incomplete, mut total_skipped, mut total_torn) = (0, 0, 0);
    let mut window_start = Instant::now();
    let mut window_slices = READY.load(SeqCst);
    let mut window_jumped = JUMPED.load(SeqCst);
    let mut ticker = Ticker::every(REPORT_EVERY);
    loop {
        ticker.next().await;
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
        let wakes = WAKES.swap(0, SeqCst);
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
             load {busy:.1}% ({busy_per_slice} us/slice, max {busy_max}), waits {wakes} | ring {encode_us} us/frame, \
             gray {gray_lo}..{gray_hi} | CSI errors {csi_errors} (0x{csi_flags:x}), DMA errors {dma_errors} \
             (0x{dma_flags:x}), late {dma_multi}, restarts {}",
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
            STOP_RECEIVER.store(true, SeqCst);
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
