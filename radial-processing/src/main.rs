//! OV9281 2x2 binned (by the sensor) on ESP32-P4 rev v1.3, esp-hal + Embassy on both cores,
//! processed "racing the beam" into rectangles, with frames saved to PSRAM slots (step 5 of the
//! plan in README.md).
//!
//! - The sensor outputs a `WIDTH` x `HEIGHT` window of its binned image (horizontal and vertical
//!   crop, `Sensor::set_mode_binned`).
//! - The DMA writes each frame in `SLICES` slices of `SLICE_ROWS` rows into a ring of `SLOTS` slice
//!   buffers (DW-GDMA linked-list mode, the CSI bridge ending a block every `SLICE_BURSTS`
//!   bursts): slice n of the stream lands in slot n % SLOTS. The block-done interrupt publishes it
//!   (`READY`) and wakes the camera task.
//! - Core 1 is the camera core: it owns the sensor (SCCB), the receive path and its interrupts,
//!   and runs one Embassy task that processes every slice as soon as it lands (the rectangle
//!   encoder, `rects.rs`: the output is a set of rectangles of 16-bit dx/dy/gray pixels, each one
//!   complete as soon as its rows are in) and restarts the receive path when no slice arrives for
//!   `STALL_US` (the stall watchdog).
//! - Frames can be saved into a pool of PSRAM slots (`slots.rs`): raw, processed or both, a
//!   number of consecutive frames or a recorder of the last frames until frozen. Core 0 sends the
//!   commands (`COMMANDS`), the camera core applies them at frame starts and reports each capture's
//!   end (`EVENTS`).
//! - Core 0 runs the report (once a second, previews every 10 s), the capture test
//!   (`CAPTURE_TEST`); later the robot logic.
//!
//! Slot reuse: once block n + SLOTS - 1 is complete, the DMA writes slice n + SLOTS into slice n's
//! slot, so slice n must be processed within SLOTS - 1 slice periods. Skipped (overwritten before
//! its turn) and torn (overwritten while processed) slices drop their frame.
//!
//! Only the camera task uses the PIE on core 1, and only the edge task (`edge_task.rs`) on core 0
//! (esp-rtos does not save the q registers).

#![no_std]
#![no_main]

extern crate alloc;

mod camera;
mod cell_frame;
mod cells;
mod radial;
mod radial_fit;
mod radial_frame;
mod console;
mod fmath;
mod dump;
mod edge_task;
mod edges;
mod rects;
mod results;
mod ring;
mod robot;
mod sensor;
mod slots;

use alloc::string::String;
use core::cell::UnsafeCell;
use core::future::poll_fn;
use core::mem::MaybeUninit;
use core::ptr;
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU8, Ordering::SeqCst};
use core::task::Poll;

use embassy_executor::Spawner;
use embassy_futures::select::{Either, select};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel, waitqueue::AtomicWaker};
use embassy_time::{Duration as EDuration, Ticker, Timer};
use esp_hal::{
    clock::{ClockConfig, ll::*},
    handler,
    i2c::master::{Config as I2cConfig, I2c},
    interrupt::{self, Priority},
    peripherals::{GPIO7, GPIO8, I2C0, Interrupt},
    psram::{Psram, PsramConfig, PsramTimingParams},
    system::Stack,
    time::{Instant, Rate},
    timer::timg::TimerGroup,
};
use esp_rtos::embassy::{Executor, InterruptExecutor};
use static_cell::StaticCell;

#[allow(unused_imports)]
use fmath::F32Ext;
use rects::{Rect, RectEncoder};
use results::{FrameEdges, FrameResult};
use ring::{Occluder, RingGeometry};
use sensor::Sensor;
use slots::{CaptureDone, Command, KIND_PROCESSED, KIND_RAW, SlotHeader};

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

/// What the camera is set up for: window, frame rate and rectangles.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[allow(dead_code)]
enum Robot {
    /// The floor ring out to the horizon (r = 193 binned px at 2.14 px per degree) minus the
    /// robot's shadow: 448 x 400, covered by `band_cover` rectangles.
    Minisumo,
    /// 90 degrees vertically (448 x 208), `LF_BANDS` bands of `LF_WIDTH` columns that can move
    /// horizontally ("turning the head").
    LineFollower,
}
const ROBOT: Robot = Robot::Minisumo;

/// What the camera core computes from the slices.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Pipeline {
    /// The binned-rects pipeline: rectangle encoder (dx/dy/gray), edge detection on core 0.
    #[allow(dead_code)]
    Rects,
    /// Cell edgels over the whole window (`cell_frame.rs`); the rectangle encoder is reduced to
    /// one dummy 8x8 rectangle and never runs.
    #[allow(dead_code)]
    Cells,
    /// Radial processing (`radial_frame.rs`): polar resampling + runs per ray on the camera core,
    /// floor levels + dohyo fit + obstacle spans on core 0. Dummy rectangle encoder as for Cells.
    Radial,
}
const PIPELINE: Pipeline = Pipeline::Radial;

/// Output window in binned pixels (width a multiple of 32, so that 16-row slices are whole
/// 512-byte bursts), centred on the binned image plus the shifts.
const WIDTH: u32 = 448;
const HEIGHT: u32 = match ROBOT {
    Robot::Minisumo => 400,
    Robot::LineFollower => 208,
};
const X_SHIFT: i16 = 0;
const Y_SHIFT: i16 = 0;

/// Line length (register units: 2 pixel clocks at 160 MHz -> 9.1 us at 728). Shorter lines never
/// stream (measured in both binned and full-resolution modes).
const HTS: u16 = 728;
/// Frame length in lines (frame rate = 1 / (VTS x line time)); at least HEIGHT + 30.
const VTS: u16 = match ROBOT {
    Robot::Minisumo => 800,     // 137 fps
    Robot::LineFollower => 279, // 392 fps
};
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

/// Overload policy: a frame whose first slice is already this many slices behind is skipped
/// whole (instead of being torn half-way, and the next one too).
const SKIP_LAG: usize = SLOTS / 2;
/// Copy frames into the slots by DMA (DW-GDMA channel 1) instead of CPU copies.
const COPY_DMA: bool = true;
/// While copies are pending, the camera task polls them this often when no slice arrives.
const COPY_POLL_US: u64 = 100;

/// Run the capture test on core 0 (raw, processed, both with a reference check, recorder, pool
/// limit), starting at this report.
const CAPTURE_TEST: Option<u32> = None;
/// Dump test (core 0), from this report on: raw frames and raw + processed frames captured, then
/// dumped to the host over the console (`tools/slots.py` decodes them).
const DUMP_TEST: Option<u32> = Some(3);
const DUMP_RAW_FRAMES: u32 = 16;
const DUMP_BOTH_FRAMES: u32 = 3;
/// Times each capture is dumped (more than once: longer runs for measuring the dump's effect).
const DUMP_REPEAT: u32 = 1;
/// Console baud rate, set at start-up (the bootloader's 115200 is ~11 KB/s: 16 s per raw frame).
/// `scratchpad/run.sh` monitors at this rate.
const CONSOLE_BAUD: u32 = 4_000_000;
/// After the capture test: measure how core 0's memory traffic slows the camera core.
const STRESS_TEST: bool = false;
/// Core 0 reading PSRAM at full speed (~120 MB/s) stalls the camera core (frames torn): read
/// slots in bursts of at most this many bytes, with `PSRAM_PAUSE` between them.
const PSRAM_BURST: usize = 64 * 1024;
const PSRAM_PAUSE: EDuration = EDuration::from_millis(10);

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

/// Minisumo rectangles: bands of this many window rows.
const BAND_ROWS: usize = 16;
/// Minisumo: blocks whose ring pixels are all less than this far from the vertical (degrees) are
/// encoded at bin 2 (the near floor is oversampled); `None`: all at bin 1.
const BIN2_BELOW_DEG: Option<f32> = Some(70.0);
/// Line follower: bands, their width (window pixels; 192 ~ 90 degrees) and bin.
const LF_BANDS: usize = 6;
const LF_WIDTH: usize = 192;
const LF_BIN: usize = 2;
/// Line follower test: core 0 moves the bands by 8 px after each result (`Command::MoveX`), back
/// and forth across the window.
const HEAD_SWEEP: bool = true;
/// Edge detection (`edges.rs`): thresholds etc. in `EdgeParams::default()`; at most this many
/// edgels chained per frame (the chaining costs per edgel: a cluttered scene must not overrun the
/// frame).
const EDGE_BUDGET: u32 = 3000;
/// Print the segments of one frame every this many reports (0: never).
const EDGE_PRINT_EVERY_REPORTS: u32 = 10;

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

fn rect_set(robot: Robot, bin2_below_deg: Option<f32>, lf_bin: usize) -> Result<alloc::vec::Vec<Rect>, String> {
    match robot {
        Robot::Minisumo => rects::band_cover(
            WIDTH as usize,
            HEIGHT as usize,
            &ring_geometry(),
            BAND_ROWS,
            bin2_below_deg.map(|deg| deg * PX_PER_DEG),
        ),
        Robot::LineFollower => Ok(rects::column_bands(WIDTH as usize, HEIGHT as usize, LF_WIDTH, LF_BANDS, lf_bin)),
    }
}

/// One in this many pixels of each rectangle feeds the gray-stretch histogram.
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
static ENCODE_US: AtomicU32 = AtomicU32::new(0); // encoding time of the processed frames
static START_MAX: AtomicU32 = AtomicU32::new(0); // longest frame start (position changes: re-planning), us
static POLICY_SKIPS: AtomicU32 = AtomicU32::new(0); // frames skipped whole at their start (SKIP_LAG)
static START_LAG_MAX: AtomicU32 = AtomicU32::new(0); // lag at the first slice of a frame
static SAVED: AtomicU32 = AtomicU32::new(0); // frames saved into slots
static COPY_US: AtomicU32 = AtomicU32::new(0); // time copying to the slots and writing them back
static COPY_LATE: AtomicU32 = AtomicU32::new(0); // raw slice copies finished after their source was reused
static MODE: AtomicU8 = AtomicU8::new(0); // 0 processing, else 1 + capture kind (| 0x10: recorder)
static REPLANS: AtomicU32 = AtomicU32::new(0);
static STRETCH: AtomicU32 = AtomicU32::new(0); // gray stretch range of the last frame: lo | hi << 16

/// Core 0 -> camera core.
static COMMANDS: Channel<CriticalSectionRawMutex, Command, 4> = Channel::new();
/// Camera core -> core 0: a capture or recorder has ended.
static EVENTS: Channel<CriticalSectionRawMutex, CaptureDone, 4> = Channel::new();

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
/// Samples of one frame: raw image, and encoded gray level and gradient (`OUTSIDE` if the sample is
/// not in a rectangle).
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

/// Copies into the slots by DMA, queued in order and run as chains on DW-GDMA channel 1 (polled).
struct Copier {
    pending: alloc::collections::VecDeque<(camera::M2mCopy, Option<u32>)>,
    /// Copies at the front of `pending` in the running chain.
    running: usize,
    submitted: u64,
    completed: u64,
}

impl Copier {
    fn new() -> Self {
        Self { pending: alloc::collections::VecDeque::with_capacity(256), running: 0, submitted: 0, completed: 0 }
    }

    /// Queue a copy; `guard`: the slice number whose ring slot is the source (checked at the end).
    fn submit(&mut self, src: *const u8, dst: *mut u8, len: usize, guard: Option<u32>) {
        self.pending.push_back((camera::M2mCopy { src, dst, len }, guard));
        self.submitted += 1;
    }

    fn poll(&mut self) {
        if self.running > 0 {
            if camera::m2m_busy() {
                return;
            }
            let errors = camera::m2m_take_status() & 0x003f_7fe0;
            if errors != 0 {
                DMA_ERRORS.fetch_add(1, SeqCst);
                DMA_ERROR_FLAGS.fetch_or(errors << 8, SeqCst);
            }
            let ready = READY.load(SeqCst);
            for _ in 0..self.running {
                if let Some((_, Some(n))) = self.pending.pop_front() {
                    if ready.wrapping_sub(n) as usize >= SLOTS {
                        COPY_LATE.fetch_add(1, SeqCst);
                    }
                }
            }
            self.completed += self.running as u64;
            self.running = 0;
        }
        if !self.pending.is_empty() {
            self.running = camera::m2m_start(self.pending.iter().map(|(c, _)| *c));
        }
    }

    fn idle(&self) -> bool {
        self.pending.is_empty()
    }

    fn drain(&mut self) {
        while !self.idle() {
            self.poll();
        }
    }

    /// The controller was reset (receiver restart): run the lost chain again.
    fn reset(&mut self) {
        self.running = 0;
        self.poll();
    }
}

/// A capture or recorder in progress (camera core).
enum CaptureMode {
    Off,
    /// `remaining` frames still to save.
    Capture { remaining: u32 },
    /// Ring of slots, the next one to write, how many hold a frame, and their frame numbers.
    Recorder { ring: alloc::vec::Vec<usize>, frames: alloc::vec::Vec<u32>, next: usize, filled: usize },
}

struct Capture {
    mode: CaptureMode,
    kind: u8,
    id: u32,
    saved: u32,
    gaps: u32,
    dropped: u32,
    last_frame: Option<u32>,
    /// Slot of the frame in progress.
    slot: Option<usize>,
    /// Saved slots waiting for their copies (copy sequence number) before being published, and the
    /// end-of-capture event waiting for them.
    unpublished: alloc::collections::VecDeque<(usize, u64)>,
    event: Option<CaptureDone>,
}

impl Capture {
    fn new() -> Self {
        Self {
            mode: CaptureMode::Off,
            kind: 0,
            id: 0,
            saved: 0,
            gaps: 0,
            dropped: 0,
            last_frame: None,
            slot: None,
            unpublished: alloc::collections::VecDeque::new(),
            event: None,
        }
    }

    fn active(&self) -> bool {
        !matches!(self.mode, CaptureMode::Off)
    }

    fn command(&mut self, cmd: Command) {
        match cmd {
            Command::Process => self.end(true, false),
            Command::Freeze => self.end(false, false),
            Command::Capture { kind, frames } | Command::Recorder { kind, frames } => {
                self.end(true, false);
                self.id += 1;
                (self.kind, self.saved, self.gaps, self.dropped, self.last_frame) = (kind, 0, 0, 0, None);
                self.mode = if let Command::Capture { .. } = cmd {
                    CaptureMode::Capture { remaining: frames }
                } else {
                    let ring: alloc::vec::Vec<usize> = (0..frames).map_while(|_| slots::alloc()).collect();
                    if ring.is_empty() {
                        self.finish(true, false);
                        return;
                    }
                    CaptureMode::Recorder { frames: alloc::vec![0; ring.len()], ring, next: 0, filled: 0 }
                };
                MODE.store(1 + kind | if let Command::Recorder { .. } = cmd { 0x10 } else { 0 }, SeqCst);
            }
            Command::MoveX { .. } => {} // handled by FrameState::start
        }
    }

    /// The slot for a frame starting now (None: not saving).
    fn begin_frame(&mut self) -> Option<usize> {
        match &self.mode {
            CaptureMode::Off => None,
            CaptureMode::Capture { .. } => {
                if self.slot.is_none() {
                    self.slot = slots::alloc();
                    if self.slot.is_none() {
                        self.finish(true, false);
                    }
                }
                self.slot
            }
            CaptureMode::Recorder { ring, next, .. } => {
                self.slot = Some(ring[*next]);
                self.slot
            }
        }
    }

    /// Publish the saved slots whose copies are done (`completed` copies), then the event.
    fn poll(&mut self, completed: u64) {
        while self.unpublished.front().is_some_and(|&(_, seq)| seq <= completed) {
            slots::publish(self.unpublished.pop_front().unwrap().0);
        }
        if self.unpublished.is_empty() {
            if let Some(done) = self.event.take() {
                if EVENTS.try_send(done).is_err() {
                    log::warn!("capture event lost: {done:?}");
                }
            }
        }
    }

    /// The frame in `slot` is complete (its copies up to number `seq` queued): published once
    /// they are done.
    fn frame_saved(&mut self, frame_no: u32, seq: u64) {
        let follows = self.last_frame == Some(frame_no.wrapping_sub(1));
        if self.last_frame.is_some() && !follows {
            self.gaps += 1;
        }
        self.last_frame = Some(frame_no);
        self.saved += 1;
        SAVED.fetch_add(1, SeqCst);
        match &mut self.mode {
            CaptureMode::Off => {}
            CaptureMode::Capture { remaining } => {
                self.unpublished.push_back((self.slot.take().unwrap(), seq));
                *remaining -= 1;
                if *remaining == 0 {
                    self.finish(false, false);
                }
            }
            CaptureMode::Recorder { ring, frames, next, filled } => {
                frames[*next] = frame_no;
                *next = (*next + 1) % ring.len();
                *filled = (*filled + 1).min(ring.len());
                self.slot = None;
            }
        }
    }

    /// End the capture: `cancel` frees a recorder's slots, otherwise they are published oldest
    /// first (renumbered, with their FOLLOWS flags).
    fn end(&mut self, cancel: bool, out_of_slots: bool) {
        if let CaptureMode::Recorder { ring, frames, next, filled } = &self.mode {
            let n = ring.len();
            let start = if *filled == n { *next } else { 0 };
            let mut gaps = 0;
            for k in 0..n {
                let slot = ring[(start + k) % n];
                if cancel || k >= *filled {
                    slots::release(slot);
                    continue;
                }
                let follows = k > 0 && frames[(start + k) % n] == frames[(start + k - 1) % n].wrapping_add(1);
                gaps += (k > 0 && !follows) as u32;
                slots::patch_header(slot, if follows { slots::FLAG_FOLLOWS } else { 0 }, k as u32);
                slots::publish(slot);
            }
            self.saved = if cancel { 0 } else { *filled as u32 };
            self.gaps = gaps;
        }
        if self.active() {
            self.finish(out_of_slots, cancel);
        }
    }

    fn finish(&mut self, out_of_slots: bool, cancelled: bool) {
        if let (CaptureMode::Capture { .. }, Some(slot)) = (&self.mode, self.slot.take()) {
            slots::release(slot); // the frame in progress
        }
        let done = CaptureDone {
            capture: self.id,
            kind: self.kind,
            frames: self.saved,
            gaps: self.gaps,
            dropped: self.dropped,
            out_of_slots,
            cancelled,
        };
        self.event = Some(done); // sent by `poll` once the slots are published
        self.mode = CaptureMode::Off;
        self.slot = None;
        MODE.store(0, SeqCst);
    }
}

/// Results accumulated over the slices of one frame.
struct FrameState {
    complete: bool,
    /// The frame started and has not finished (still true at the next start: it was dropped).
    in_progress: bool,
    frames: u32,
    /// This frame's number (slice number / SLICES).
    frame_no: u32,
    /// This frame is encoded (not when only saving raw frames).
    encode: bool,

    encoder: RectEncoder,
    encode_us: u32,
    /// Rectangles of this frame already consumed (histogram, preview, slot).
    consumed: alloc::vec::Vec<bool>,
    /// Offset of each rectangle's output in a slot's processed area (pixels).
    rect_offsets: alloc::vec::Vec<usize>,

    capture: Capture,
    /// Slot of this frame, if saved.
    slot: Option<usize>,
    header: alloc::boxed::Box<SlotHeader>,
    copy_us: u32,
    copier: Copier,

    /// This frame's description for the edge detection on core 0 (`edge_task.rs`).
    jobs: edge_task::JobWriter,
    /// The cell pass (`Pipeline::Cells`).
    cells: Option<alloc::boxed::Box<cell_frame::CellState>>,
    /// The radial pass (`Pipeline::Radial`).
    radial: Option<alloc::boxed::Box<radial_frame::RadialState>>,

    want_preview: bool,
    preview: Preview,
}

impl FrameState {
    fn start(&mut self, frame_no: u32, ready_at: u32) {
        if self.in_progress && self.slot.is_some() {
            self.capture.dropped += 1; // the previous frame was dropped: its slot is reused
        }
        self.in_progress = true;
        self.complete = true;
        self.frame_no = frame_no;
        while let Ok(cmd) = COMMANDS.try_receive() {
            if let Command::MoveX { first, last, x } = cmd {
                for i in first as usize..=(last as usize).min(self.encoder.rects().len() - 1) {
                    let y = self.encoder.rects()[i].y;
                    if let Err(e) = self.encoder.set_position(i, x, y) {
                        log::warn!("{cmd:?}: {e}");
                    }
                }
                continue;
            }
            // Recorder slots are published (or freed) at once: their copies must be done.
            self.copier.drain();
            self.poll();
            self.capture.command(cmd);
        }
        self.poll();
        self.slot = self.capture.begin_frame();
        let kind = if self.slot.is_some() { self.capture.kind } else { 0 };
        self.encode = kind != KIND_RAW && self.cells.is_none() && self.radial.is_none();
        if let Some(c) = self.cells.as_mut() {
            c.start(frame_no);
        }
        if let Some(r) = self.radial.as_mut() {
            r.start(frame_no);
        }
        self.copy_us = 0;

        self.frames = self.frames.wrapping_add(1);
        if self.encode {
            let t = now_us();
            if self.encoder.start_frame() {
                REPLANS.fetch_add(1, SeqCst);
            }
            START_MAX.fetch_max(now_us().wrapping_sub(t), SeqCst);
        }
        if self.slot.is_some() {
            let h = &mut self.header;
            h.kind = kind;
            h.capture = self.capture.id;
            h.index = self.capture.saved;
            h.frame = frame_no;
            h.t_first_us = ready_at;
            h.params = self.encoder.params();
            let rects = self.encoder.rects();
            h.n_rects = rects.len() as u8;
            h.rects[..rects.len()].copy_from_slice(rects);
            h.raw_bytes = if kind & KIND_RAW != 0 { WIDTH * HEIGHT } else { 0 };
            let proc = if self.cells.is_some() {
                cell_frame::OUT_BYTES
            } else if self.radial.is_some() {
                radial_frame::OUT_BYTES
            } else {
                2 * self.encoder.pixels()
            };
            h.proc_bytes = if kind & KIND_PROCESSED != 0 { proc as u32 } else { 0 };
            h.proc_format = if self.radial.is_some() { 2 } else { self.cells.is_some() as u8 };
        }
        self.encode_us = 0;
        if self.encode {
            let encoder = &self.encoder;
            self.jobs.start(
                encoder.buffer(),
                encoder.rects(),
                |i| {
                    let out = encoder.output(i);
                    (out.as_ptr(), out.len())
                },
                encoder.params(),
            );
        }
        self.consumed.fill(false);
        self.want_preview = PREVIEW_STATE.load(SeqCst) == PREVIEW_WANTED;
        if self.want_preview {
            self.preview.gray.fill(OUTSIDE);
            self.preview.gradient.fill(OUTSIDE);
        }
    }

    /// Copies and publishing.
    fn poll(&mut self) {
        self.copier.poll();
        self.capture.poll(self.copier.completed);
    }

    /// The per-slice work: saving the raw slice, encoding, then whatever consumes the completed
    /// rectangles (the gray-stretch histogram, the preview, the slot), and preview sampling.
    fn process(&mut self, n: u32, k: usize, pixels: &[u8]) {
        if let Some(slot) = self.slot.filter(|_| self.header.kind & KIND_RAW != 0) {
            let t = now_us();
            let dst = unsafe { slots::ptr(slot).add(slots::raw_offset() + k * SLICE_BYTES) };
            if COPY_DMA {
                self.copier.submit(pixels.as_ptr(), dst, SLICE_BYTES, Some(n));
                self.copier.poll();
            } else {
                unsafe { ptr::copy_nonoverlapping(pixels.as_ptr(), dst, SLICE_BYTES) };
            }
            self.copy_us += now_us().wrapping_sub(t);
        }
        if let Some(c) = self.cells.as_mut() {
            c.slice(k, pixels);
        }
        if let Some(r) = self.radial.as_mut() {
            r.slice(k, pixels);
        }
        if self.encode {
            let t = now_us();
            self.encoder.push_rows(k * SLICE_ROWS, pixels);
            self.encode_us += now_us().wrapping_sub(t);

            let save = self.slot.filter(|_| self.header.kind & KIND_PROCESSED != 0);
            let mut completed = false;
            for i in 0..self.consumed.len() {
                if !self.consumed[i] && self.encoder.is_done(i) {
                    self.consumed[i] = true;
                    self.encoder.sample(i, HISTOGRAM_STEP);
                    self.jobs.rect_done(i);
                    completed = true;
                    if self.want_preview {
                        self.rect_preview(i);
                    }
                    if let Some(slot) = save {
                        let t = now_us();
                        let out = self.encoder.output(i);
                        let dst = unsafe { slots::ptr(slot).add(slots::proc_offset()).cast::<u16>().add(self.rect_offsets[i]) };
                        if COPY_DMA {
                            camera::cache_writeback(out.as_ptr().cast(), 2 * out.len());
                            self.copier.submit(out.as_ptr().cast(), dst.cast(), 2 * out.len(), None);
                        } else {
                            unsafe { ptr::copy_nonoverlapping(out.as_ptr(), dst, out.len()) };
                        }
                        self.copy_us += now_us().wrapping_sub(t);
                    }
                }
            }
            if completed {
                self.jobs.notify();
            }
        }

        if self.want_preview {
            let rows = k * SLICE_ROWS..(k + 1) * SLICE_ROWS;
            for r in (0..PREVIEW_ROWS).filter(|&r| rows.contains(&preview_y(r))) {
                let line = (preview_y(r) - rows.start) * ROW_BYTES;
                for c in 0..PREVIEW_COLS {
                    self.preview.raw[r * PREVIEW_COLS + c] = pixels[line + preview_x(c)].min(OUTSIDE - 1);
                }
            }
        }
    }

    /// Samples of rectangle `i` (just completed) at the preview points: gray level (0..15) and
    /// gradient magnitude (|dx| + |dy|, 0..62, companded).
    fn rect_preview(&mut self, i: usize) {
        let rect = self.encoder.rects()[i];
        let out = self.encoder.output(i);
        let rows = rect.y as usize..rect.y_end();
        for r in (0..PREVIEW_ROWS).filter(|&r| rows.contains(&preview_y(r))) {
            for c in 0..PREVIEW_COLS {
                if let Some(o) = rect.index_of(preview_x(c), preview_y(r)) {
                    let (dx, dy, level) = rects::decode(out[o]);
                    self.preview.gray[r * PREVIEW_COLS + c] = level;
                    self.preview.gradient[r * PREVIEW_COLS + c] = (dx.unsigned_abs() + dy.unsigned_abs()).min(62);
                }
            }
        }
    }

    /// The last slice is in (at `ready_at`).
    fn finish(&mut self, ready_at: u32) {
        self.in_progress = false;
        let mut meta = None;
        if let Some(r) = self.radial.as_mut() {
            let out = r.finish(ready_at);
            PROCESSED.fetch_add(1, SeqCst);
            ENCODE_US.fetch_add(out.busy_us, SeqCst);
            if let Some(slot) = self.slot.filter(|_| self.header.kind & KIND_PROCESSED != 0) {
                // Copied by DMA: the buffer is rewritten two frames later only.
                let t = now_us();
                let dst = unsafe { slots::ptr(slot).add(slots::proc_offset()) };
                if COPY_DMA {
                    camera::cache_writeback(out.bytes().as_ptr(), radial_frame::OUT_BYTES);
                    self.copier.submit(out.bytes().as_ptr(), dst, radial_frame::OUT_BYTES, None);
                } else {
                    unsafe { ptr::copy_nonoverlapping(out.bytes().as_ptr(), dst, radial_frame::OUT_BYTES) };
                }
                self.copy_us += now_us().wrapping_sub(t);
            }
        }
        if let Some(c) = self.cells.as_mut() {
            let out = c.finish(ready_at);
            PROCESSED.fetch_add(1, SeqCst);
            ENCODE_US.fetch_add(out.busy_us, SeqCst);
            if let Some(slot) = self.slot.filter(|_| self.header.kind & KIND_PROCESSED != 0) {
                // Copied by DMA: the buffer is rewritten two frames later only.
                let t = now_us();
                let dst = unsafe { slots::ptr(slot).add(slots::proc_offset()) };
                if COPY_DMA {
                    camera::cache_writeback(out.bytes().as_ptr(), cell_frame::OUT_BYTES);
                    self.copier.submit(out.bytes().as_ptr(), dst, cell_frame::OUT_BYTES, None);
                } else {
                    unsafe { ptr::copy_nonoverlapping(out.bytes().as_ptr(), dst, cell_frame::OUT_BYTES) };
                }
                self.copy_us += now_us().wrapping_sub(t);
            }
        }
        if self.encode {
            if !self.encoder.finish_frame() {
                return; // cannot happen when all slices were processed
            }
            PROCESSED.fetch_add(1, SeqCst);
            ENCODE_US.fetch_add(self.encode_us, SeqCst);
            let s = &self.encoder.stretch;
            STRETCH.store(s.lo as u32 | (s.hi as u32) << 16, SeqCst);
            meta = Some(edge_task::FrameMeta {
                frame: self.frame_no,
                t_last_slice_us: ready_at,
                encode_us: self.encode_us,
                copy_us: 0,
                gray_lo: s.lo as u16,
                gray_hi: s.hi as u16,
                slot: None,
            });
        }
        if let Some(slot) = self.slot.take() {
            let t = now_us();
            self.header.t_last_us = ready_at;
            // The segments come later from core 0 (`edge_task`), which then sets `edges_bytes`.
            self.header.edges_bytes = 0;
            if let Some(m) = meta.as_mut().filter(|_| self.header.kind & KIND_PROCESSED != 0) {
                m.slot = Some(slot);
            }
            let follows = self.capture.last_frame == Some(self.frame_no.wrapping_sub(1));
            self.header.flags = if follows { slots::FLAG_FOLLOWS } else { 0 };
            slots::write_header(slot, &self.header);
            let end = if COPY_DMA {
                slots::SLOT_HEADER
            } else if self.header.proc_bytes > 0 {
                slots::proc_offset() + self.header.proc_bytes as usize
            } else {
                slots::raw_offset() + self.header.raw_bytes as usize
            };
            slots::write_back(slot, 0, end);
            self.copier.poll();
            self.copy_us += now_us().wrapping_sub(t);
            COPY_US.fetch_add(self.copy_us, SeqCst);
            self.capture.frame_saved(self.frame_no, self.copier.submitted);
            self.capture.poll(self.copier.completed);
        }
        if let Some(mut m) = meta {
            m.copy_us = self.copy_us;
            self.jobs.finish(m);
        }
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

    frame.process(n, k, unsafe { core::slice::from_raw_parts(slice, SLICE_BYTES) });
    frame.poll();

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

/// Check the PIE rectangle encoder against its scalar reference on synthetic frames pushed in
/// 16-row slices: bin 1 and 2 rectangles at the window limits and overlapping, noise, extreme 0/255
/// patterns (saturated derivatives), non-trivial gains and parameters; each rectangle checked as
/// soon as it is reported complete; then a second frame with moved rectangles, checking that the
/// first frame's outputs stay intact meanwhile.
#[inline(never)]
fn check_rect_encoder() -> bool {
    const W: usize = 192;
    const H: usize = 96;
    let (Some(mut raw1), Some(mut raw2)) = (rects::InternalBuf::<u8>::zeroed(W * H), rects::InternalBuf::<u8>::zeroed(W * H)) else {
        log::error!("rectangle encoder check: out of memory");
        return false;
    };
    let mut seed = 0x2545_f491u32;
    let mut rnd = move || {
        seed ^= seed << 13;
        seed ^= seed >> 17;
        seed ^= seed << 5;
        seed
    };
    let set = [
        Rect::new(8, 2, 40, 20, 1),    // top left limit
        Rect::new(144, 74, 40, 20, 1), // bottom right limit
        Rect::new(48, 10, 64, 30, 1),
        Rect::new(64, 20, 32, 12, 1),  // inside the previous one
        Rect::new(16, 4, 16, 20, 2),   // bin 2 at the top left limit
        Rect::new(96, 40, 32, 22, 2),  // bin 2 at the bottom limit
        Rect::new(160, 2, 8, 92, 1),   // narrow and tall
    ];
    let moves = [(2, 96, 50), (4, 144, 40), (6, 8, 2)];
    let mut all_ok = true;
    for case in 0..3 {
        let mut fill = |raw: &mut [u8]| {
            for y in 0..H {
                for x in 0..W {
                    let (fx, fy) = (x as f32 - 96.0, y as f32 - 48.0);
                    let r = (fx * fx + fy * fy).sqrt();
                    raw[y * W + x] = match case {
                        0 => ((rnd() >> 29) as f32 + 40.0 + 120.0 * (r > 30.0 && r < 34.0) as u8 as f32
                            + 30.0 * ((x / 7 + y / 5) % 2) as f32) as u8, // noisy dark floor, a bright ring, a checkerboard
                        1 => if (rnd() >> 30) == 0 { 255 } else { 0 }, // extreme noise: saturates everything
                        _ => (rnd() >> 24) as u8,                     // full-range noise
                    };
                }
            }
        };
        fill(&mut raw1);
        fill(&mut raw2);
        let mut encoder = match RectEncoder::new(W, H, &set) {
            Ok(e) => e,
            Err(e) => {
                log::error!("rectangle encoder check: {e}");
                return false;
            }
        };
        encoder.set_gain([1.0, 0.5, 3.9][case]);
        (encoder.stretch.lo, encoder.stretch.hi) = [(300.0, 3000.0), (0.0, 256.0), (2000.0, 9000.0)][case];
        if case == 2 {
            encoder.companding = rects::Companding { knee: 4000, fine: 30, coarse: 10 };
        }
        let mut mismatches = 0;
        let mut saved: alloc::vec::Vec<alloc::vec::Vec<u16>> = alloc::vec::Vec::new();
        for frame in 0..2 {
            let raw = if frame == 0 { &raw1 } else { &raw2 };
            if frame == 1 {
                for &(i, x, y) in &moves {
                    if let Err(e) = encoder.set_position(i, x, y) {
                        log::error!("rectangle encoder check: {e}");
                        return false;
                    }
                }
            }
            encoder.update_params(); // the stretch moved after frame 0: the reference uses the same
            encoder.start_frame();
            let mut checked = [false; 7];
            for first in (0..H).step_by(16) {
                encoder.push_rows(first, &raw[first * W..(first + 16) * W]);
                for i in 0..set.len() {
                    if encoder.is_done(i) && !checked[i] {
                        checked[i] = true;
                        let r = encoder.rects()[i];
                        mismatches += encoder.check_against_reference(raw, &r, encoder.output(i));
                    }
                }
                if frame == 1 && first == 48 {
                    // Halfway through frame 1: frame 0's outputs and layout must be untouched.
                    for i in 0..set.len() {
                        let (r, out) = encoder.last(i).unwrap();
                        if *r != set[i] || out != &saved[i][..] {
                            log::error!("rectangle encoder check case {case}: frame 0's rectangle {i} changed during frame 1");
                            all_ok = false;
                        }
                    }
                }
            }
            if !checked.iter().all(|&c| c) {
                log::error!("rectangle encoder check case {case} frame {frame}: rectangles not completed: {checked:?}");
                all_ok = false;
            }
            if !encoder.finish_frame() {
                log::error!("rectangle encoder check case {case} frame {frame}: frame incomplete");
                all_ok = false;
            }
            if frame == 0 {
                saved = (0..set.len()).map(|i| encoder.last(i).map_or(alloc::vec::Vec::new(), |(_, o)| o.to_vec())).collect();
            }
        }
        if mismatches > 0 {
            log::error!("rectangle encoder check case {case}: {mismatches} pixels differ");
            all_ok = false;
        }
    }
    if all_ok {
        log::info!("rectangle encoder (PIE) matches its scalar reference (3 cases x 2 frames, {} rectangles, bins 1 and 2, moved)", set.len());
    }
    all_ok
}

/// Time the rectangle encoder on a whole frame pushed slice by slice from the slot buffers
/// (whatever they hold: the kernels' timing does not depend on the data), before streaming starts.
#[inline(never)]
fn benchmark_rect_encoder(encoder: &mut RectEncoder, label: &str) {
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
    let n = encoder.rects().len();
    let mut best = u32::MAX;
    for _ in 0..3 {
        // Force a re-plan: same positions, marked as moved.
        for i in 0..n {
            let r = encoder.rects()[i];
            let _ = encoder.set_position(i, r.x + 8 * r.bin as u16, r.y);
        }
        encoder.start_frame();
        for i in 0..n {
            let r = encoder.rects()[i];
            let _ = encoder.set_position(i, r.x - 8 * r.bin as u16, r.y);
        }
        let t = now_us();
        encoder.start_frame();
        let plan_us = now_us().wrapping_sub(t);
        let t = now_us();
        for k in 0..SLICES {
            let slot = slot_buf(k % SLOTS);
            camera::cache_invalidate(slot, SLICE_BYTES);
            let t = now_us();
            encoder.push_rows(k * SLICE_ROWS, unsafe { core::slice::from_raw_parts(slot, SLICE_BYTES) });
            per_slice[k] = now_us().wrapping_sub(t);
        }
        let us = now_us().wrapping_sub(t);
        let t = now_us();
        for i in 0..n {
            encoder.sample(i, HISTOGRAM_STEP);
        }
        let histogram_us = now_us().wrapping_sub(t);
        encoder.finish_frame();
        if us < best {
            best = us;
            let mhz = esp_hal::clock::cpu_clock().as_mhz();
            let cycles = us as f32 * mhz as f32 / encoder.pixels() as f32;
            log::info!(
                "{label}: {us} us per frame ({cycles:.1} cycles per output pixel at {mhz} MHz), re-plan {plan_us} us, \
                 histogram {histogram_us} us; per slice, us: {per_slice:?}"
            );
        }
    }
}

/// Edge detector cost on the encoder's outputs (the benchmark's noise frame: a worst case, every
/// pixel textured): the PIE masks alone, then the whole detector, cold and hot.
fn benchmark_edges(encoder: &RectEncoder, fe: &mut FrameEdges) {
    let mhz = esp_hal::clock::cpu_clock().as_mhz() as f32;
    let n = encoder.rects().len();
    let mut result = FrameResult::boxed();
    let mut masks_us = [0u32; 2];
    for u in &mut masks_us {
        let t = now_us();
        for i in 0..n {
            let r = encoder.rects()[i];
            let g = edges::RectGeom { x: r.x, y: r.y, w: r.w, h: r.h, bin: r.bin };
            let t = fe.params.threshold[r.bin as usize - 1];
            core::hint::black_box(fe.detector.masks(&g, encoder.output(i), t, true));
        }
        *u = now_us().wrapping_sub(t);
    }
    // Breakdown on one wide rectangle of zeros, cache hot, in cycles per pixel.
    {
        let cycles = || -> u32 {
            let c: u32;
            unsafe { core::arch::asm!("csrr {0}, mcycle", out(reg) c) };
            c
        };
        let (w, h) = (448usize, 16usize);
        let out = rects::InternalBuf::<u16>::zeroed(w * h).unwrap();
        let g = edges::RectGeom { x: 64, y: 64, w: w as u16, h: h as u16, bin: 1 };
        let layout = edges::MapLayout::new(w, h);
        let mut det = edges::EdgeDetector::new(w, h);
        let tables = edges::Tables::new(&encoder.params());
        let mut found = [edges::Edge::default(); edges::MAX_PER_RECT];
        let px = (w * h * 20) as f32;
        let t0 = cycles();
        for _ in 0..20 {
            det.detect(&g, 0, &out, &tables, &fe.params, u32::MAX, &mut found);
        }
        let detect = cycles().wrapping_sub(t0) as f32 / px;
        let t0 = cycles();
        for _ in 0..20 {
            core::hint::black_box(det.masks(&g, &out, 8, true));
        }
        let masks = cycles().wrapping_sub(t0) as f32 / px;
        let (map, mask) = det.buffers();
        let mut st = [0f32; 2];
        for (k, s) in st.iter_mut().enumerate() {
            let t0 = cycles();
            for _ in 0..20 {
                edges::pie_stage(k as u8 + 1, &out, &layout, 8, map, mask);
            }
            *s = cycles().wrapping_sub(t0) as f32 / px;
        }
        log::info!(
            "edge detector, 448x16 zeros, cache hot, cycles/px: detect {detect:.2}, masks {masks:.2}, candidate kernel {:.2}, \
             thinning kernel {:.2}",
            st[0],
            st[1]
        );
        // Arithmetic throughput on this core (1000 dependent steps each).
        {
            let n = core::hint::black_box(1000u32);
            let mut f = core::hint::black_box(1.0001f32);
            let t0 = cycles();
            for _ in 0..n {
                f = f * 1.0001 + 0.5;
            }
            let fc = cycles().wrapping_sub(t0);
            let mut x = core::hint::black_box(3i32);
            let t0 = cycles();
            for _ in 0..n {
                x = x.wrapping_mul(7).wrapping_add(1);
            }
            let ic = cycles().wrapping_sub(t0);
            let mut y = core::hint::black_box(3i64);
            let t0 = cycles();
            for _ in 0..n {
                y = y.wrapping_add((x as i64).wrapping_mul(x as i64));
            }
            let lc = cycles().wrapping_sub(t0);
            let mstatus: u32;
            unsafe { core::arch::asm!("csrr {0}, mstatus", out(reg) mstatus) };
            log::info!(
                "camera core: 1000 x (f32 mul+add) {fc} cycles, (i32 mul+add) {ic}, (i64 mul+add) {lc}; mstatus 0x{mstatus:08x} \
                 (FS {}) [{} {} {}]",
                (mstatus >> 13) & 3,
                core::hint::black_box(f),
                core::hint::black_box(x),
                core::hint::black_box(y)
            );
        }
        // Per edgel: stripes (long vertical chains), then scattered edgels (tiny chains).
        let mut out = out;
        let mut det = edges::EdgeDetector::new(w, h); // (`buffers` took the other one's mask)
        for pattern in 0..2 {
            let mut seed = 0x9876_5431u32;
            for j in 0..h {
                for i in 0..w {
                    seed ^= seed << 13;
                    seed ^= seed >> 17;
                    seed ^= seed << 5;
                    let hit = if pattern == 0 { i % 8 == 4 } else { seed % 23 == 0 };
                    let q: u16 = if hit { 20 } else if pattern == 0 && i % 8 != 0 { 2 } else { 0 };
                    out[j * w + i] = ((q * 4) & 0xFC) | (((seed >> 8) as u16 & 1) << 9);
                }
            }
            let instret = || -> u32 {
                let c: u32;
                unsafe { core::arch::asm!("csrr {0}, minstret", out(reg) c) };
                c
            };
            for c in &edges::PROFILE {
                c.store(0, SeqCst);
            }
            let (t0, i0) = (cycles(), instret());
            let mut st = edges::RectStats::default();
            for _ in 0..20 {
                st = det.detect(&g, 0, &out, &tables, &fe.params, u32::MAX, &mut found);
            }
            let c = cycles().wrapping_sub(t0) as f32 / 20.0;
            let ins = instret().wrapping_sub(i0) as f32 / 20.0;
            log::info!("  pattern {pattern}: {c:.0} cycles, {ins:.0} instructions per detect ({:.0} per edgel)", ins / st.edgels.max(1) as f32);
            let pr: [u32; 6] = core::array::from_fn(|k| edges::PROFILE[k].load(SeqCst) / 20);
            if edges::PROFILE_PHASES {
                log::info!(
                    "  pattern {pattern}: cycles / instructions per detect: masks {} / {}, chains {} / {}, segments {} / {}",
                    pr[0], pr[3], pr[1], pr[4], pr[2], pr[5]
                );
            }

            log::info!(
                "edge detector, pattern {pattern}: {} edgels, {} chains, {} found: {:.0} cycles per edgel after the masks",
                st.edgels,
                st.chains,
                st.found,
                (c - masks * (w * h) as f32) / st.edgels.max(1) as f32
            );
        }
    }
    let budget = fe.budget;
    for limit in [budget, u32::MAX] {
        fe.budget = limit;
        let mut us = [0u32; 2];
        for u in &mut us {
            result.clear(n);
            fe.start(&encoder.params());
            for c in &edges::PROFILE {
                c.store(0, SeqCst);
            }
            let mcycle = || -> u32 {
                let c: u32;
                unsafe { core::arch::asm!("csrr {0}, mcycle", out(reg) c) };
                c
            };
            let t = now_us();
            let c0 = mcycle();
            for i in 0..n {
                fe.rect(i, &encoder.rects()[i], encoder.output(i), &mut result);
            }
            let all = mcycle().wrapping_sub(c0);
            *u = now_us().wrapping_sub(t);
            let pr: [u32; 6] = core::array::from_fn(|k| edges::PROFILE[k].load(SeqCst));
            if edges::PROFILE_PHASES {
                log::info!(
                    "  frame: {all} cycles; masks {} / {}, chains {} / {}, segments {} / {} (cycles / instructions)",
                    pr[0], pr[3], pr[1], pr[4], pr[2], pr[5]
                );
            } else {
                log::info!("  frame: {all} cycles");
            }
        }
        let px = encoder.pixels() as f32;
        log::info!(
            "edge detector on the benchmark frame (budget {limit}): masks {} / {} us ({:.2} cycles/px), whole {} / {} us \
             (cold / hot), {} edgels ({:.0} cycles each after the masks), {} segments",
            masks_us[0],
            masks_us[1],
            masks_us[1] as f32 * mhz / px,
            us[0],
            us[1],
            result.edgels,
            (us[1] as f32 - masks_us[1] as f32) * mhz / result.edgels.max(1) as f32,
            result.n_edges
        );
    }
    fe.budget = budget;
}

/// DMA (channel 1) and CPU copies of the slice ring (`SLOTS` slices, internal RAM) into PSRAM
/// slot 0, timed; the DMA copy checked byte for byte. Needs the controller set up (`csi_init`).
fn benchmark_m2m() -> bool {
    let bytes = SLOTS * SLICE_BYTES;
    let dst = unsafe { slots::ptr(0).add(slots::raw_offset()) };
    let src = slot_buf(0);
    // Fresh data in the ring, in memory; no stale lines of the destination.
    let mut seed = 0x9e37_79b9u32;
    for i in 0..bytes {
        seed ^= seed << 13;
        seed ^= seed >> 17;
        seed ^= seed << 5;
        unsafe { *src.add(i) = (seed >> 24) as u8 };
    }
    camera::cache_writeback_invalidate(src, bytes);
    unsafe { ptr::write_bytes(dst, 0, bytes) };
    camera::cache_writeback_l1_l2(dst, bytes);
    camera::cache_invalidate_l1_l2(dst, bytes);

    let mut copier = Copier::new();
    let t = now_us();
    for k in 0..SLOTS {
        copier.submit(slot_buf(k), unsafe { dst.add(k * SLICE_BYTES) }, SLICE_BYTES, None);
    }
    copier.drain();
    let dma_us = now_us().wrapping_sub(t).max(1);
    camera::cache_invalidate_l1_l2(dst, bytes);
    let mismatches = (0..bytes).filter(|&i| unsafe { *dst.add(i) != *src.add(i) }).count();
    let status = camera::m2m_take_status();

    camera::cache_invalidate_l1_l2(dst, bytes);
    let t = now_us();
    unsafe { ptr::copy_nonoverlapping(src, dst, bytes) };
    camera::cache_writeback_l1_l2(dst, bytes);
    let cpu_us = now_us().wrapping_sub(t).max(1);
    log::info!(
        "copy of {bytes} B internal -> PSRAM: DMA {dma_us} us ({} MB/s), {mismatches} bytes differ, status 0x{status:x}; \
         CPU {cpu_us} us ({} MB/s)",
        bytes as u32 / dma_us,
        bytes as u32 / cpu_us
    );
    mismatches == 0
}

/// A 64 x 24 map of a rectangle set: the bin of the rectangle covering each preview point ('+'
/// where two overlap), blank outside.
fn print_rect_map(rects: &[Rect]) {
    let mut out = String::with_capacity((PREVIEW_COLS + 1) * PREVIEW_ROWS + 1);
    out.push('\n');
    for r in 0..PREVIEW_ROWS {
        for c in 0..PREVIEW_COLS {
            let mut hits = rects.iter().filter(|q| q.index_of(preview_x(c), preview_y(r)).is_some());
            out.push(match (hits.next(), hits.next()) {
                (None, _) => ' ',
                (Some(q), None) => (b'0' + q.bin) as char,
                _ => '+',
            });
        }
        out.push('\n');
    }
    log::info!("rectangles (bin of each preview point):{out}");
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

/// Wait until `READY` differs from `seen`, for at most `us`: false on timeout.
async fn wait_ready(seen: u32, us: u64) -> bool {
    let changed = poll_fn(|cx| {
        SLICE_WAKER.register(cx.waker());
        if READY.load(SeqCst) != seen { Poll::Ready(()) } else { Poll::Pending }
    });
    WAKES.fetch_add(1, SeqCst);
    matches!(select(changed, Timer::after(EDuration::from_micros(us))).await, Either::First(()))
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
    psram_base: *mut u8,
    psram_size: usize,
}

unsafe impl Send for CameraHw {}

/// The camera core: set-up, self-test and benchmark, then the slice loop (never returns unless
/// the set-up fails or `SWEEP` is on).
/// The binned-rects set-up: encoder self-test and benchmarks, the rectangle set, the edge detector
/// for core 0.
fn rect_pipeline_setup() -> Result<RectEncoder, String> {
    check_rect_encoder();
    if let Some([bin1, bin2, hpass, encode]) = rects::kernel_cycles(200, now_us, esp_hal::clock::cpu_clock().as_mhz()) {
        log::info!("kernels, cache hot, cycles per 8 output lanes: bin 1 {bin1:.1}, bin 2 {bin2:.1}, horizontal {hpass:.1}, encode {encode:.1}");
    }
    let free = esp_alloc::HEAP.free();
    {
        // The other bin choice, for comparison (built and dropped first: both do not fit).
        let (bin2, lf_bin) = (if BIN2_BELOW_DEG.is_some() { None } else { Some(70.0) }, 3 - LF_BIN);
        let rects = rect_set(ROBOT, bin2, lf_bin)?;
        let mut encoder = RectEncoder::new(WIDTH as usize, HEIGHT as usize, &rects)?;
        let label = alloc::format!("{ROBOT:?} {} rectangles, {} px (bin 2 below {bin2:?} deg, line follower bin {lf_bin})", rects.len(), encoder.pixels());
        benchmark_rect_encoder(&mut encoder, &label);
    }
    let t = Instant::now();
    let rect_list = rect_set(ROBOT, BIN2_BELOW_DEG, LF_BIN)?;
    let set_up_ms = t.elapsed().as_millis();
    let mut encoder = RectEncoder::new(WIDTH as usize, HEIGHT as usize, &rect_list)?;
    let cases = results::check_edges()?;
    log::info!("edge detector: PIE kernels match the scalar reference ({cases} cases)");
    let mut frame_edges = FrameEdges::new(&rect_list, edges::EdgeParams::default(), EDGE_BUDGET);
    benchmark_edges(&encoder, &mut frame_edges);
    if rect_list.len() > edge_task::JOB_RECTS {
        log::warn!("edge detection runs on the first {} of {} rectangles only", edge_task::JOB_RECTS, rect_list.len());
    }
    edge_task::set_detector(alloc::boxed::Box::new(frame_edges));
    let bin2_px: usize = rect_list.iter().filter(|r| r.bin == 2).map(Rect::pixels).sum();
    log::info!(
        "{ROBOT:?}: {} rectangles ({} at bin 2), {} px ({bin2_px} at bin 2), set generated in {set_up_ms} ms; \
         encoder {} B of heap (free before {free} B, now {} B)",
        rect_list.len(),
        rect_list.iter().filter(|r| r.bin == 2).count(),
        encoder.pixels(),
        encoder.memory(),
        esp_alloc::HEAP.free(),
    );
    print_rect_map(&rect_list);
    let label = alloc::format!("{ROBOT:?} {} rectangles, {} px (bin 2 below {BIN2_BELOW_DEG:?} deg, line follower bin {LF_BIN})", rect_list.len(), encoder.pixels());
    benchmark_rect_encoder(&mut encoder, &label);
    Ok(encoder)
}

#[embassy_executor::task]
async fn camera_task(hw: CameraHw, spawner: Spawner) {
    if let Err(e) = camera_main(hw, spawner).await {
        log::error!("camera failed: {e}\n{}", esp_alloc::HEAP.stats());
    }
}

async fn camera_main(hw: CameraHw, spawner: Spawner) -> Result<(), String> {
    // ---- Rectangle encoder, self-test, benchmarks (Pipeline::Rects) or the cell pass ------------
    let mut radial = None;
    let (encoder, cells) = if PIPELINE == Pipeline::Radial {
        let encoder = RectEncoder::new(WIDTH as usize, HEIGHT as usize, &[Rect { x: 64, y: 16, w: 8, h: 8, bin: 1 }])?;
        let free = esp_alloc::HEAP.free();
        radial = Some(radial_frame::RadialState::new());
        log::info!(
            "radial pipeline: {} rays, {} samples, LUT {} entries, output {} B x 2, {} B of heap (free before {free} B, \
             now {} B)",
            radial::N,
            radial::TOTAL,
            radial::LUT_LEN,
            radial_frame::OUT_BYTES,
            radial_frame::RadialState::memory(),
            esp_alloc::HEAP.free()
        );
        (encoder, None)
    } else if PIPELINE == Pipeline::Cells {
        // The frame state needs an encoder: one dummy rectangle, never run.
        let encoder = RectEncoder::new(WIDTH as usize, HEIGHT as usize, &[Rect { x: 64, y: 16, w: 8, h: 8, bin: 1 }])?;
        let free = esp_alloc::HEAP.free();
        let cells = cell_frame::CellState::new();
        log::info!(
            "cell pipeline: {}x{} cells over the whole {WIDTH}x{HEIGHT} window, output {} B x 2, {} B of heap \
             (free before {free} B, now {} B)",
            cell_frame::BW - 1,
            cell_frame::BH - 1,
            cell_frame::OUT_BYTES,
            cell_frame::CellState::memory(),
            esp_alloc::HEAP.free()
        );
        (encoder, Some(cells))
    } else {
        (rect_pipeline_setup()?, None)
    };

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

    // ---- Slot pool ----------------------------------------------------------------------------
    let proc_bytes = if cells.is_some() {
        cell_frame::OUT_BYTES
    } else if radial.is_some() {
        radial_frame::OUT_BYTES
    } else {
        2 * encoder.pixels()
    };
    let n_slots = slots::init(hw.psram_base, hw.psram_size, (WIDTH * HEIGHT) as usize, proc_bytes);
    log::info!(
        "slot pool: {n_slots} slots of {} KB (header {} B, raw {} B, processed {proc_bytes} B) in {} MB of PSRAM",
        slots::slot_bytes() / 1024,
        core::mem::size_of::<SlotHeader>(),
        WIDTH * HEIGHT,
        hw.psram_size >> 20
    );
    let mut header = alloc::boxed::Box::new(SlotHeader::empty());
    (header.width, header.height, header.x_shift, header.y_shift) = (WIDTH as u16, HEIGHT as u16, X_SHIFT, Y_SHIFT);
    (header.hts, header.vts, header.exposure_lines, header.sensor_gain) = (HTS, VTS, exposure, GAIN);
    (header.raw_offset, header.proc_offset) = (slots::raw_offset() as u32, slots::proc_offset() as u32);
    header.edges_offset = slots::edges_offset() as u32;
    let mut rect_offsets = alloc::vec::Vec::new();
    let mut offset = 0;
    for r in encoder.rects() {
        rect_offsets.push(offset);
        offset += r.pixels();
    }

    // Boxed: the task gets a pointer (moving the state itself would take ~10 KB of stack, twice).
    let frame = alloc::boxed::Box::new(FrameState {
        complete: false,
        in_progress: false,
        frames: 0,
        frame_no: 0,
        encode: true,
        consumed: alloc::vec![false; encoder.rects().len()],
        rect_offsets,
        encoder,
        encode_us: 0,
        capture: Capture::new(),
        slot: None,
        header,
        copy_us: 0,
        copier: Copier::new(),
        jobs: edge_task::JobWriter::new(),
        cells,
        radial,
        want_preview: false,
        preview: Preview::new(),
    });
    if !benchmark_m2m() {
        return Err("DMA copies to PSRAM are wrong".into());
    }
    camera::csi_start();
    sensor.stream(true)?;
    STREAMING.store(true, SeqCst);
    // The steady state runs as a task of its own, with the frame state boxed: the set-up's
    // future then does not hold the frame state (11.9 KB -> 0.5 KB of static task storage).
    spawner.spawn(slice_task(frame, sensor).map_err(|e| alloc::format!("slice task: {e:?}"))?);
    Ok(())
}

#[embassy_executor::task]
async fn slice_task(frame: alloc::boxed::Box<FrameState>, mut sensor: Sensor<'static>) {
    slice_loop(frame, &mut sensor).await
}

/// The camera core's steady state: wait for slices, process them, apply the overload policy and
/// the stall watchdog.
async fn slice_loop(mut frame: alloc::boxed::Box<FrameState>, sensor: &mut Sensor<'_>) -> ! {
    // Next slice to process (number as in READY, wrapping); starts at the first frame boundary.
    let mut next: Option<u32> = None;
    // Last time READY was seen to move (the stall watchdog).
    let (mut last_ready, mut last_ready_at) = (READY.load(SeqCst), timer_now());
    // Overload policy: a frame was torn, so the next one is skipped whole.
    let mut rest = false;
    loop {
        if STOP_RECEIVER.swap(false, SeqCst) {
            log::warn!("TEST: stopping the receiver (the watchdog must restart it)");
            camera::csi_stop();
        }
        let ready = READY.load(SeqCst);
        let ahead = next.map_or(0, |n| ready.wrapping_sub(n) as i32);
        if ready != last_ready {
            (last_ready, last_ready_at) = (ready, timer_now());
        }
        if ready == 0 || ahead <= 0 {
            let copying = !frame.copier.idle() || !frame.capture.unpublished.is_empty() || frame.capture.event.is_some();
            let left = (last_ready_at + STALL_US).saturating_sub(timer_now());
            if !wait_ready(ready, if copying { left.min(COPY_POLL_US) } else { left.max(1) }).await {
                frame.poll();
                if timer_now() < last_ready_at + STALL_US {
                    continue;
                }
                // Nothing for STALL_US: restart, and resume at the first slice after the restart.
                if next.is_some_and(|n| n % S != 0) {
                    INCOMPLETE.fetch_add(1, SeqCst);
                }
                next = Some(restart_receiver(sensor).await);
                frame.copier.reset();
                (last_ready, last_ready_at) = (READY.load(SeqCst), timer_now());
                continue;
            }
            if next.is_none() {
                next = Some(READY.load(SeqCst).next_multiple_of(S));
            }
            continue;
        }
        let n = next.unwrap();
        let k = (n % S) as usize;
        let ready_at = READY_AT[n as usize % READY_SLOTS].load(SeqCst);
        if k == 0 {
            START_LAG_MAX.fetch_max(ahead as u32, SeqCst);
            if ahead as usize >= SKIP_LAG || core::mem::take(&mut rest) {
                // Behind already: skip this frame whole, to catch up.
                POLICY_SKIPS.fetch_add(1, SeqCst);
                next = Some(n.wrapping_add(S));
                continue;
            }
            frame.start(n / S, ready_at);
        }
        LAG_MAX.fetch_max(ahead as u32, SeqCst);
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
            // Drop the rest of this frame and resynchronise on the first slice of the next one,
            // which is skipped too, to catch up.
            INCOMPLETE.fetch_add(1, SeqCst);
            rest = true;
            next = Some(n.wrapping_sub(k as u32).wrapping_add(S));
            continue;
        }
        if k == SLICES - 1 {
            frame.finish(ready_at);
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
async fn main(spawner: Spawner) {
    console::init_logger(log::LevelFilter::Info);
    let p = esp_hal::init(esp_hal::Config::default().with_cpu_clock(clock_config_360()));
    // The console keeps printing through the ROM; esp-hal only reprograms UART0 (and its pin).
    match esp_hal::uart::UartTx::new(p.UART0, esp_hal::uart::Config::default().with_baudrate(CONSOLE_BAUD)) {
        Ok(tx) => core::mem::forget(tx.with_tx(p.GPIO37)),
        Err(e) => log::error!("console at {CONSOLE_BAUD} baud: {e:?}"),
    }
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

    // ---- PSRAM (rev v1.3: needs MPLL 400 MHz and the 200 MHz timing) ---------------------------
    let psram = Psram::new(p.PSRAM, PsramConfig { timing: PsramTimingParams::MHZ_200, ..Default::default() });
    let (psram_base, psram_size) = psram.raw_parts();
    log::info!("PSRAM: {} MB at {psram_base:p}", psram_size >> 20);
    core::mem::forget(psram);

    let timg0 = TimerGroup::new(p.TIMG0);
    esp_rtos::start(timg0.timer0, p.FROM_CPU_INTR0);

    // ---- The camera core ------------------------------------------------------------------------
    let hw = CameraHw { i2c: p.I2C0, sda: p.GPIO7, scl: p.GPIO8, psram_base, psram_size };
    let stack = unsafe { &mut *(&raw mut CAMERA_CORE_STACK) };
    esp_rtos::start_second_core(p.CPU_CTRL, p.FROM_CPU_INTR1, stack, move || {
        enable_pie();
        static EXECUTOR: StaticCell<Executor> = StaticCell::new();
        EXECUTOR.init(Executor::new()).run(|spawner| {
            spawner.spawn(camera_task(hw, spawner).expect("camera task"));
        });
    });

    while !STREAMING.load(SeqCst) {
        Timer::after(EDuration::from_millis(10)).await;
    }
    // Edge detection and the robot step after each frame (one loop): above the report and the
    // tests (thread mode).
    enable_pie();
    static EDGE_EXECUTOR: StaticCell<InterruptExecutor<3>> = StaticCell::new();
    let edges = EDGE_EXECUTOR.init(InterruptExecutor::new(p.FROM_CPU_INTR3)).start(esp_hal::interrupt::Priority::Priority1);
    if PIPELINE == Pipeline::Radial {
        edges.spawn(radial_frame::radial_task().expect("radial task"));
    } else if PIPELINE == Pipeline::Cells {
        edges.spawn(cell_frame::cells_task().expect("cells task"));
    } else {
        edges.spawn(edge_task::edge_task().expect("edge task"));
    }
    if let Some(at) = CAPTURE_TEST {
        spawner.spawn(capture_test(at).expect("capture test"));
    }
    if let Some(at) = DUMP_TEST {
        spawner.spawn(dump_test(at).expect("dump test"));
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
        let (start_max, replans) = (START_MAX.swap(0, SeqCst), REPLANS.swap(0, SeqCst));
        let (policy_skips, start_lag_max) = (POLICY_SKIPS.swap(0, SeqCst), START_LAG_MAX.swap(0, SeqCst));
        let (saved, copy_us) = (SAVED.swap(0, SeqCst), COPY_US.swap(0, SeqCst));
        let copy_late = COPY_LATE.load(SeqCst);
        let published = edge_task::PUBLISHED.swap(0, SeqCst);
        let edge_us = edge_task::EDGE_US.swap(0, SeqCst) / published.max(1);
        let edge_load = edge_task::BUSY_US.swap(0, SeqCst) as f32 / elapsed_us * 100.0;
        let abandoned = edge_task::ABANDONED.swap(0, SeqCst);
        // Detector phases on core 0 (cycles and instructions per published frame).
        let phases: [u32; 6] = core::array::from_fn(|k| edges::PROFILE[k].swap(0, SeqCst) / published.max(1));
        let got = robot::STEPS.swap(0, SeqCst);
        let lat_avg = robot::LAT_SUM.swap(0, SeqCst) / got.max(1);
        let (lat_max, step_max) = (robot::LAT_MAX.swap(0, SeqCst), robot::STEP_MAX.swap(0, SeqCst));
        let (lag_min, lag_max_moves) = (robot::MOVE_LAG_MIN.swap(u32::MAX, SeqCst), robot::MOVE_LAG_MAX.swap(0, SeqCst));
        let frame_us = 1e6 / fps.max(1.0);
        log::info!(
            "  robot steps on core 0: {got}, last slice -> step avg {lat_avg} max {lat_max} us, \
             step max {step_max} us | edgels {} segments {} (max {}, dropped {}) per frame, {} truncated \
             | budget per frame {frame_us:.0} us: camera core encode {encode_us}, idle {:.0}% | core 0 edges {edge_us} \
             us per frame, load {edge_load:.0}%, {abandoned} frames abandoned{}{}",
            robot::EDGELS_SUM.swap(0, SeqCst) / got.max(1),
            robot::SEGMENTS_SUM.swap(0, SeqCst) / got.max(1),
            robot::SEGMENTS_MAX.swap(0, SeqCst),
            robot::SEGMENTS_DROPPED.swap(0, SeqCst),
            robot::TRUNCATED.swap(0, SeqCst),
            100.0 - busy,
            if edges::PROFILE_PHASES {
                alloc::format!(
                    ", kcycles / kinstructions: masks {} / {}, chains {} / {}, segments {} / {}",
                    phases[0] / 1000, phases[3] / 1000, phases[1] / 1000, phases[4] / 1000, phases[2] / 1000, phases[5] / 1000
                )
            } else {
                String::new()
            },
            if lag_min != u32::MAX { alloc::format!(" | moves applied after {lag_min}..{lag_max_moves} frames") } else { String::new() }
        );
        if PIPELINE == Pipeline::Radial {
            use radial_frame as rf;
            let n = rf::PUBLISHED.swap(0, SeqCst);
            let per = |a: &AtomicU32| a.swap(0, SeqCst) / n.max(1);
            let perp = |a: &AtomicU32| a.swap(0, SeqCst) / processed.max(1);
            let fits = rf::FITS.swap(0, SeqCst);
            log::info!(
                "  radial: camera core {} us/frame (max {}, slice max {}; kcycles scatter {}, normalise {}, runs {}), \
                 {} resets | core 0: {n} frames ({} abandoned), {} us/frame (levels {}, fit+spans {} (max {}), robot {}; \
                 max {}) | peak {}, runs {}, floor ends {}, dohyo found {fits}/{n} (RANSAC {}), inliers {}, spans {}",
                perp(&rf::PASS_US),
                rf::PASS_US_MAX.swap(0, SeqCst),
                rf::SLICE_US_MAX.swap(0, SeqCst),
                perp(&rf::PHASES[0]) / 1000,
                perp(&rf::PHASES[1]) / 1000,
                perp(&rf::PHASES[2]) / 1000,
                rf::RESETS.swap(0, SeqCst),
                rf::ABANDONED.swap(0, SeqCst),
                (rf::CORE0_US[0].load(SeqCst) + rf::CORE0_US[1].load(SeqCst) + rf::CORE0_US[2].load(SeqCst)) / n.max(1),
                per(&rf::CORE0_US[0]),
                per(&rf::CORE0_US[1]),
                rf::FIT_US_MAX.swap(0, SeqCst),
                per(&rf::CORE0_US[2]),
                rf::CORE0_US_MAX.swap(0, SeqCst),
                rf::PEAK.load(SeqCst),
                per(&rf::RUNS),
                per(&rf::FLOOR_ENDS),
                rf::RANSACS.swap(0, SeqCst),
                rf::INLIERS.swap(0, SeqCst) / fits.max(1),
                per(&rf::SPANS),
            );
        }
        if PIPELINE == Pipeline::Cells {
            use cell_frame as cf;
            let n = cf::PUBLISHED.swap(0, SeqCst);
            let per = |a: &AtomicU32| a.swap(0, SeqCst) / n.max(1);
            let kinds: [u32; 4] = core::array::from_fn(|k| per(&cf::KINDS[k]));
            log::info!(
                "  cells: {n} frames to core 0 ({} abandoned) | per frame: edgels {} (not-black {}, white-line {}, \
                 white-half {}), candidates {}, centroid passed {}, blocks all black {} / none black {} of {} \
                 | camera core {} us/frame (max {}; kcycles blocks {}, prefilter {}, candidates {}), thresholds max {} us \
                 | core 0 {} us/frame",
                cf::ABANDONED.swap(0, SeqCst),
                kinds[1] + kinds[2] + kinds[3],
                kinds[1],
                kinds[2],
                kinds[3],
                per(&cf::PREFILTER),
                per(&cf::CENTROID),
                per(&cf::FULL_BLACK),
                per(&cf::NO_BLACK),
                cf::BW * cf::BH,
                cf::PASS_US.swap(0, SeqCst) / processed.max(1),
                cf::PASS_US_MAX.swap(0, SeqCst),
                cf::PHASES[0].swap(0, SeqCst) / processed.max(1) / 1000,
                cf::PHASES[1].swap(0, SeqCst) / processed.max(1) / 1000,
                cf::PHASES[2].swap(0, SeqCst) / processed.max(1) / 1000,
                cf::THRESH_US.swap(0, SeqCst),
                per(&cf::CORE0_US),
            );
        }
        let mode = match MODE.load(SeqCst) {
            0 => "process",
            2 => "capture raw",
            3 => "capture processed",
            4 => "capture both",
            0x12 => "recorder raw",
            0x13 => "recorder processed",
            0x14 => "recorder both",
            _ => "?",
        };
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
            "{fps:6.1} fps | {mode}: processed {processed}, saved {saved} ({} us/frame copying, {copy_late} late), \
             dropped {incomplete} ({total_incomplete}), skipped at start {policy_skips} (start lag max {start_lag_max}), \
             free slots {} | \
             slices skipped {skipped} ({total_skipped}), torn {torn} ({total_torn}), lag max {lag_max} | \
             latency us: wake max {wake_max}, slice avg {latency_avg} max {latency_max}, \
             frame avg {frame_latency_avg} max {frame_latency_max} | \
             load {busy:.1}% ({busy_per_slice} us/slice, max {busy_max}), waits {wakes} | rects {encode_us} us/frame, \
             start max {start_max} us ({replans} re-plans), \
             gray {gray_lo}..{gray_hi} | CSI errors {csi_errors} (0x{csi_flags:x}), DMA errors {dma_errors} \
             (0x{dma_flags:x}), late {dma_multi}, restarts {}",
            copy_us / saved.max(1),
            slots::free_count(),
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
        if EDGE_PRINT_EVERY_REPORTS > 0 && reports % EDGE_PRINT_EVERY_REPORTS == 5 {
            if robot::EDGE_SNAPSHOT.load(SeqCst).is_null() {
                robot::EDGE_SNAPSHOT.store(alloc::boxed::Box::into_raw(FrameResult::boxed()), SeqCst);
            }
            let _ = robot::EDGE_PRINT.compare_exchange(PREVIEW_IDLE, PREVIEW_WANTED, SeqCst, SeqCst);
        }
        if robot::EDGE_PRINT.load(SeqCst) == PREVIEW_READY {
            // READY: this task owns the snapshot until it sets IDLE.
            print_edges(unsafe { &*robot::EDGE_SNAPSHOT.load(SeqCst) });
            robot::EDGE_PRINT.store(PREVIEW_IDLE, SeqCst);
        }
        if PREVIEW_STATE.load(SeqCst) == PREVIEW_READY {
            // READY: this core owns PREVIEW until it sets IDLE.
            let p = unsafe { &*PREVIEW.0.get() };
            print_preview("image", &p.raw, 255);
            print_preview("rects gray", &p.gray, 15);
            print_preview("rects gradient", &p.gradient, 40);
            PREVIEW_STATE.store(PREVIEW_IDLE, SeqCst);
        }
    }
}

// ---------------------------------------------------------------------------------------------
// Capture test (core 0).
// ---------------------------------------------------------------------------------------------

/// Send `cmd` and wait for the end of the capture (a recorder: frozen after `freeze_after`).
async fn run_capture(cmd: Command, freeze_after: Option<EDuration>) -> CaptureDone {
    COMMANDS.send(cmd).await;
    if let Some(d) = freeze_after {
        Timer::after(d).await;
        COMMANDS.send(Command::Freeze).await;
    }
    EVENTS.receive().await
}

/// A saved frame, as found by `capture_slots` (headers are 2.6 KB: read them again when needed).
#[derive(Clone, Copy)]
struct Found {
    slot: usize,
    index: u32,
    frame: u32,
    flags: u8,
    kind: u8,
    version: u16,
    t_first_us: u32,
}

/// The FULL slots of capture `id`, in capture order, after checking their headers. Logs what is
/// wrong; returns the slots and whether all was well.
async fn capture_slots(done: &CaptureDone, expected: u32) -> (alloc::vec::Vec<Found>, bool) {
    let mut found: alloc::vec::Vec<Found> = alloc::vec::Vec::new();
    for i in 0..slots::count() {
        if slots::state(i) != slots::FULL {
            continue;
        }
        if i % (PSRAM_BURST / slots::SLOT_HEADER) == 0 {
            Timer::after(PSRAM_PAUSE).await;
        }
        let h = slots::read_header(i);
        if h.magic == slots::MAGIC && h.capture == done.capture {
            found.push(Found { slot: i, index: h.index, frame: h.frame, flags: h.flags, kind: h.kind, version: h.version, t_first_us: h.t_first_us });
        }
    }
    found.sort_by_key(|f| f.index);
    let mut ok = done.frames == expected && found.len() == expected as usize;
    let mut follows = 0;
    for (k, h) in found.iter().enumerate() {
        ok &= h.index == k as u32 && h.kind == done.kind && h.version == slots::VERSION;
        if k > 0 {
            let prev = &found[k - 1];
            let consecutive = h.frame == prev.frame.wrapping_add(1);
            ok &= consecutive == (h.flags & slots::FLAG_FOLLOWS != 0);
            follows += consecutive as u32;
        }
    }
    let periods: alloc::vec::Vec<u32> = found.windows(2).map(|w| w[1].t_first_us.wrapping_sub(w[0].t_first_us)).collect();
    log::info!(
        "capture {}: {done:?}; {} slots found, frames {:?}..{:?}, {follows} consecutive pairs, frame periods us {:?}..{:?}: {}",
        done.capture,
        found.len(),
        found.first().map(|f| f.frame),
        found.last().map(|f| f.frame),
        periods.iter().min(),
        periods.iter().max(),
        if ok { "OK" } else { "WRONG" }
    );
    (found, ok)
}

/// Temporal and fixed-pattern noise of the raw frames in `found`, over a 64 x 64 patch at the
/// centre of the window and over the whole window.
async fn raw_noise(found: &[Found]) {
    let h0 = slots::read_header(found[0].slot);
    let headers: alloc::vec::Vec<(usize, u32)> = found.iter().map(|f| (f.slot, h0.raw_bytes)).collect();
    for (slot, bytes) in &headers {
        slots::invalidate(*slot, slots::raw_offset(), *bytes as usize);
    }
    let (w, h) = (h0.width as usize, h0.height as usize);
    let n = found.len() as f32;
    for (label, x0, y0, pw, ph) in [("centre 64x64", w / 2 - 32, h / 2 - 32, 64, 64), ("whole window", 0, 0, w, h)] {
        let (mut sum_var, mut sum_mean, mut sum_mean2) = (0.0f64, 0.0f64, 0.0f64);
        for y in y0..y0 + ph {
            if (y - y0) % (PSRAM_BURST / (pw * found.len())).max(1) == 0 {
                Timer::after(PSRAM_PAUSE).await;
            }
            for x in x0..x0 + pw {
                let (mut s, mut s2) = (0.0f32, 0.0f32);
                for (slot, _) in &headers {
                    let v = slots::raw(*slot, &h0)[y * w + x] as f32;
                    s += v;
                    s2 += v * v;
                }
                let mean = s / n;
                sum_var += ((s2 / n - mean * mean) * n / (n - 1.0)) as f64;
                sum_mean += mean as f64;
                sum_mean2 += (mean * mean) as f64;
            }
        }
        let px = (pw * ph) as f64;
        let temporal = (sum_var / px) as f32;
        let mean = (sum_mean / px) as f32;
        // Spread of the per-pixel means, less what the temporal noise leaves in a mean of n.
        let spatial = ((sum_mean2 / px) as f32 - mean * mean - temporal / n).max(0.0);
        log::info!(
            "raw noise, {label}, {} frames: mean level {mean:.1}, temporal sigma {:.2}, spatial sigma (scene + fixed pattern) {:.2}",
            found.len(),
            temporal.sqrt(),
            spatial.sqrt()
        );
    }
}

/// Compare each saved frame's rectangles with the scalar reference run on its saved raw frame.
fn check_processed_against_raw(found: &[Found]) -> usize {
    let mut total = 0;
    for f in found {
        let (slot, h) = (&f.slot, slots::read_header(f.slot));
        slots::invalidate(*slot, slots::raw_offset(), (h.proc_offset + h.proc_bytes) as usize - slots::raw_offset());
        let (raw, out) = (slots::raw(*slot, &h), slots::processed(*slot, &h));
        let (t, mut mismatches, mut offset) = (Instant::now(), 0, 0);
        for r in h.rects() {
            for j in 0..r.h as usize {
                for i in 0..r.w as usize {
                    let got = out[offset + j * r.w as usize + i];
                    let expected = rects::reference_pixel(raw, h.width as usize, r, i, j, &h.params);
                    if got != expected {
                        if mismatches < 4 {
                            log::error!("slot {slot} {r:?} ({i}, {j}): {:?} instead of {:?}", rects::decode(got), rects::decode(expected));
                        }
                        mismatches += 1;
                    }
                }
            }
            offset += r.pixels();
        }
        log::info!(
            "slot {slot} (frame {}): {} processed pixels vs the reference on its raw frame: {mismatches} differ ({} ms)",
            h.frame,
            offset,
            t.elapsed().as_millis()
        );
        total += mismatches;
    }
    total
}

/// Preview of a saved frame: the raw image and the rectangles' gray levels.
fn print_slot_preview(slot: usize) {
    let h = &slots::read_header(slot);
    slots::invalidate(slot, slots::raw_offset(), slots::slot_bytes() - slots::raw_offset());
    let mut raw: PreviewSamples = [OUTSIDE; PREVIEW_COLS * PREVIEW_ROWS];
    let mut gray: PreviewSamples = [OUTSIDE; PREVIEW_COLS * PREVIEW_ROWS];
    for r in 0..PREVIEW_ROWS {
        for c in 0..PREVIEW_COLS {
            let (x, y) = (preview_x(c), preview_y(r));
            if h.raw_bytes > 0 {
                raw[r * PREVIEW_COLS + c] = slots::raw(slot, h)[y * h.width as usize + x].min(OUTSIDE - 1);
            }
            if h.proc_bytes > 0 {
                let mut offset = 0;
                for q in h.rects() {
                    if let Some(o) = q.index_of(x, y) {
                        gray[r * PREVIEW_COLS + c] = rects::gray(slots::processed(slot, h)[offset + o]);
                    }
                    offset += q.pixels();
                }
            }
        }
    }
    if h.raw_bytes > 0 {
        print_preview(&alloc::format!("slot {slot} raw (frame {})", h.frame), &raw, 255);
    }
    if h.proc_bytes > 0 {
        print_preview(&alloc::format!("slot {slot} rects gray (frame {})", h.frame), &gray, 15);
    }
}

fn release_all(found: &[Found]) {
    for f in found {
        slots::release(f.slot);
    }
}

/// The capture modes end to end, from core 0, while the report runs.
#[embassy_executor::task]
async fn capture_test(at_report: u32) {
    Timer::after(EDuration::from_secs(at_report as u64)).await;
    log::info!("CAPTURE TEST: {} slots of {} KB", slots::count(), slots::slot_bytes() / 1024);
    let mut all_ok = true;

    // 1. Raw: 10 consecutive frames, no processing meanwhile; noise.
    let done = run_capture(Command::Capture { kind: KIND_RAW, frames: 10 }, None).await;
    let (found, ok) = capture_slots(&done, 10).await;
    all_ok &= ok && done.gaps == 0;
    if !found.is_empty() {
        raw_noise(&found).await;
        print_slot_preview(found[0].slot);
    }
    release_all(&found);
    Timer::after(EDuration::from_secs(2)).await;

    // 2. Processed: 10 frames.
    let done = run_capture(Command::Capture { kind: KIND_PROCESSED, frames: 10 }, None).await;
    let (found, ok) = capture_slots(&done, 10).await;
    all_ok &= ok;
    if let Some(f) = found.first() {
        print_slot_preview(f.slot);
    }
    release_all(&found);
    Timer::after(EDuration::from_secs(2)).await;

    // 3. Both: 5 frames, the processed output checked against the reference on the raw frame.
    let done = run_capture(Command::Capture { kind: KIND_RAW | KIND_PROCESSED, frames: 5 }, None).await;
    let (found, ok) = capture_slots(&done, 5).await;
    all_ok &= ok && check_processed_against_raw(&found) == 0;
    release_all(&found);
    Timer::after(EDuration::from_secs(2)).await;

    // 4. Recorder of 30 processed frames, frozen after 1 s.
    let done = run_capture(Command::Recorder { kind: KIND_PROCESSED, frames: 30 }, Some(EDuration::from_secs(1))).await;
    let (found, ok) = capture_slots(&done, 30).await;
    all_ok &= ok && done.gaps == 0;
    release_all(&found);
    Timer::after(EDuration::from_secs(2)).await;

    // 5. Pool limit: more raw frames than slots.
    let n = slots::count() as u32;
    let done = run_capture(Command::Capture { kind: KIND_RAW, frames: n + 5 }, None).await;
    let (found, ok) = capture_slots(&done, n).await;
    all_ok &= ok && done.out_of_slots;
    release_all(&found);

    log::info!("CAPTURE TEST {}", if all_ok { "PASSED" } else { "FAILED" });

    if STRESS_TEST {
        stress_test().await;
    }
}

/// Captures for the host: raw frames (noise analysis), raw + processed frames (the host runs the
/// reference on the raw frame and compares), each dumped over the console.
#[embassy_executor::task]
async fn dump_test(at_report: u32) {
    Timer::after(EDuration::from_secs(at_report as u64)).await;
    log::info!("DUMP TEST: console at {CONSOLE_BAUD} baud");
    let mut all_ok = true;
    for (kind, frames) in [(KIND_RAW, DUMP_RAW_FRAMES), (KIND_RAW | KIND_PROCESSED, DUMP_BOTH_FRAMES)] {
        let done = run_capture(Command::Capture { kind, frames }, None).await;
        let (found, ok) = capture_slots(&done, frames).await;
        all_ok &= ok;
        let (t, bytes) = (Instant::now(), dump::BYTES.load(SeqCst));
        for _ in 0..DUMP_REPEAT {
            for f in &found {
                dump::dump_slot(f.slot).await;
            }
        }
        let (ms, bytes) = (t.elapsed().as_millis().max(1), dump::BYTES.load(SeqCst) - bytes);
        log::info!(
            "dumped capture {}: {} slots, {} KB in {ms} ms ({} KB/s of data)",
            done.capture,
            found.len(),
            bytes / 1024,
            bytes as u64 / ms
        );
        release_all(&found);
        Timer::after(EDuration::from_secs(1)).await;
    }
    log::info!("DUMP TEST {}", if all_ok { "DONE" } else { "FAILED" });
}

/// How much core 0's memory traffic slows the camera core (see `STRESS_TEST`), 3 s each:
/// streaming reads of PSRAM, cache invalidations of 8 MB, streaming reads of internal RAM, PSRAM
/// reads throttled to 64 KB per 10 ms, computing in cache.
async fn stress_test() {
    Timer::after(EDuration::from_secs(2)).await;
    log::info!("STRESS: core 0 reads PSRAM (8 MB, one word per 64-byte line) for 3 s");
    let base = slots::ptr(0) as *const u32;
    let t = Instant::now();
    let (mut sum, mut passes) = (0u32, 0u32);
    while t.elapsed().as_millis() < 3000 {
        for i in (0..(8 << 20) / 4).step_by(16) {
            sum = sum.wrapping_add(unsafe { ptr::read_volatile(base.add(i)) });
        }
        passes += 1;
        Timer::after(EDuration::from_micros(1)).await;
    }
    log::info!("STRESS: {passes} passes ({} MB/s); core 0 invalidates 8 MB of cache (L1 + L2) repeatedly for 3 s", passes * 8 * 1000 / 3000);
    Timer::after(EDuration::from_secs(1)).await;
    let t = Instant::now();
    let mut ops = 0u32;
    while t.elapsed().as_millis() < 3000 {
        let t1 = Instant::now();
        camera::cache_invalidate_l1_l2(base.cast(), 8 << 20);
        if ops == 0 {
            log::info!("STRESS: one 8 MB invalidation takes {} us", t1.elapsed().as_micros());
        }
        ops += 1;
        Timer::after(EDuration::from_micros(1)).await;
    }
    log::info!("STRESS: {ops} invalidations; core 0 streams through 256 KB of internal RAM for 3 s");
    Timer::after(EDuration::from_secs(1)).await;
    let base = (&raw const HEAP_MEM).cast::<u32>();
    let t = Instant::now();
    let mut passes = 0u32;
    while t.elapsed().as_millis() < 3000 {
        for i in (0..(256 << 10) / 4).step_by(16) {
            sum = sum.wrapping_add(unsafe { ptr::read_volatile(base.add(i)) });
        }
        passes += 1;
        Timer::after(EDuration::from_micros(1)).await;
    }
    log::info!("STRESS: {passes} passes ({} MB/s)", passes as u64 * 256 * 1000 / 1024 / 3000);
    Timer::after(EDuration::from_secs(1)).await;
    log::info!("STRESS: core 0 reads PSRAM throttled (64 KB, then 10 ms pause) for 3 s");
    let base = slots::ptr(0) as *const u32;
    let t = Instant::now();
    let mut chunks = 0u32;
    while t.elapsed().as_millis() < 3000 {
        let off = (chunks as usize % 128) * (64 << 10) / 4;
        for i in (0..(64 << 10) / 4).step_by(16) {
            sum = sum.wrapping_add(unsafe { ptr::read_volatile(base.add(off + i)) });
        }
        chunks += 1;
        Timer::after(EDuration::from_millis(10)).await;
    }
    log::info!("STRESS: {chunks} chunks ({} KB/s)", chunks * 64 * 1000 / 3000);
    Timer::after(EDuration::from_secs(1)).await;
    log::info!("STRESS: core 0 computes from internal RAM for 3 s ({sum:x})");
    let t = Instant::now();
    let buf = alloc::vec![1u32; 4096];
    while t.elapsed().as_millis() < 3000 {
        for &v in &buf {
            sum = sum.wrapping_mul(31).wrapping_add(v);
        }
        Timer::after(EDuration::from_micros(1)).await;
    }
    log::info!("STRESS done ({sum:x})");
}

/// Low-resolution ASCII rendering, for checking the image over a serial console: values 0..full
/// on a ramp; `OUTSIDE` (not in the ring) blank.
/// The segments of a result, one line each (window px, normal towards the bright side).
fn print_edges(r: &FrameResult) {
    log::info!(
        "frame {}: {} edgels, {} segments ({} dropped), edges {} us:",
        r.frame,
        r.edgels,
        r.n_edges,
        r.edges_dropped,
        r.edge_us
    );
    for e in r.edges() {
        let ((x0, y0), (x1, y1), (nx, ny)) = (e.p0(), e.p1(), e.normal());
        let flags = e.flags;
        log::info!(
            "  rect {:2} ({x0:5.1},{y0:5.1})-({x1:5.1},{y1:5.1}) len {:5.1} n ({nx:5.2},{ny:5.2}) dark {:3} bright {:3} \
             step {:3} rms {:.2} edgels {:3}{}{}{}{}{}{}",
            e.rect,
            e.length(),
            e.dark,
            e.bright,
            e.contrast,
            e.rms as f32 / edges::SUBPX,
            e.edgels,
            if flags & edges::TOUCH_TOP != 0 { " T" } else { "" },
            if flags & edges::TOUCH_BOTTOM != 0 { " B" } else { "" },
            if flags & edges::TOUCH_LEFT != 0 { " L" } else { "" },
            if flags & edges::TOUCH_RIGHT != 0 { " R" } else { "" },
            if flags & edges::DARK != 0 { " dark" } else { "" },
            if flags & edges::SPAN != 0 { " span" } else { "" },
        );
    }
}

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
