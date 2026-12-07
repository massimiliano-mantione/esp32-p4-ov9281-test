//! OV9281 (1 MP global-shutter mono sensor, MIPI CSI-2) on ESP32-P4 rev v1.3, bare metal on
//! esp-hal (no ESP-IDF, no RTOS): a port of `../with-esp-idf/src/main.rs`, same pipeline, same
//! timing, same processing and the same report.
//!
//! 640x400 with 2x2 binning (whole 1280x800 array, no crop) at the highest stable frame rate,
//! processed section by section while the frame is still being received.
//!
//! Pipeline (no ISP processing: the ISP is only set up as the input stage, in bypass mode):
//!   OV9281 --(2-lane MIPI CSI, RAW8)--> CSI host + bridge --> DW-GDMA --> ONE frame buffer
//!
//! The buffer is split into `SECTIONS` equal parts. The DMA only signals whole frames, but the
//! sensor timing is fixed (one row every HTS = 9.1 us, VTS = 471 rows per frame, the last of the
//! 400 image rows lands at the "frame done" interrupt), so the time at which each section of the
//! next frame is complete is known in advance. A SYSTIMER alarm fires at each of those times
//! (sections 0..SECTIONS-2; the last one is signalled by the frame-done interrupt itself) and
//! publishes the section as ready; core 1, which does nothing but processing, polls for ready
//! sections and processes each one as soon as it is complete.
//! The DMA keeps writing into the same buffer: section k is overwritten by the next frame once the
//! section before it (k-1, or the last one of this frame for k = 0) is complete again, so each
//! section must be processed within SECTIONS-1 section periods of becoming ready.
//!
//! More sections give lower latency (section period + processing time) AND more slack against
//! processing jitter ((SECTIONS-1)/SECTIONS of a frame), at the cost of one timer interrupt per
//! section; they only need to be balanced with the per-section overhead and with algorithms that
//! need rows of the following section (e.g. vertical filters).
//!
//! Every section is checked (`VERIFY`):
//!   - early: right after each frame is processed (shortly after frame done, when all sections are
//!     complete and the next frame has not reached the end of any section yet), the last cache line
//!     of every section is overwritten with a marker; if the marker is still there when the section
//!     is read in the next frame, the DMA had not written it yet: the section was read before it
//!     was complete (the timing model is wrong);
//!   - torn: the first cache line of the section is re-read after processing; if it changed, the
//!     DMA of the next frame started overwriting the section while it was being processed;
//!   - skipped: processing got to a section too late (the next frame was already overwriting it)
//!     and did not read it.
//! A frame with such a section is dropped: the rest of it is not processed and processing resumes
//! with the next frame, so when processing is too slow whole frames are lost rather than all torn.
//!
//! Sensor mode, as measured on this board (see `../with-esp-idf/src/bin/ov9281_experiments.rs`):
//!   - The esp_cam_sensor "640x400" table reads the full 1296x816 window and sums row pairs
//!     (signal x2, noise x sqrt 2) and averages column pairs (0x3821 bit 0, noise / sqrt 2):
//!     true 2x2 binning, 2x the SNR of full resolution.
//!   - Line time is fixed at HTS 728 (9.1 us): every shorter HTS corrupts or kills the stream.
//!   - Frame length VTS >= 471 lines gives valid images (VTS 470 is corrupted, <= 460 is black),
//!     independently of exposure; exposure can be up to VTS - 10 lines without slowing frames.
//!   The esp_cam_sensor table ships VTS 1096 (100 fps); this program overrides it.
//!
//! Differences from the ESP-IDF version, all forced by the absence of IDF / FreeRTOS:
//!   - core 0 runs initialisation, the three interrupt handlers (DMA frame done, section alarm,
//!     CSI errors) and the report loop; core 1 runs only processing, polling the `READY` counter
//!     instead of waiting for task notifications;
//!   - the time base is SYSTIMER unit 0 (`esp_hal::time::Instant`, 1 us resolution) and the
//!     section alarm its comparator 2, instead of a GPTimer;
//!   - the camera path (`camera.rs`) and the sensor table (`sensor.rs`) are written against the
//!     registers instead of esp_cam_ctlr / esp_isp / esp_cam_sensor;
//!   - the frame buffer and part of the heap live in the upper part of internal RAM, which the
//!     bootloader occupies while loading the app, see `ld/memory_p4v1.x`.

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
use ring::{RingEncoder, RingGeometry};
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
// Sensor mode.
// ---------------------------------------------------------------------------------------------

const WIDTH: u32 = 640;
const HEIGHT: u32 = 400;

/// Line length (register units: 2 pixel clocks at 160 MHz -> 9.1 us). Do not lower.
const HTS: u16 = 728;
/// Frame length in lines. 471 is the measured minimum (232.5 fps); frame rate = 1 / (VTS * 9.1 us).
const VTS: u16 = 471;
/// Exposure in lines (9.1 us each); must be <= VTS - 10, longer exposures give black frames.
const EXPOSURE_LINES: u32 = 200;
/// Analog gain, 0x3509 (0x10 = 1x, 4 fractional bits).
const GAIN: u8 = 0x80;
const MAX_EXPOSURE_MARGIN: u32 = 10;

// ---------------------------------------------------------------------------------------------
// Section pipeline.
// ---------------------------------------------------------------------------------------------

const FRAME_BYTES: usize = (WIDTH * HEIGHT) as usize;
/// Number of sections the frame buffer is split into. Measured (ESP-IDF version) with the demo
/// processing (sum of all pixels, ~1.6 ms of core 1 per frame), from the last pixel in memory to
/// the frame processed:
///   1: impossible (a whole frame must be processed within the 668 us vertical blanking)
///   2: 802 us, 36.7% load    4: 414 us, 37.5%    8: 221 us, 38.9%    16: 124 us, 41.7%
///   40: 67 us, 50.3% (per-section overhead: timer interrupt, task wake-up, cache maintenance)
const SECTIONS: usize = 4;
const SECTION_BYTES: usize = FRAME_BYTES / SECTIONS;
/// Data cache line size for internal RAM: cache maintenance works on whole lines.
const CACHE_LINE: usize = 64;
const _: () = assert!(
    FRAME_BYTES % SECTIONS == 0 && SECTION_BYTES % CACHE_LINE == 0,
    "SECTIONS must split the 256000-byte frame into whole 64-byte cache lines (a divisor of 4000)"
);

/// A section is considered complete this many line times after its last row is due. Measured:
/// sections are complete about 7 lines before the time predicted from the frame-done interrupt
/// (-8 gives occasional early reads, -5 never does), so 2 leaves about 9 lines (80 us) of slack.
const READY_MARGIN_LINES: i64 = 2;
/// Check every section for early (incomplete) and torn (overwritten while processed) reads.
const VERIFY: bool = true;
/// Artificial extra processing time per section, to test what happens when processing is slow.
const EXTRA_WORK_US: u32 = 0;

/// Priority of the pipeline's interrupts (all the same: they never preempt each other, which is
/// what makes `SCHEDULE` safe to use from them without a critical section).
const ISR_PRIORITY: Priority = Priority::Priority2;

const REPORT_EVERY: Duration = Duration::from_secs(1);
const PREVIEW_EVERY_REPORTS: u32 = 10;

const S: u32 = SECTIONS as u32;
/// Frame period in 1/16 us, from the sensor timing: VTS * 2 * HTS / 160 MHz.
const NOMINAL_PERIOD16: i64 = VTS as i64 * HTS as i64 / 5;
/// Alarms closer than this are not set: the section is published as ready immediately.
const MIN_ALARM_LEAD_US: u64 = 5;
/// Ready-time slots, indexed by section sequence number (a power of 2 so that it divides 2^32).
const READY_SLOTS: usize = (2 * SECTIONS).next_power_of_two();

/// Row (rounded up) at which section `k` ends.
const fn rows_end(k: usize) -> i64 {
    ((k + 1) * SECTION_BYTES).div_ceil(WIDTH as usize) as i64
}

/// Nominal time of `lines` line periods, in us.
const fn lines_us(lines: i64) -> i64 {
    lines * NOMINAL_PERIOD16 / VTS as i64 / 16
}

/// Time after a section becomes ready at which the next frame starts overwriting it: one frame
/// minus one section of readout (the section before it, in the next frame) minus the margin.
const PROCESSING_WINDOW_US: u32 = (NOMINAL_PERIOD16 / 16
    - lines_us(1) * SECTION_BYTES as i64 / WIDTH as i64
    - lines_us(READY_MARGIN_LINES)) as u32;

/// Markers (see `VERIFY`) are only written this soon after the frame-done interrupt: the next frame
/// writes the last line of section 0 after the vertical blanking plus one section of rows.
const MARK_WINDOW_US: u32 = lines_us(VTS as i64 - HEIGHT as i64 + rows_end(0) - 10) as u32;

// ---------------------------------------------------------------------------------------------
// Memory: the frame buffer and the heap, in the upper part of internal RAM (`.high_ram`, not
// loaded by the bootloader, zeroed here).
// ---------------------------------------------------------------------------------------------

#[repr(C, align(64))]
struct FrameBuf([u8; FRAME_BYTES]);

#[unsafe(link_section = ".high_ram")]
static mut FRAME: MaybeUninit<FrameBuf> = MaybeUninit::uninit();

/// The heap: the ring encoder's buffers (~77 KB, in `HEAP2_MEM`) and the other allocations.
const HEAP_BYTES: usize = 128 * 1024;
#[repr(C, align(16))]
struct HeapMem([u8; HEAP_BYTES]);
#[unsafe(link_section = ".high_ram")]
static mut HEAP_MEM: MaybeUninit<HeapMem> = MaybeUninit::uninit();

/// More heap in the main internal RAM (`.bss`, taken from the main stack's space, which is all the
/// RAM left after `.data` and `.bss`).
const HEAP2_BYTES: usize = 100 * 1024;
static mut HEAP2_MEM: HeapMem2 = HeapMem2([0; HEAP2_BYTES]);
#[repr(C, align(16))]
struct HeapMem2([u8; HEAP2_BYTES]);

fn frame_buf() -> *mut u8 {
    (&raw mut FRAME).cast()
}

/// Stack of core 1 (processing).
const PROCESSING_STACK: usize = 16 * 1024;
static mut APP_CORE_STACK: Stack<PROCESSING_STACK> = Stack::new();

// ---------------------------------------------------------------------------------------------
// Interrupt side: frame done, section alarms, CSI errors (core 0).
// ---------------------------------------------------------------------------------------------

/// Number of sections that are complete in memory since start (wrapping): section number `n`
/// (counting from 0) is frame `n / SECTIONS`, section `n % SECTIONS`.
static READY: AtomicU32 = AtomicU32::new(0);
/// Time (us, low 32 bits) at which each section became complete.
static READY_AT: [AtomicU32; READY_SLOTS] = [const { AtomicU32::new(0) }; READY_SLOTS];

static FRAMES: AtomicU32 = AtomicU32::new(0);
static CSI_ERRORS: AtomicU32 = AtomicU32::new(0);
static CSI_ERROR_FLAGS: AtomicU32 = AtomicU32::new(0);

/// Schedule of the frame being received; only touched by the interrupt handlers, which share one
/// priority level on one core and therefore never run concurrently.
struct Schedule {
    /// Time (us) of the last frame-done interrupt.
    last_done: u64,
    /// Measured frame period in 1/16 us.
    period16: i64,
    /// Section number (as in READY) at which the frame being received starts.
    base: u32,
    /// Next section of the frame being received to be signalled by the timer.
    next_k: usize,
}

impl Schedule {
    /// Time (us) at which section `k` of the frame being received is complete.
    fn ready_at(&self, k: usize) -> u64 {
        let rows_after = HEIGHT as i64 - rows_end(k) - READY_MARGIN_LINES;
        let dt16 = self.period16 - rows_after * self.period16 / VTS as i64;
        self.last_done.wrapping_add_signed(dt16 / 16)
    }

    /// Publish the sections that are already due and set the alarm for the next one.
    fn arm(&mut self, now: u64) {
        while self.next_k + 1 < SECTIONS {
            let at = self.ready_at(self.next_k);
            if at > now + MIN_ALARM_LEAD_US {
                camera::alarm_set(at * camera::TICKS_PER_US);
                return;
            }
            publish(self.base.wrapping_add(self.next_k as u32 + 1), at);
            self.next_k += 1;
        }
    }
}

struct IsrCell<T>(UnsafeCell<T>);
unsafe impl<T> Sync for IsrCell<T> {}

static SCHEDULE: IsrCell<Schedule> = IsrCell(UnsafeCell::new(Schedule {
    last_done: 0,
    period16: NOMINAL_PERIOD16,
    base: 0,
    next_k: SECTIONS,
}));

/// Mark sections up to `ready` (a READY count) as complete, the last one at time `at`.
fn publish(ready: u32, at: u64) {
    READY_AT[ready.wrapping_sub(1) as usize % READY_SLOTS].store(at as u32, SeqCst);
    if ready.wrapping_sub(READY.load(SeqCst)) as i32 > 0 {
        READY.store(ready, SeqCst);
    }
}

#[inline(always)]
fn timer_now() -> u64 {
    Instant::now().duration_since_epoch().as_micros()
}

fn now_us() -> u32 {
    timer_now() as u32
}

/// DW-GDMA: the last row of a frame is in memory. The channel is restarted on the same buffer
/// first (the next frame's rows follow after the vertical blanking).
#[handler(priority = ISR_PRIORITY)]
fn on_dma() {
    if !camera::dma_isr_restart() {
        return;
    }
    FRAMES.fetch_add(1, SeqCst);
    let now = timer_now();
    let s = unsafe { &mut *SCHEDULE.0.get() };
    // Track the real frame period (crystal tolerance), ignoring dropped or extra frames.
    let dt16 = now.wrapping_sub(s.last_done) as i64 * 16;
    if s.last_done != 0 && (dt16 - NOMINAL_PERIOD16).abs() < NOMINAL_PERIOD16 / 8 {
        s.period16 += (dt16 - s.period16) / 16;
    }
    s.last_done = now;
    s.base = s.base.wrapping_add(S);
    publish(s.base, now);
    s.next_k = 0;
    s.arm(now);
}

/// SYSTIMER comparator 2: a section of the frame being received is complete.
#[handler(priority = ISR_PRIORITY)]
fn on_alarm() {
    camera::alarm_clear();
    let now = timer_now();
    let s = unsafe { &mut *SCHEDULE.0.get() };
    if s.next_k + 1 < SECTIONS {
        publish(s.base.wrapping_add(s.next_k as u32 + 1), s.ready_at(s.next_k));
        s.next_k += 1;
        s.arm(now);
    }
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
static INCOMPLETE: AtomicU32 = AtomicU32::new(0); // frames dropped: a section was skipped, early or torn
static SKIPPED: AtomicU32 = AtomicU32::new(0);
static EARLY: AtomicU32 = AtomicU32::new(0);
static TORN: AtomicU32 = AtomicU32::new(0);
static WAKE_MAX: AtomicU32 = AtomicU32::new(0); // section ready -> processing starts, us
static LATENCY_MAX: AtomicU32 = AtomicU32::new(0); // section ready -> processed, us
static LATENCY_SUM: AtomicU32 = AtomicU32::new(0);
static LATENCY_N: AtomicU32 = AtomicU32::new(0);
static FRAME_LATENCY_MAX: AtomicU32 = AtomicU32::new(0); // last pixel in memory -> frame processed
static FRAME_LATENCY_SUM: AtomicU32 = AtomicU32::new(0);
static FRAME_LATENCY_N: AtomicU32 = AtomicU32::new(0);
static BUSY_US: AtomicU32 = AtomicU32::new(0);
static BUSY_N: AtomicU32 = AtomicU32::new(0); // sections processed (BUSY_US is their total time)
static ENCODE_US: AtomicU32 = AtomicU32::new(0); // ring encoding time of the processed frames
static STRETCH: AtomicU32 = AtomicU32::new(0); // gray stretch range of the last frame: lo | hi << 16

/// Set by core 1 once its self-test and benchmark are done and it is polling for sections.
static PROCESSING_READY: AtomicBool = AtomicBool::new(false);

const PREVIEW_COLS: usize = 64;
const PREVIEW_ROWS: usize = 24;
type PreviewSamples = [u8; PREVIEW_COLS * PREVIEW_ROWS];
const OUTSIDE: u8 = 255;

/// Preview handoff between the report loop (core 0) and processing (core 1), replacing the
/// original's mutex: IDLE -> WANTED (core 0) -> READY (core 1, after filling `PREVIEW`) -> IDLE
/// (core 0, after printing it). Whoever moved the state last owns `PREVIEW`.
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
static PREVIEW: IsrCell<Preview> = IsrCell(UnsafeCell::new(Preview {
    raw: [0; PREVIEW_COLS * PREVIEW_ROWS],
    gray: [OUTSIDE; PREVIEW_COLS * PREVIEW_ROWS],
    gradient: [OUTSIDE; PREVIEW_COLS * PREVIEW_ROWS],
}));

/// Marker written into the last cache line of a processed section (see `VERIFY`).
fn marker(k: usize) -> [u8; CACHE_LINE] {
    core::array::from_fn(|i| (i as u8).wrapping_mul(29) ^ 0xa5 ^ k as u8)
}

fn read_line(p: *const u8) -> [u8; CACHE_LINE] {
    core::array::from_fn(|i| unsafe { ptr::read_volatile(p.add(i)) })
}

const PROCESS_WIDTH: usize = WIDTH as usize;
/// Image rows in one section.
const SECTION_ROWS: usize = SECTION_BYTES / PROCESS_WIDTH;
const _: () = assert!(
    SECTION_BYTES % PROCESS_WIDTH == 0 && SECTION_ROWS % RING_BIN == 0,
    "sections must hold whole rows, and whole pairs of rows when binning"
);

/// Extra binning of the encoded ring (1, or 2 for 2x2 blocks of the 640x400 image).
const RING_BIN: usize = 2;
/// The useful annulus, in pixels of the 640x400 image, for a 180-degree fisheye whose image circle
/// just fits the 400 rows (r = 200 px at 90 degrees from the vertical) with the lens 5 cm above the
/// floor. Outside r_out: beyond ~86 degrees (> ~70 cm away), useless (and the filters need 2
/// binned rows of margin at the top and bottom of the image). Inside r_in: the robot itself (its
/// 3 cm block, 2 cm below the lens, hides the floor up to ~68 degrees on the sides, ~74 at the
/// corners; less at the front slope). To be adjusted to the real lens and mounting.
const RING: RingGeometry = RingGeometry { cx: 320.0, cy: 200.0, r_in: 120.0, r_out: 196.0 };

/// Image row sampled for preview row `r`: the middle of its band.
fn preview_y(r: usize) -> usize {
    r * HEIGHT as usize / PREVIEW_ROWS + HEIGHT as usize / (2 * PREVIEW_ROWS)
}

/// Image column sampled for preview column `c`: the middle of its cell.
fn preview_x(c: usize) -> usize {
    c * WIDTH as usize / PREVIEW_COLS + WIDTH as usize / (2 * PREVIEW_COLS)
}

/// Results accumulated over the sections of one frame.
struct FrameState {
    complete: bool,

    encoder: RingEncoder,
    encode_us: u32,

    want_preview: bool,
    preview: PreviewSamples,
}

impl FrameState {
    fn start(&mut self) {
        self.complete = true;
        self.encoder.start_frame();
        self.encode_us = 0;
        self.want_preview = PREVIEW_STATE.load(SeqCst) == PREVIEW_WANTED;
    }

    /// The application's per-section work: ring encoding, and preview sampling.
    fn process(&mut self, k: usize, pixels: &[u8]) {
        let t = now_us();
        self.encoder.push_rows(k * SECTION_ROWS, pixels);
        self.encode_us += now_us().wrapping_sub(t);

        if self.want_preview {
            let base = k * SECTION_BYTES;
            for r in 0..PREVIEW_ROWS {
                let y = preview_y(r);
                for c in 0..PREVIEW_COLS {
                    let x = preview_x(c);
                    if let Some(&p) = (y * WIDTH as usize + x)
                        .checked_sub(base)
                        .and_then(|o| pixels.get(o))
                    {
                        self.preview[r * PREVIEW_COLS + c] = p.min(OUTSIDE - 1);
                    }
                }
            }
        }
    }

    fn finish(&mut self) {
        if !self.encoder.finish_frame() {
            return; // cannot happen when all sections were processed
        }
        PROCESSED.fetch_add(1, SeqCst);
        ENCODE_US.fetch_add(self.encode_us, SeqCst);
        let s = &self.encoder.stretch;
        STRETCH.store(s.lo as u32 | (s.hi as u32) << 16, SeqCst);
        if self.want_preview && PREVIEW_STATE.load(SeqCst) == PREVIEW_WANTED {
            // WANTED: this core owns PREVIEW until it publishes READY.
            let p = unsafe { &mut *PREVIEW.0.get() };
            p.raw = self.preview;
            ring_preview(&self.encoder, &mut p.gray, &mut p.gradient);
            PREVIEW_STATE.store(PREVIEW_READY, SeqCst);
        }
    }
}

/// Samples of the encoded ring at the preview points: gray level (0..15) and gradient magnitude
/// (|dx| + |dy|, 0..62, companded), or `OUTSIDE`.
fn ring_preview(encoder: &RingEncoder, gray: &mut PreviewSamples, gradient: &mut PreviewSamples) {
    gray.fill(OUTSIDE);
    gradient.fill(OUTSIDE);
    let b = encoder.bin();
    for r in 0..PREVIEW_ROWS {
        for c in 0..PREVIEW_COLS {
            if let Some(p) = encoder.pixel(preview_x(c) / b, preview_y(r) / b) {
                let (dx, dy, level) = ring::decode(p);
                gray[r * PREVIEW_COLS + c] = level;
                gradient[r * PREVIEW_COLS + c] = (dx.unsigned_abs() + dy.unsigned_abs()).min(62);
            }
        }
    }
}

/// Write the marker into the last cache line of every section. Only valid between the moment all
/// sections are complete (frame done) and the moment the next frame reaches the end of section 0.
fn mark_sections(frame_done_at: u32) {
    if now_us().wrapping_sub(frame_done_at) >= MARK_WINDOW_US {
        return; // too late: the next frame may already be writing the last line of section 0
    }
    let buf = frame_buf();
    for k in 0..SECTIONS {
        let last_line = unsafe { buf.add((k + 1) * SECTION_BYTES - CACHE_LINE) };
        for (i, b) in marker(k).into_iter().enumerate() {
            unsafe { ptr::write_volatile(last_line.add(i), b) };
        }
        camera::cache_writeback_invalidate(last_line, CACHE_LINE);
    }
}

fn process_section(k: usize, ready_at: u32, frame: &mut FrameState) {
    let start = now_us();
    let wake = start.wrapping_sub(ready_at);
    WAKE_MAX.fetch_max(wake, SeqCst);
    if wake >= PROCESSING_WINDOW_US {
        // Too late: the next frame is already overwriting this section.
        SKIPPED.fetch_add(1, SeqCst);
        frame.complete = false;
        return;
    }

    let section = unsafe { frame_buf().add(k * SECTION_BYTES) };
    // Lines of this section may still be cached from the previous frame (or prefetched): drop them.
    camera::cache_invalidate(section, SECTION_BYTES);

    let first_line = if VERIFY {
        // The last section is signalled by the frame-done interrupt itself: nothing to check.
        if k < SECTIONS - 1
            && read_line(unsafe { section.add(SECTION_BYTES - CACHE_LINE) }) == marker(k)
        {
            EARLY.fetch_add(1, SeqCst);
            frame.complete = false;
        }
        read_line(section)
    } else {
        [0; CACHE_LINE]
    };

    frame.process(k, unsafe { core::slice::from_raw_parts(section, SECTION_BYTES) });
    if EXTRA_WORK_US > 0 {
        while now_us().wrapping_sub(start) < EXTRA_WORK_US {}
    }

    if VERIFY {
        camera::cache_invalidate(section, CACHE_LINE);
        if read_line(section) != first_line {
            TORN.fetch_add(1, SeqCst);
            frame.complete = false;
        }
    }

    let end = now_us();
    let latency = end.wrapping_sub(ready_at);
    LATENCY_MAX.fetch_max(latency, SeqCst);
    LATENCY_SUM.fetch_add(latency, SeqCst);
    LATENCY_N.fetch_add(1, SeqCst);
    if k == SECTIONS - 1 {
        FRAME_LATENCY_MAX.fetch_max(latency, SeqCst);
        FRAME_LATENCY_SUM.fetch_add(latency, SeqCst);
        FRAME_LATENCY_N.fetch_add(1, SeqCst);
    }
    BUSY_US.fetch_add(end.wrapping_sub(start), SeqCst);
    BUSY_N.fetch_add(1, SeqCst);
}

/// Check the PIE ring encoder against its scalar reference on synthetic frames: both bin factors,
/// noise, extreme 0/255 patterns (saturated derivatives) and non-trivial gains and parameters.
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
    let geometry = RingGeometry { cx: 96.0, cy: 48.0, r_in: 12.0, r_out: 40.0 };
    let mut all_ok = true;
    for case in 0..6 {
        let bin = 1 + case % 2;
        for y in 0..H {
            for x in 0..W {
                let (fx, fy) = (x as f32 - 96.0, y as f32 - 48.0);
                let r = (fx * fx + fy * fy).sqrt();
                raw[y * W + x] = match case / 2 {
                    0 => ((rnd() >> 29) as f32 + 40.0 + 120.0 * (r > 30.0 && r < 34.0) as u8 as f32
                        + 30.0 * ((x / 7 + y / 5) % 2) as f32) as u8, // noisy dark floor, a bright ring, a checkerboard
                    1 => if (rnd() >> 30) == 0 { 255 } else { 0 }, // extreme noise: saturates everything
                    _ => (rnd() >> 24) as u8,                         // full-range noise
                };
            }
        }
        let mut encoder = match RingEncoder::new(W, H, bin, geometry) {
            Ok(e) => e,
            Err(e) => {
                log::error!("ring encoder check: {e}");
                return false;
            }
        };
        encoder.set_radial_gain(|r| 0.5 + 3.0 * (r * 0.37).sin().abs());
        (encoder.stretch.lo, encoder.stretch.hi) = [(300.0, 3000.0), (0.0, 256.0), (2000.0, 9000.0)][case / 2];
        if case >= 4 {
            encoder.companding = ring::Companding { knee: 4000, fine: 30, coarse: 10 };
        }
        encoder.update_params();
        encoder.start_frame();
        encoder.push_rows(0, &raw[..40 * W]); // in 2 parts, as sections would come
        encoder.push_rows(40, &raw[40 * W..]);
        let mismatches = encoder.check_against_reference(&raw);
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
        log::info!("ring encoder (PIE) matches its scalar reference (6 synthetic frames)");
    }
    all_ok
}

/// Time the ring encoder on a whole frame of the frame buffer (before streaming starts).
#[inline(never)]
fn benchmark_ring_encoder(encoder: &mut RingEncoder) {
    let buf = frame_buf();
    camera::cache_invalidate(buf, FRAME_BYTES);
    let t = now_us();
    encoder.start_frame();
    for k in 0..SECTIONS {
        let section = unsafe { core::slice::from_raw_parts(buf.add(k * SECTION_BYTES), SECTION_BYTES) };
        encoder.push_rows(k * SECTION_ROWS, section);
    }
    let us = now_us().wrapping_sub(t);
    let mhz = esp_hal::clock::cpu_clock().as_mhz();
    let cycles = us as f32 * mhz as f32 / encoder.pixels() as f32;
    log::info!("ring encoder: {us} us per frame ({cycles:.1} cycles per output pixel at {mhz} MHz)");
    camera::cache_invalidate(buf, FRAME_BYTES);
    let frame = unsafe { core::slice::from_raw_parts(buf, FRAME_BYTES) };
    let [bin, hpass, encode, bin_hot] = encoder.profile(frame, now_us);
    log::info!("ring encoder profile, us: bin {bin} (cache hot {bin_hot}), horizontal {hpass}, encode {encode}");
}

/// Enable the PIE (Espressif's 128-bit SIMD extension) on the calling core. Under ESP-IDF this
/// happens lazily, on the first PIE instruction (coprocessor trap); here it is simply left on.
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
        want_preview: false,
        preview: [0; PREVIEW_COLS * PREVIEW_ROWS],
    };
    PROCESSING_READY.store(true, SeqCst);
    // Next section to process (number as in READY, not wrapping); starts at the first frame boundary.
    let mut next: Option<u64> = None;
    loop {
        let ready = READY.load(SeqCst);
        if ready == 0 {
            continue;
        }
        let n = *next.get_or_insert((ready as u64).next_multiple_of(SECTIONS as u64));
        let ahead = ready.wrapping_sub(n as u32) as i32;
        if ahead <= 0 {
            core::hint::spin_loop();
            continue;
        }
        let k = (n % SECTIONS as u64) as usize;
        if k == 0 {
            frame.start();
        }
        let ready_at = READY_AT[n as usize % READY_SLOTS].load(SeqCst);
        if ahead as usize > SECTIONS {
            // This section is already complete again in the next frame (the exact limit,
            // which also accounts for the vertical blanking, is checked in process_section).
            SKIPPED.fetch_add(1, SeqCst);
            frame.complete = false;
        } else {
            process_section(k, ready_at, &mut frame);
        }
        if !frame.complete {
            // Drop the rest of this frame and resynchronise on the first section of the next
            // one: when processing is too slow, whole frames are dropped instead of every
            // frame being torn.
            INCOMPLETE.fetch_add(1, SeqCst);
            next = Some(n - k as u64 + SECTIONS as u64);
            continue;
        }
        if k == SECTIONS - 1 {
            if VERIFY && ahead == 1 {
                mark_sections(ready_at);
            }
            frame.finish();
        }
        next = Some(n + 1);
    }
}

// ---------------------------------------------------------------------------------------------
// Start-up (core 0).
// ---------------------------------------------------------------------------------------------

/// CPU 360 MHz from CPLL (as `CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ_360` in the ESP-IDF version; 400 MHz
/// is for rev v3), memory and system bus 180 MHz, APB 90 MHz.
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

    // ---- Heap (low RAM first: the ring encoder's buffers go there) and frame buffer ------------
    unsafe {
        esp_alloc::HEAP.add_region(esp_alloc::HeapRegion::new(
            (&raw mut HEAP2_MEM).cast(),
            HEAP2_BYTES,
            esp_alloc::MemoryCapability::Internal.into(),
        ));
        esp_alloc::HEAP.add_region(esp_alloc::HeapRegion::new(
            (&raw mut HEAP_MEM).cast(),
            HEAP_BYTES,
            esp_alloc::MemoryCapability::Internal.into(),
        ));
        ptr::write_bytes(frame_buf(), 0, FRAME_BYTES);
    }
    camera::cache_writeback_invalidate(frame_buf(), FRAME_BYTES);
    log::info!("frame buffer {:p} ({FRAME_BYTES} B), heap {} B", frame_buf(), HEAP_BYTES + HEAP2_BYTES);

    let mut cpu_control = CpuControl::new(p.CPU_CTRL);
    let result = (|| -> Result<_, String> {
        // ---- Ring encoder ---------------------------------------------------------------------
        let encoder = RingEncoder::new(WIDTH as usize, HEIGHT as usize, RING_BIN, RING)?;
        log::info!(
            "ring encoder: {:?}, bin {RING_BIN}: {} output rows, {} pixels, {} B of heap (free now {} B)",
            encoder.geometry(),
            encoder.rows().len(),
            encoder.pixels(),
            encoder.memory(),
            esp_alloc::HEAP.free()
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

        // Base table (binned 640x400; it ends by starting the stream), then our timing in standby.
        sensor.set_mode_640x400()?;
        sensor.write(sensor::REG_MODE_SELECT, 0)?;
        sensor.write16(sensor::REG_HTS, HTS)?;
        sensor.write16(sensor::REG_VTS, VTS)?;
        let exposure = EXPOSURE_LINES.min(VTS as u32 - MAX_EXPOSURE_MARGIN);
        sensor.set_exposure_lines(exposure)?;
        sensor.write(sensor::REG_GAIN, GAIN)?;

        let line_us = 2.0 * HTS as f32 / 160.0;
        let frame_us = line_us * VTS as f32;
        log::info!(
            "{WIDTH}x{HEIGHT} 2x2 binned, HTS {HTS} VTS {VTS}: line {line_us:.2} us, frame {:.3} ms ({:.1} fps), \
             exposure {exposure} lines ({:.2} ms), gain 0x{GAIN:02x}",
            frame_us / 1000.0,
            1e6 / frame_us,
            line_us * exposure as f32 / 1000.0
        );
        log::info!(
            "{SECTIONS} sections of {SECTION_BYTES} B ({:.1} rows, {:.0} us of readout each); \
             each must be processed within {PROCESSING_WINDOW_US} us of becoming ready",
            SECTION_BYTES as f32 / WIDTH as f32,
            SECTION_BYTES as f32 / WIDTH as f32 * line_us,
        );

        // ---- Section alarm --------------------------------------------------------------------
        camera::alarm_init();
        interrupt::bind_handler(Interrupt::SYSTIMER_TARGET2, on_alarm);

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

        // ---- CSI receiver + ISP bypass --------------------------------------------------------
        let csi = camera::CsiConfig {
            width: WIDTH,
            height: HEIGHT,
            lanes: sensor::LANES,
            lane_mbps: sensor::LANE_MBPS,
            line_sync: false,
        };
        camera::csi_init(&csi, frame_buf(), FRAME_BYTES)?;
        interrupt::bind_handler(Interrupt::DMA, on_dma);
        interrupt::bind_handler(Interrupt::CSI, on_csi_error);

        // ---- Stream ---------------------------------------------------------------------------
        camera::csi_start();
        sensor.stream(true)?;
        Ok((guard, sensor))
    })();

    match result {
        // The guard keeps core 1 running (dropping it would park the core), the sensor its bus.
        Ok(_running) => report_loop(),
        Err(e) => {
            log::error!("camera failed: {e}");
            loop {
                core::hint::spin_loop();
            }
        }
    }
}

/// Burn `us` microseconds without touching memory or peripherals, only the cycle counter CSR:
/// core 0's waits stay off the shared L1 data cache and the SYSTIMER (whose read handshake both
/// cores use) as much as possible.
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

/// Once a second: frame rate, processing results, pipeline health and latency.
#[inline(never)]
fn report_loop() -> ! {
    let mut reports = 0u32;
    let (mut total_incomplete, mut total_skipped, mut total_early, mut total_torn) = (0, 0, 0, 0);
    let mut window_start = Instant::now();
    let mut window_frames = FRAMES.load(SeqCst);
    loop {
        sleep_until(window_start + REPORT_EVERY);
        let now = Instant::now();
        let frames = FRAMES.load(SeqCst);
        let elapsed_us = (now - window_start).as_micros() as f32;
        let fps = frames.wrapping_sub(window_frames) as f32 * 1e6 / elapsed_us;
        let processed = PROCESSED.swap(0, SeqCst);
        let incomplete = INCOMPLETE.swap(0, SeqCst);
        let skipped = SKIPPED.swap(0, SeqCst);
        let early = EARLY.swap(0, SeqCst);
        let torn = TORN.swap(0, SeqCst);
        let latency_n = LATENCY_N.swap(0, SeqCst).max(1);
        let latency_avg = LATENCY_SUM.swap(0, SeqCst) / latency_n;
        let frame_latency_avg =
            FRAME_LATENCY_SUM.swap(0, SeqCst) / FRAME_LATENCY_N.swap(0, SeqCst).max(1);
        let busy_us = BUSY_US.swap(0, SeqCst);
        let busy = busy_us as f32 / elapsed_us * 100.0;
        let busy_per_section = busy_us / BUSY_N.swap(0, SeqCst).max(1);
        let encode_us = ENCODE_US.swap(0, SeqCst) / processed.max(1);
        let stretch = STRETCH.load(SeqCst);
        (total_incomplete, total_skipped, total_early, total_torn) = (
            total_incomplete + incomplete,
            total_skipped + skipped,
            total_early + early,
            total_torn + torn,
        );
        let (gray_lo, gray_hi) = (stretch & 0xffff, stretch >> 16);
        let (wake_max, latency_max) = (WAKE_MAX.swap(0, SeqCst), LATENCY_MAX.swap(0, SeqCst));
        let frame_latency_max = FRAME_LATENCY_MAX.swap(0, SeqCst);
        let (csi_errors, csi_flags) = (CSI_ERRORS.load(SeqCst), CSI_ERROR_FLAGS.load(SeqCst));
        log::info!(
            "{fps:6.1} fps | processed {processed}, dropped {incomplete} ({total_incomplete}) | \
             sections skipped {skipped} ({total_skipped}), early {early} ({total_early}), torn {torn} ({total_torn}) | \
             latency us: wake max {wake_max}, section avg {latency_avg} max {latency_max}, \
             frame avg {frame_latency_avg} max {frame_latency_max} | \
             load {busy:.1}% ({busy_per_section} us/section) | ring {encode_us} us/frame, gray {gray_lo}..{gray_hi} | \
             CSI errors {csi_errors} (0x{csi_flags:x})"
        );
        window_start = now;
        window_frames = frames;

        reports += 1;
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
