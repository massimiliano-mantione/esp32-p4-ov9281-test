//! OV9281 (1 MP global-shutter mono sensor, MIPI CSI-2) on ESP32-P4:
//! 640x400 with 2x2 binning (whole 1280x800 array, no crop) at the highest stable frame rate,
//! processed section by section while the frame is still being received.
//!
//! Pipeline (no ISP processing: the ISP is only created, in bypass mode):
//!   OV9281 --(2-lane MIPI CSI, RAW8)--> CSI controller --> DMA --> ONE frame buffer in internal RAM
//!
//! The buffer is split into `SECTIONS` equal parts. The driver only reports whole frames, but the
//! sensor timing is fixed (one row every HTS = 9.1 us, VTS = 471 rows per frame, the last of the
//! 400 image rows lands at the "frame done" interrupt), so the time at which each section of the
//! next frame is complete is known in advance. A GPTimer alarm fires at each of those times
//! (sections 0..SECTIONS-2; the last one is signalled by the frame-done interrupt itself) and wakes
//! the processing task, pinned to core 1, which processes each section as soon as it is complete.
//! The DMA keeps writing into the same buffer: section k is overwritten by the next frame once the
//! section before it (k-1, or the last one of this frame for k = 0) is complete again, so each
//! section must be processed within SECTIONS-1 section periods of becoming ready.
//!
//! More sections give lower latency (section period + processing time) AND more slack against
//! processing jitter ((SECTIONS-1)/SECTIONS of a frame), at the cost of one timer interrupt and one
//! task wake-up per section; they only need to be balanced with the per-section overhead and with
//! algorithms that need rows of the following section (e.g. vertical filters).
//!
//! Every section is checked (`VERIFY`):
//!   - early: right after each frame is processed (shortly after frame done, when all sections are
//!     complete and the next frame has not reached the end of any section yet), the last cache line
//!     of every section is overwritten with a marker; if the marker is still there when the section
//!     is read in the next frame, the DMA had not written it yet: the section was read before it
//!     was complete (the timing model is wrong);
//!   - torn: the first cache line of the section is re-read after processing; if it changed, the
//!     DMA of the next frame started overwriting the section while it was being processed;
//!   - skipped: the processing task got to a section too late (the next frame was already
//!     overwriting it) and did not read it.
//! A frame with such a section is dropped: the rest of it is not processed and processing resumes
//! with the next frame, so when processing is too slow whole frames are lost rather than all torn.
//!
//! Sensor mode, as measured on this board (see `src/bin/ov9281_experiments.rs`):
//!   - The esp_cam_sensor "640x400" table reads the full 1296x816 window and sums row pairs
//!     (signal x2, noise x sqrt 2) and averages column pairs (0x3821 bit 0, noise / sqrt 2):
//!     true 2x2 binning, 2x the SNR of full resolution.
//!   - Line time is fixed at HTS 728 (9.1 us): every shorter HTS corrupts or kills the stream.
//!   - Frame length VTS >= 471 lines gives valid images (VTS 470 is corrupted, <= 460 is black),
//!     independently of exposure; exposure can be up to VTS - 10 lines without slowing frames.
//!   The esp_cam_sensor table ships VTS 1096 (100 fps); this program overrides it.
//!
//! `src/bin/ov9281_psram_ring.rs` is the previous version: whole frames in a ring of PSRAM buffers.

use core::cell::UnsafeCell;
use core::ffi::{c_void, CStr};
use core::num::NonZeroU32;
use core::ptr;
use core::sync::atomic::{AtomicBool, AtomicPtr, AtomicU32, Ordering::SeqCst};
use std::ops::DerefMut;
use std::sync::Mutex;
use std::time::{Duration, Instant};

use esp_idf_svc::hal::cpu::Core;
use esp_idf_svc::hal::interrupt;
use esp_idf_svc::hal::task::{self, thread::ThreadSpawnConfiguration};
use esp_idf_svc::sys::{self, esp, EspError};

// ---------------------------------------------------------------------------------------------
// Board configuration (ESP32-P4-Function-EV-Board style CSI connector wiring).
// ---------------------------------------------------------------------------------------------

const SCCB_SDA_GPIO: i32 = 7;
const SCCB_SCL_GPIO: i32 = 8;
const SCCB_FREQ_HZ: u32 = 400_000;
/// 7-bit addresses the OV9281 can answer on; the first one that ACKs is used.
const SCCB_CANDIDATE_ADDRS: [u16; 3] = [0x60, 0x70, 0x10];
const SENSOR_RESET_GPIO: i32 = -1;
const SENSOR_PWDN_GPIO: i32 = -1;
const SENSOR_XCLK_GPIO: i32 = -1;
const MIPI_PHY_LDO_CHAN: i32 = 3;
const MIPI_PHY_LDO_MV: i32 = 2500;
const ISP_CLK_HZ: u32 = 80_000_000;

// ---------------------------------------------------------------------------------------------
// Sensor mode.
// ---------------------------------------------------------------------------------------------

const BASE_FORMAT: &str = "MIPI_2lane_24Minput_RAW8_640x400_100fps";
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

const REG_MODE_SELECT: u16 = 0x0100;
const REG_EXPOSURE: u16 = 0x3500; // 20 bits, 1/16 line units, 0x3500..0x3502
const REG_GAIN: u16 = 0x3509;
const REG_HTS: u16 = 0x380c;
const REG_VTS: u16 = 0x380e;
const MAX_EXPOSURE_MARGIN: u32 = 10;

// ---------------------------------------------------------------------------------------------
// Section pipeline.
// ---------------------------------------------------------------------------------------------

const FRAME_BYTES: usize = (WIDTH * HEIGHT) as usize;
/// Number of sections the frame buffer is split into. Measured with the demo processing (sum of
/// all pixels, ~1.6 ms of core 1 per frame), from the last pixel in memory to the frame processed:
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

const PROCESSING_CORE: Core = Core::Core1;
const PROCESSING_PRIORITY: u8 = 20;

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

static FRAME_BUF: AtomicPtr<u8> = AtomicPtr::new(ptr::null_mut());
static TIMER: AtomicPtr<sys::gptimer_t> = AtomicPtr::new(ptr::null_mut());
static PROCESSING_TASK: AtomicPtr<c_void> = AtomicPtr::new(ptr::null_mut());

/// Number of sections that are complete in memory since start (wrapping): section number `n`
/// (counting from 0) is frame `n / SECTIONS`, section `n % SECTIONS`.
static READY: AtomicU32 = AtomicU32::new(0);
/// Time (us, timer clock, low 32 bits) at which each section became complete.
static READY_AT: [AtomicU32; READY_SLOTS] = [const { AtomicU32::new(0) }; READY_SLOTS];

static FRAMES: AtomicU32 = AtomicU32::new(0);
static CSI_ERRORS: AtomicU32 = AtomicU32::new(0);
static CSI_ERROR_FLAGS: AtomicU32 = AtomicU32::new(0);

/// Schedule of the frame being received; only touched by the ISRs, inside `interrupt::free`.
struct Schedule {
    /// Timer count at the last frame-done interrupt.
    last_done: u64,
    /// Measured frame period in 1/16 us.
    period16: i64,
    /// Section number (as in READY) at which the frame being received starts.
    base: u32,
    /// Next section of the frame being received to be signalled by the timer.
    next_k: usize,
}

impl Schedule {
    /// Timer count at which section `k` of the frame being received is complete.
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
                let cfg = sys::gptimer_alarm_config_t {
                    alarm_count: at,
                    reload_count: 0,
                    flags: Default::default(),
                };
                unsafe { sys::gptimer_set_alarm_action(TIMER.load(SeqCst), &cfg) };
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

fn timer_now() -> u64 {
    let mut count = 0;
    unsafe { sys::gptimer_get_raw_count(TIMER.load(SeqCst), &mut count) };
    count
}

fn wake_processing() -> bool {
    let t = PROCESSING_TASK.load(SeqCst);
    if t.is_null() {
        return false;
    }
    unsafe { task::notify(t as sys::TaskHandle_t, NonZeroU32::new(1).unwrap()).1 }
}

/// CSI driver: buffer for the next frame (from the ISR, and once from esp_cam_ctlr_start).
unsafe extern "C" fn on_get_new_trans(
    _handle: sys::esp_cam_ctlr_handle_t,
    trans: *mut sys::esp_cam_ctlr_trans_t,
    _user_data: *mut c_void,
) -> bool {
    (*trans).buffer = FRAME_BUF.load(SeqCst) as *mut c_void;
    (*trans).buflen = FRAME_BYTES;
    false
}

/// CSI driver: the last row of a frame is in memory (the DMA already restarted on the same buffer).
unsafe extern "C" fn on_trans_finished(
    _handle: sys::esp_cam_ctlr_handle_t,
    _trans: *mut sys::esp_cam_ctlr_trans_t,
    _user_data: *mut c_void,
) -> bool {
    FRAMES.fetch_add(1, SeqCst);
    let now = timer_now();
    interrupt::free(|| {
        let s = &mut *SCHEDULE.0.get();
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
    });
    wake_processing()
}

/// GPTimer: a section of the frame being received is complete.
unsafe extern "C" fn on_alarm(
    _timer: sys::gptimer_handle_t,
    _edata: *const sys::gptimer_alarm_event_data_t,
    _user_ctx: *mut c_void,
) -> bool {
    let now = timer_now();
    interrupt::free(|| {
        let s = &mut *SCHEDULE.0.get();
        if s.next_k + 1 < SECTIONS {
            publish(
                s.base.wrapping_add(s.next_k as u32 + 1),
                s.ready_at(s.next_k),
            );
            s.next_k += 1;
            s.arm(now);
        }
    });
    wake_processing()
}

unsafe extern "C" fn on_error(
    _handle: sys::esp_cam_ctlr_handle_t,
    edata: *const sys::esp_cam_ctlr_error_event_data_t,
    _user_data: *mut c_void,
) -> bool {
    CSI_ERRORS.fetch_add(1, SeqCst);
    if !edata.is_null() {
        CSI_ERROR_FLAGS.fetch_or((*edata).csi_host_err_evts, SeqCst);
    }
    false
}

// ---------------------------------------------------------------------------------------------
// Processing task.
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

const PREVIEW_COLS: usize = 64;
const PREVIEW_ROWS: usize = 24;
static PREVIEW_WANTED: AtomicBool = AtomicBool::new(false);
static PREVIEW: Mutex<Option<[u8; PREVIEW_COLS * PREVIEW_ROWS]>> = Mutex::new(None);

const MSYNC_M2C: i32 = 1 << 3; // ESP_CACHE_MSYNC_FLAG_DIR_M2C: invalidate, next reads come from memory
const MSYNC_C2M_INVALIDATE: i32 = (1 << 2) | (1 << 0); // write back, then invalidate

fn msync(addr: *mut u8, len: usize, flags: i32) {
    let r = unsafe { sys::esp_cache_msync(addr as *mut c_void, len, flags as _) };
    debug_assert_eq!(r, sys::ESP_OK);
}

fn now_us() -> u32 {
    timer_now() as u32
}

/// Marker written into the last cache line of a processed section (see `VERIFY`).
fn marker(k: usize) -> [u8; CACHE_LINE] {
    core::array::from_fn(|i| (i as u8).wrapping_mul(29) ^ 0xa5 ^ k as u8)
}

fn read_line(p: *const u8) -> [u8; CACHE_LINE] {
    core::array::from_fn(|i| unsafe { ptr::read_volatile(p.add(i)) })
}

const PROCESS_WIDTH: usize = WIDTH as usize;
const PROCESS_ROWS: usize = 6;
/// Stack of the processing task: `FrameState` (with the ~9.6 KB `SobelRowBuffers`) lives on it.
const PROCESSING_STACK: usize = 32 * 1024;

/// Results accumulated over the sections of one frame.
struct FrameState {
    complete: bool,

    sobel_buffers: SobelRowBuffers<PROCESS_WIDTH>,

    want_preview: bool,
    preview: [u8; PREVIEW_COLS * PREVIEW_ROWS],
}

impl FrameState {
    fn start(&mut self) {
        self.complete = true;
        self.sobel_buffers.clear();
        self.want_preview = PREVIEW_WANTED.load(SeqCst);
    }

    /// The application's per-section work: here, sum of all pixels and preview sampling.
    fn process(&mut self, k: usize, pixels: &[u8]) {
        let mut out_mag = [0u8; PROCESS_WIDTH];
        self.sobel_buffers.reset_indices();
        for row in pixels
            .as_chunks::<PROCESS_WIDTH>()
            .0
            .iter()
            .take(PROCESS_ROWS)
        {
            self.sobel_buffers.push_row(row, &mut out_mag);
        }

        if self.want_preview {
            let base = k * SECTION_BYTES;
            for r in 0..PREVIEW_ROWS {
                let y = r * HEIGHT as usize / PREVIEW_ROWS + HEIGHT as usize / (2 * PREVIEW_ROWS);
                for c in 0..PREVIEW_COLS {
                    let x = c * WIDTH as usize / PREVIEW_COLS + WIDTH as usize / (2 * PREVIEW_COLS);
                    if let Some(&p) = (y * WIDTH as usize + x)
                        .checked_sub(base)
                        .and_then(|o| pixels.get(o))
                    {
                        self.preview[r * PREVIEW_COLS + c] = p;
                    }
                }
            }
        }
    }

    fn finish(&mut self) {
        PROCESSED.fetch_add(1, SeqCst);
        if self.want_preview {
            if let Ok(mut p) = PREVIEW.try_lock() {
                *p = Some(self.preview);
                PREVIEW_WANTED.store(false, SeqCst);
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
    let buf = FRAME_BUF.load(SeqCst);
    for k in 0..SECTIONS {
        let last_line = unsafe { buf.add((k + 1) * SECTION_BYTES - CACHE_LINE) };
        for (i, b) in marker(k).into_iter().enumerate() {
            unsafe { ptr::write_volatile(last_line.add(i), b) };
        }
        msync(last_line, CACHE_LINE, MSYNC_C2M_INVALIDATE);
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

    let section = unsafe { FRAME_BUF.load(SeqCst).add(k * SECTION_BYTES) };
    // Lines of this section may still be cached from the previous frame (or prefetched): drop them.
    msync(section, SECTION_BYTES, MSYNC_M2C);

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

    frame.process(k, unsafe {
        core::slice::from_raw_parts(section, SECTION_BYTES)
    });
    if EXTRA_WORK_US > 0 {
        while now_us().wrapping_sub(start) < EXTRA_WORK_US {}
    }

    if VERIFY {
        msync(section, CACHE_LINE, MSYNC_M2C);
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
}

fn processing_task() {
    PROCESSING_TASK.store(
        unsafe { sys::xTaskGetCurrentTaskHandle() } as *mut c_void,
        SeqCst,
    );
    let mut frame = FrameState {
        complete: false,
        sobel_buffers: SobelRowBuffers::new(),
        want_preview: false,
        preview: [0; PREVIEW_COLS * PREVIEW_ROWS],
    };
    // Next section to process (number as in READY, not wrapping); starts at the first frame boundary.
    let mut next: Option<u64> = None;
    loop {
        task::wait_notification(100);
        loop {
            let ready = READY.load(SeqCst);
            if ready == 0 {
                break;
            }
            let n = *next.get_or_insert((ready as u64).next_multiple_of(SECTIONS as u64));
            let ahead = ready.wrapping_sub(n as u32) as i32;
            if ahead <= 0 {
                break;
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
}

// ---------------------------------------------------------------------------------------------
// Sensor helpers.
// ---------------------------------------------------------------------------------------------

const fn cam_sensor_ioc(cmd: u32, len: u32) -> u32 {
    (cmd << sys::ESP_CAM_SENSOR_IOC_ID_SHIFT) | (len << sys::ESP_CAM_SENSOR_IOC_ARG_LEN_SHIFT)
}
const IOC_S_STREAM: u32 = cam_sensor_ioc(0x04, 4);
const IOC_S_REG: u32 = cam_sensor_ioc(0x07, 8);

struct Sensor(*mut sys::esp_cam_sensor_device_t);

impl Sensor {
    fn write(&self, reg: u16, val: u8) -> Result<(), EspError> {
        let mut r = sys::esp_cam_sensor_reg_val_t {
            regaddr: reg as u32,
            value: val as u32,
        };
        esp!(unsafe {
            sys::esp_cam_sensor_ioctl(self.0, IOC_S_REG, &mut r as *mut _ as *mut c_void)
        })
    }

    fn write16(&self, reg: u16, val: u16) -> Result<(), EspError> {
        self.write(reg, (val >> 8) as u8)?;
        self.write(reg + 1, val as u8)
    }

    fn set_exposure_lines(&self, lines: u32) -> Result<(), EspError> {
        let v = lines << 4;
        self.write(REG_EXPOSURE, (v >> 16) as u8 & 0x0f)?;
        self.write(REG_EXPOSURE + 1, (v >> 8) as u8)?;
        self.write(REG_EXPOSURE + 2, v as u8)
    }

    fn stream(&self, on: bool) -> Result<(), EspError> {
        let mut v: i32 = on as i32;
        esp!(unsafe {
            sys::esp_cam_sensor_ioctl(self.0, IOC_S_STREAM, &mut v as *mut _ as *mut c_void)
        })
    }
}

fn main() {
    sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();
    if let Err(e) = run() {
        log::error!("camera failed: {e}");
    }
    loop {
        std::thread::sleep(Duration::from_secs(1));
    }
}

fn run() -> Result<(), EspError> {
    // ---- Frame buffer (first, while internal RAM is not fragmented) ---------------------------
    let caps = sys::MALLOC_CAP_INTERNAL | sys::MALLOC_CAP_DMA | sys::MALLOC_CAP_CACHE_ALIGNED;
    let largest = || unsafe {
        sys::heap_caps_get_largest_free_block(sys::MALLOC_CAP_INTERNAL | sys::MALLOC_CAP_DMA)
    };
    let before = largest();
    let buf = unsafe { sys::heap_caps_calloc(1, FRAME_BYTES, caps) } as *mut u8;
    if buf.is_null() {
        log::error!("cannot allocate the {FRAME_BYTES}-byte frame buffer in internal RAM (largest block {before})");
        return Err(EspError::from_infallible::<{ sys::ESP_ERR_NO_MEM }>());
    }
    FRAME_BUF.store(buf, SeqCst);
    log::info!(
        "frame buffer {buf:p} in internal RAM ({FRAME_BYTES} B; largest free block was {before} B, now {} B)",
        largest()
    );

    // ---- MIPI PHY power ---------------------------------------------------------------------
    let mut ldo: sys::esp_ldo_channel_handle_t = ptr::null_mut();
    let ldo_cfg = sys::esp_ldo_channel_config_t {
        chan_id: MIPI_PHY_LDO_CHAN,
        voltage_mv: MIPI_PHY_LDO_MV,
        ..Default::default()
    };
    esp!(unsafe { sys::esp_ldo_acquire_channel(&ldo_cfg, &mut ldo) })?;

    // ---- SCCB -------------------------------------------------------------------------------
    let mut i2c_cfg = sys::i2c_master_bus_config_t {
        i2c_port: 0,
        sda_io_num: SCCB_SDA_GPIO,
        scl_io_num: SCCB_SCL_GPIO,
        glitch_ignore_cnt: 7,
        ..Default::default()
    };
    i2c_cfg.__bindgen_anon_1.clk_source = sys::soc_periph_i2c_clk_src_t_I2C_CLK_SRC_DEFAULT;
    i2c_cfg.flags.set_enable_internal_pullup(1);
    let mut i2c_bus: sys::i2c_master_bus_handle_t = ptr::null_mut();
    esp!(unsafe { sys::i2c_new_master_bus(&i2c_cfg, &mut i2c_bus) })?;

    let addr = SCCB_CANDIDATE_ADDRS
        .iter()
        .copied()
        .find(|&a| unsafe { sys::i2c_master_probe(i2c_bus, a, 50) } == sys::ESP_OK)
        .ok_or_else(|| {
            log::error!(
                "no OV9281 ACK on SDA=GPIO{SCCB_SDA_GPIO} SCL=GPIO{SCCB_SCL_GPIO} at any of {:02x?}",
                SCCB_CANDIDATE_ADDRS
            );
            EspError::from_infallible::<{ sys::ESP_ERR_NOT_FOUND }>()
        })?;
    log::info!("SCCB device found at 0x{addr:02x}");

    let sccb_cfg = sys::sccb_i2c_config_t {
        dev_addr_length: sys::i2c_addr_bit_len_t_I2C_ADDR_BIT_LEN_7,
        device_address: addr,
        scl_speed_hz: SCCB_FREQ_HZ,
        ..Default::default()
    };
    let mut sccb: sys::esp_sccb_io_handle_t = ptr::null_mut();
    esp!(unsafe { sys::sccb_new_i2c_io(i2c_bus, &sccb_cfg, &mut sccb) })?;

    // ---- Sensor -----------------------------------------------------------------------------
    let mut sensor_cfg = sys::esp_cam_sensor_config_t {
        sccb_handle: sccb,
        reset_pin: SENSOR_RESET_GPIO,
        pwdn_pin: SENSOR_PWDN_GPIO,
        xclk_pin: SENSOR_XCLK_GPIO,
        xclk_freq_hz: 24_000_000,
        sensor_port: sys::esp_cam_sensor_port_t_ESP_CAM_SENSOR_MIPI_CSI,
    };
    let dev = unsafe { sys::ov9281_detect(&mut sensor_cfg) };
    if dev.is_null() {
        log::error!("ov9281_detect failed (wrong chip ID or SCCB error)");
        return Err(EspError::from_infallible::<{ sys::ESP_ERR_NOT_FOUND }>());
    }
    let sensor = Sensor(dev);

    let mut fa: sys::esp_cam_sensor_format_array_t = Default::default();
    esp!(unsafe { sys::esp_cam_sensor_query_format(dev, &mut fa) })?;
    let formats = unsafe { core::slice::from_raw_parts(fa.format_array, fa.count as usize) };
    let fmt = formats
        .iter()
        .find(|f| unsafe { CStr::from_ptr(f.name) }.to_bytes() == BASE_FORMAT.as_bytes())
        .ok_or_else(|| {
            log::error!(
                "format {BASE_FORMAT} not compiled into the driver (check sdkconfig.defaults)"
            );
            EspError::from_infallible::<{ sys::ESP_ERR_NOT_SUPPORTED }>()
        })?;

    // Base table (binned 640x400; it ends by starting the stream), then our timing in standby.
    esp!(unsafe { sys::esp_cam_sensor_set_format(dev, fmt) })?;
    sensor.write(REG_MODE_SELECT, 0)?;
    sensor.write16(REG_HTS, HTS)?;
    sensor.write16(REG_VTS, VTS)?;
    let exposure = EXPOSURE_LINES.min(VTS as u32 - MAX_EXPOSURE_MARGIN);
    sensor.set_exposure_lines(exposure)?;
    sensor.write(REG_GAIN, GAIN)?;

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

    // ---- Section timer (1 MHz, also the time base of the pipeline) ----------------------------
    let timer_cfg = sys::gptimer_config_t {
        clk_src: sys::soc_periph_gptimer_clk_src_t_GPTIMER_CLK_SRC_DEFAULT,
        direction: sys::gptimer_count_direction_t_GPTIMER_COUNT_UP,
        resolution_hz: 1_000_000,
        intr_priority: 0,
        flags: Default::default(),
    };
    let mut timer: sys::gptimer_handle_t = ptr::null_mut();
    esp!(unsafe { sys::gptimer_new_timer(&timer_cfg, &mut timer) })?;
    TIMER.store(timer, SeqCst);
    let timer_cbs = sys::gptimer_event_callbacks_t {
        on_alarm: Some(on_alarm),
    };
    esp!(unsafe { sys::gptimer_register_event_callbacks(timer, &timer_cbs, ptr::null_mut()) })?;
    esp!(unsafe { sys::gptimer_enable(timer) })?;
    esp!(unsafe { sys::gptimer_start(timer) })?;

    // ---- Processing task on the other core ---------------------------------------------------
    ThreadSpawnConfiguration {
        name: Some(c"pipeline"),
        stack_size: PROCESSING_STACK,
        priority: PROCESSING_PRIORITY,
        pin_to_core: Some(PROCESSING_CORE),
        ..Default::default()
    }
    .set()?;
    std::thread::Builder::new()
        .stack_size(PROCESSING_STACK)
        .spawn(processing_task)
        .expect("cannot spawn the processing task");
    ThreadSpawnConfiguration::default().set()?;
    while PROCESSING_TASK.load(SeqCst).is_null() {
        std::thread::sleep(Duration::from_millis(1));
    }

    // ---- CSI receiver + ISP bypass ------------------------------------------------------------
    let mipi = unsafe { fmt.__bindgen_anon_1.mipi_info };
    let mut csi_cfg = sys::esp_cam_ctlr_csi_config_t {
        ctlr_id: 0,
        clk_src: 0,
        h_res: WIDTH,
        v_res: HEIGHT,
        data_lane_num: mipi.lane_num as u8,
        // Same convention as Espressif's esp_video: the driver's `mipi_clk` is the lane rate.
        lane_bit_rate_mbps: (mipi.mipi_clk / 1_000_000) as i32,
        input_data_color_type: sys::cam_ctlr_color_t_CAM_CTLR_COLOR_RAW8,
        output_data_color_type: sys::cam_ctlr_color_t_CAM_CTLR_COLOR_RAW8,
        data_type: Default::default(),
        queue_items: 1,
        __bindgen_anon_1: Default::default(),
    };
    csi_cfg.__bindgen_anon_1.set_byte_swap_en(0);
    let mut cam: sys::esp_cam_ctlr_handle_t = ptr::null_mut();
    esp!(unsafe { sys::esp_cam_new_csi_ctlr(&csi_cfg, &mut cam) })?;
    let cbs = sys::esp_cam_ctlr_evt_cbs_t {
        on_get_new_trans: Some(on_get_new_trans),
        on_trans_finished: Some(on_trans_finished),
        on_error: Some(on_error),
    };
    esp!(unsafe { sys::esp_cam_ctlr_register_event_callbacks(cam, &cbs, ptr::null_mut()) })?;
    esp!(unsafe { sys::esp_cam_ctlr_enable(cam) })?;

    let mut isp_cfg = sys::esp_isp_processor_cfg_t {
        clk_hz: ISP_CLK_HZ,
        input_data_source: sys::isp_input_data_source_t_ISP_INPUT_DATA_SOURCE_CSI,
        input_data_color_type: sys::isp_color_t_ISP_COLOR_RAW8,
        output_data_color_type: sys::isp_color_t_ISP_COLOR_RAW8,
        has_line_start_packet: mipi.line_sync_en,
        has_line_end_packet: mipi.line_sync_en,
        h_res: WIDTH,
        v_res: HEIGHT,
        ..Default::default()
    };
    // Bypass: the processor is only created (that configures the ISP input stage), not enabled;
    // esp_isp_enable() rejects a bypassed processor.
    isp_cfg.flags.set_bypass_isp(1);
    let mut isp: sys::isp_proc_handle_t = ptr::null_mut();
    esp!(unsafe { sys::esp_isp_new_processor(&isp_cfg, &mut isp) })?;

    // ---- Stream -----------------------------------------------------------------------------
    esp!(unsafe { sys::esp_cam_ctlr_start(cam) })?;
    sensor.stream(true)?;

    report_loop()
}

/// Once a second: frame rate, processing results, pipeline health and latency.
fn report_loop() -> ! {
    let mut reports = 0u32;
    let (mut total_incomplete, mut total_skipped, mut total_early, mut total_torn) = (0, 0, 0, 0);
    let mut window_start = Instant::now();
    let mut window_frames = FRAMES.load(SeqCst);
    loop {
        std::thread::sleep(REPORT_EVERY.saturating_sub(window_start.elapsed()));
        let now = Instant::now();
        let frames = FRAMES.load(SeqCst);
        let elapsed_us = (now - window_start).as_micros() as f32;
        let fps = (frames - window_frames) as f32 * 1e6 / elapsed_us;
        let processed = PROCESSED.swap(0, SeqCst);
        let incomplete = INCOMPLETE.swap(0, SeqCst);
        let skipped = SKIPPED.swap(0, SeqCst);
        let early = EARLY.swap(0, SeqCst);
        let torn = TORN.swap(0, SeqCst);
        let latency_n = LATENCY_N.swap(0, SeqCst).max(1);
        let latency_avg = LATENCY_SUM.swap(0, SeqCst) / latency_n;
        let frame_latency_avg =
            FRAME_LATENCY_SUM.swap(0, SeqCst) / FRAME_LATENCY_N.swap(0, SeqCst).max(1);
        let busy = BUSY_US.swap(0, SeqCst) as f32 / elapsed_us * 100.0;
        (total_incomplete, total_skipped, total_early, total_torn) = (
            total_incomplete + incomplete,
            total_skipped + skipped,
            total_early + early,
            total_torn + torn,
        );
        log::info!(
            "{fps:6.1} fps | processed {processed}, dropped {incomplete} ({total_incomplete})) | \
             sections skipped {skipped} ({total_skipped}), early {early} ({total_early}), torn {torn} ({total_torn}) | \
             latency us: wake max {}, section avg {latency_avg} max {}, frame avg {frame_latency_avg} max {} | \
             load {busy:.1}% | CSI errors {} (0x{:x})",
            WAKE_MAX.swap(0, SeqCst),
            LATENCY_MAX.swap(0, SeqCst),
            FRAME_LATENCY_MAX.swap(0, SeqCst),
            CSI_ERRORS.load(SeqCst),
            CSI_ERROR_FLAGS.load(SeqCst)
        );
        window_start = now;
        window_frames = frames;

        reports += 1;
        if reports % PREVIEW_EVERY_REPORTS == 0 {
            PREVIEW_WANTED.store(true, SeqCst);
        }
        if let Some(p) = PREVIEW.lock().unwrap().deref_mut().take() {
            print_preview(&p);
        }
    }
}

/// Low-resolution ASCII rendering of the frame, for checking focus/exposure over a serial console.
fn print_preview(samples: &[u8; PREVIEW_COLS * PREVIEW_ROWS]) {
    const RAMP: &[u8] = b" .:-=+*#%@";
    let mut out = String::with_capacity((PREVIEW_COLS + 1) * PREVIEW_ROWS + 1);
    out.push('\n');
    for row in samples.chunks(PREVIEW_COLS) {
        out.extend(
            row.iter()
                .map(|&p| RAMP[p as usize * (RAMP.len() - 1) / 255] as char),
        );
        out.push('\n');
    }
    log::info!("preview:{out}");
}

pub struct SobelRowBuffers<const W: usize> {
    // 3 rolling input rows (e.g., y-1, y, y+1)
    rows: [[u8; W]; 3],
    // Precomputed 1D horizontal smooth [1, 2, 1] for each of the 3 rows
    h_smooth: [[u16; W]; 3],
    // Precomputed 1D horizontal diff [-1, 0, 1] for each of the 3 rows
    h_diff: [[i16; W]; 3],
    // Ring indices mapping logical (-1, 0, +1) -> physical slot (0..2)
    idx_prev: usize,
    idx_curr: usize,
    idx_next: usize,
    rows_loaded: usize,
}

impl<const W: usize> SobelRowBuffers<W> {
    pub const fn new() -> Self {
        Self {
            rows: [[0; W]; 3],
            h_smooth: [[0; W]; 3],
            h_diff: [[0; W]; 3],
            idx_prev: 0,
            idx_curr: 1,
            idx_next: 2,
            rows_loaded: 0,
        }
    }

    pub fn reset_indices(&mut self) {
        self.idx_prev = 0;
        self.idx_curr = 1;
        self.idx_next = 2;
        self.rows_loaded = 0;
    }

    pub fn clear(&mut self) {
        for l in self.rows.iter_mut() {
            l.fill(0);
        }
        for l in self.h_smooth.iter_mut() {
            l.fill(0);
        }
        for l in self.h_diff.iter_mut() {
            l.fill(0);
        }
        self.reset_indices();
    }

    #[inline]
    fn compute_1d_row(src: &[u8; W], smooth: &mut [u16; W], diff: &mut [i16; W]) {
        smooth[0] = (src[0] as u16) * 4;
        diff[0] = 0;

        for x in 1..W.saturating_sub(1) {
            let left = src[x - 1] as i16;
            let mid = src[x] as u16;
            let right = src[x + 1] as i16;

            smooth[x] = (left as u16) + 2 * mid + (right as u16);
            diff[x] = right - left;
        }

        if W > 1 {
            smooth[W - 1] = (src[W - 1] as u16) * 4;
            diff[W - 1] = 0;
        }
    }

    /// Push the next raw grayscale row of width `W`.
    /// Once at least 3 rows have been pushed, writes the Sobel magnitude for the
    /// middle row (`idx_curr`) into `out_mag` and returns `true`.
    pub fn push_row(&mut self, incoming: &[u8; W], out_mag: &mut [u8; W]) -> bool {
        // Rotate ring slots: old `prev` becomes new `next`
        let slot = self.idx_prev;
        self.rows[slot].copy_from_slice(incoming);
        Self::compute_1d_row(
            &self.rows[slot],
            &mut self.h_smooth[slot],
            &mut self.h_diff[slot],
        );

        self.idx_prev = self.idx_curr;
        self.idx_curr = self.idx_next;
        self.idx_next = slot;
        self.rows_loaded += 1;

        if self.rows_loaded < 3 {
            return false;
        }

        let p = self.idx_prev;
        let c = self.idx_curr;
        let n = self.idx_next;

        out_mag[0] = 0;
        for x in 1..W.saturating_sub(1) {
            // Sobel Gx = dx(y-1) + 2*dx(y) + dx(y+1)
            let gx: i32 = (self.h_diff[p][x] as i32)
                + 2 * (self.h_diff[c][x] as i32)
                + (self.h_diff[n][x] as i32);

            // Sobel Gy = sx(y+1) - sx(y-1)
            let gy: i32 = (self.h_smooth[n][x] as i32) - (self.h_smooth[p][x] as i32);

            // L1 approximation scaled down by 4 to fit u8 cleanly
            let mag = (gx.unsigned_abs() + gy.unsigned_abs()) >> 2;
            out_mag[x] = mag.min(255) as u8;
        }
        if W > 1 {
            out_mag[W - 1] = 0;
        }

        true
    }
}
