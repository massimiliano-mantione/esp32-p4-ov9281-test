//! OV9281 (1 MP global-shutter mono sensor, MIPI CSI-2) on ESP32-P4:
//! 640x400 with 2x2 binning (whole 1280x800 array, no crop) at the highest stable frame rate.
//!
//! Pipeline (no ISP processing: the ISP is only created, in bypass mode):
//!   OV9281 --(2-lane MIPI CSI, RAW8)--> CSI controller --> DMA --> ring of PSRAM frame buffers
//!
//! Sensor mode, as measured on this board (see `src/bin/ov9281_experiments.rs`):
//!   - The esp_cam_sensor "640x400" table reads the full 1296x816 window and sums row pairs
//!     (signal x2, noise x sqrt 2) and averages column pairs (0x3821 bit 0, noise / sqrt 2):
//!     true 2x2 binning, 2x the SNR of full resolution.
//!   - Line time is fixed at HTS 728 (9.1 us): every shorter HTS corrupts or kills the stream.
//!   - Frame length VTS >= 471 lines gives valid images (VTS 470 is corrupted, <= 460 is black),
//!     independently of exposure; exposure can be up to VTS - 10 lines without slowing frames.
//!   The esp_cam_sensor table ships VTS 1096 (100 fps); this program overrides it.

use core::ffi::{c_void, CStr};
use core::num::NonZeroU32;
use core::ptr;
use core::sync::atomic::{AtomicPtr, AtomicU32, AtomicUsize, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use esp_idf_svc::hal::interrupt;
use esp_idf_svc::hal::task::notification::{Notification, Notifier};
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

const REPORT_EVERY: Duration = Duration::from_secs(1);
const PREVIEW_EVERY_REPORTS: u32 = 10;

// ---------------------------------------------------------------------------------------------
// Frame ring shared with the CSI ISR callbacks.
// ---------------------------------------------------------------------------------------------

/// One buffer being filled, the latest complete one, up to two held by the application, one spare:
/// the ISR always finds a free buffer, so every frame is captured and none is overwritten while
/// the application reads it.
const RING: usize = 5;
const NONE: usize = usize::MAX;

static BUFS: [AtomicPtr<u8>; RING] = [const { AtomicPtr::new(ptr::null_mut()) }; RING];
static BUF_LEN: AtomicUsize = AtomicUsize::new(0);
static FILLING: AtomicUsize = AtomicUsize::new(NONE);
static LATEST: AtomicUsize = AtomicUsize::new(NONE);
static HELD: AtomicU32 = AtomicU32::new(0); // bitmask of buffers held by the application
static SEQ: [AtomicU32; RING] = [const { AtomicU32::new(0) }; RING];
static FRAMES: AtomicU32 = AtomicU32::new(0);
static CSI_ERRORS: AtomicU32 = AtomicU32::new(0);
static CSI_ERROR_FLAGS: AtomicU32 = AtomicU32::new(0);
static NOTIFIER: AtomicPtr<Notifier> = AtomicPtr::new(ptr::null_mut());

/// Called by the driver (from the ISR, and once from esp_cam_ctlr_start) for the next buffer.
unsafe extern "C" fn on_get_new_trans(
    _handle: sys::esp_cam_ctlr_handle_t,
    trans: *mut sys::esp_cam_ctlr_trans_t,
    _user_data: *mut c_void,
) -> bool {
    let cur = FILLING.load(Ordering::SeqCst); // buffer that just completed (or NONE at start)
    let latest = LATEST.load(Ordering::SeqCst);
    let held = HELD.load(Ordering::SeqCst);
    if let Some(i) = (0..RING).find(|&i| i != cur && i != latest && held & (1 << i) == 0) {
        FILLING.store(i, Ordering::SeqCst);
        (*trans).buffer = BUFS[i].load(Ordering::SeqCst) as *mut c_void;
        (*trans).buflen = BUF_LEN.load(Ordering::SeqCst);
    }
    // else: leave trans empty, the driver falls back to its internal backup buffer.
    false
}

unsafe extern "C" fn on_trans_finished(
    _handle: sys::esp_cam_ctlr_handle_t,
    trans: *mut sys::esp_cam_ctlr_trans_t,
    _user_data: *mut c_void,
) -> bool {
    let buf = (*trans).buffer as *mut u8;
    let n = FRAMES.fetch_add(1, Ordering::SeqCst) + 1;
    if let Some(i) = (0..RING).find(|&i| BUFS[i].load(Ordering::SeqCst) == buf) {
        SEQ[i].store(n, Ordering::SeqCst);
        LATEST.store(i, Ordering::SeqCst);
    }
    let notifier = NOTIFIER.load(Ordering::SeqCst);
    if !notifier.is_null() {
        let (_, woken) = (*notifier).notify(NonZeroU32::new(1).unwrap());
        return woken;
    }
    false
}

unsafe extern "C" fn on_error(
    _handle: sys::esp_cam_ctlr_handle_t,
    edata: *const sys::esp_cam_ctlr_error_event_data_t,
    _user_data: *mut c_void,
) -> bool {
    CSI_ERRORS.fetch_add(1, Ordering::Relaxed);
    if !edata.is_null() {
        CSI_ERROR_FLAGS.fetch_or((*edata).csi_host_err_evts, Ordering::Relaxed);
    }
    false
}

/// A complete frame, held by the application until dropped.
struct Frame {
    index: usize,
    seq: u32,
}

impl Frame {
    /// Take the latest complete frame (the ISR will not reuse its buffer until it is dropped).
    fn latest() -> Option<Self> {
        interrupt::free(|| {
            let l = LATEST.load(Ordering::SeqCst);
            if l == NONE {
                return None;
            }
            HELD.fetch_or(1 << l, Ordering::SeqCst);
            Some(Frame { index: l, seq: SEQ[l].load(Ordering::SeqCst) })
        })
    }

    fn pixels(&self) -> &[u8] {
        // The driver invalidated the cache for this buffer when the DMA completed.
        unsafe { core::slice::from_raw_parts(BUFS[self.index].load(Ordering::SeqCst), (WIDTH * HEIGHT) as usize) }
    }
}

impl Drop for Frame {
    fn drop(&mut self) {
        HELD.fetch_and(!(1 << self.index), Ordering::SeqCst);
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
        let mut r = sys::esp_cam_sensor_reg_val_t { regaddr: reg as u32, value: val as u32 };
        esp!(unsafe { sys::esp_cam_sensor_ioctl(self.0, IOC_S_REG, &mut r as *mut _ as *mut c_void) })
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
        esp!(unsafe { sys::esp_cam_sensor_ioctl(self.0, IOC_S_STREAM, &mut v as *mut _ as *mut c_void) })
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
            log::error!("format {BASE_FORMAT} not compiled into the driver (check sdkconfig.defaults)");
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
    log::info!(
        "{WIDTH}x{HEIGHT} 2x2 binned, HTS {HTS} VTS {VTS}: line {line_us:.2} us, frame {:.3} ms ({:.1} fps), \
         exposure {exposure} lines ({:.2} ms), gain 0x{GAIN:02x}",
        line_us * VTS as f32 / 1000.0,
        1e6 / (line_us * VTS as f32),
        line_us * exposure as f32 / 1000.0
    );

    // ---- Frame ring ---------------------------------------------------------------------------
    // Cache-line aligned start and length: the driver does cache maintenance on whole buffers
    // from its ISR and asserts on misalignment.
    let caps = sys::MALLOC_CAP_SPIRAM | sys::MALLOC_CAP_DMA | sys::MALLOC_CAP_CACHE_ALIGNED;
    let line = sys::CONFIG_CACHE_L2_CACHE_LINE_SIZE as usize;
    let len = ((WIDTH * HEIGHT) as usize).div_ceil(line) * line;
    for b in &BUFS {
        let p = unsafe { sys::heap_caps_calloc(1, len, caps) } as *mut u8;
        if p.is_null() {
            log::error!("cannot allocate frame buffers in PSRAM");
            return Err(EspError::from_infallible::<{ sys::ESP_ERR_NO_MEM }>());
        }
        b.store(p, Ordering::SeqCst);
    }
    BUF_LEN.store(len, Ordering::SeqCst);

    let notification = Notification::new();
    // The notifier must outlive the ISR callbacks: leak it (it lives as long as the program).
    NOTIFIER.store(Arc::into_raw(notification.notifier()) as *mut Notifier, Ordering::SeqCst);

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

    // Per-frame health check: a frame whose mean differs by more than 25% of the signal (and more
    // than 4 DN) from a running reference of good frames is counted as bad. Meant for a static scene.
    let mut last_seq = 0;
    let mut reference: Option<f32> = None;
    let (mut checked, mut bad, mut mean_sum) = (0u32, 0u32, 0f32);
    let (mut total_checked, mut total_bad) = (0u64, 0u64);
    let mut reports = 0u32;
    let mut window_start = Instant::now();
    let mut window_frames = FRAMES.load(Ordering::SeqCst);

    loop {
        notification.wait(100);
        if let Some(frame) = Frame::latest() {
            if frame.seq != last_seq {
                last_seq = frame.seq;
                let px = frame.pixels();
                let (sum, n) = px.iter().step_by(97).fold((0u32, 0u32), |(s, n), &p| (s + p as u32, n + 1));
                let mean = sum as f32 / n as f32;
                match reference {
                    Some(r) if (mean - r).abs() > (0.25 * (r - 16.0)).max(4.0) => bad += 1,
                    // Good frame: track slow scene changes.
                    Some(r) => reference = Some(0.9 * r + 0.1 * mean),
                    None => reference = Some(mean),
                }
                checked += 1;
                mean_sum += mean;
            }
        }

        // Sample time and frame count together, and start the next window from that same instant,
        // so the time spent logging below is not lost from the frame-rate measurement.
        let now = Instant::now();
        if now - window_start >= REPORT_EVERY {
            let frames = FRAMES.load(Ordering::SeqCst);
            let fps = (frames - window_frames) as f32 / (now - window_start).as_secs_f32();
            total_checked += checked as u64;
            total_bad += bad as u64;
            log::info!(
                "{fps:6.1} fps | frames {frames} | checked {checked} (bad {bad}, total bad {total_bad}/{total_checked}) | \
                 mean {:.1} | CSI errors {} (0x{:x})",
                mean_sum / checked.max(1) as f32,
                CSI_ERRORS.load(Ordering::Relaxed),
                CSI_ERROR_FLAGS.load(Ordering::Relaxed)
            );
            reports += 1;
            if reports % PREVIEW_EVERY_REPORTS == 0 {
                if let Some(frame) = Frame::latest() {
                    print_preview(frame.pixels(), WIDTH as usize, HEIGHT as usize);
                }
            }
            (checked, bad, mean_sum) = (0, 0, 0.0);
            window_start = now;
            window_frames = frames;
        }
    }
}

/// Low-resolution ASCII rendering of the frame, for checking focus/exposure over a serial console.
fn print_preview(frame: &[u8], width: usize, height: usize) {
    const COLS: usize = 64;
    const ROWS: usize = 24;
    const RAMP: &[u8] = b" .:-=+*#%@";
    let mut out = String::with_capacity((COLS + 1) * ROWS + 1);
    out.push('\n');
    for r in 0..ROWS {
        let y = r * height / ROWS + height / (2 * ROWS);
        for c in 0..COLS {
            let x = c * width / COLS + width / (2 * COLS);
            let p = frame[y * width + x] as usize;
            out.push(RAMP[p * (RAMP.len() - 1) / 255] as char);
        }
        out.push('\n');
    }
    log::info!("preview:{out}");
}
