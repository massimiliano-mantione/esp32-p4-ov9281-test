//! OV9281 on ESP32-P4: measurement harness used to characterise binning and the frame-rate limits.
//! Run with `cargo run --release --bin ov9281_experiments`; results are the `RESULT` log lines.
//!
//! Pipeline:
//!   OV9281 --(2-lane MIPI CSI, RAW8)--> CSI controller --> ISP (bypassed) --> DMA --> PSRAM ring buffers
//!
//! The sensor is driven by Espressif's `esp_cam_sensor` component (`ov9281_detect` and its
//! built-in register tables); on top of a base table this program overrides individual registers
//! (timing, binning bits, exposure, gain) and measures, for each configuration:
//!   - the real sensor frame rate (frames counted in the CSI DMA interrupt),
//!   - CSI errors,
//!   - the mean level and the temporal noise (std of the difference of two consecutive frames,
//!     divided by sqrt 2) over the same central part of the field of view.
//! Averaging N pixels divides temporal noise by sqrt(N); skipping does not change it.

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
// Sensor registers.
// ---------------------------------------------------------------------------------------------

const REG_MODE_SELECT: u16 = 0x0100;
const REG_EXPOSURE: u16 = 0x3500; // 20 bits, in 1/16 line units, 0x3500..0x3502
const REG_GAIN: u16 = 0x3509;
const REG_HTS: u16 = 0x380c; // 16 bits; line length = 2 * HTS pixel clocks
const REG_VTS: u16 = 0x380e; // 16 bits; frame length in lines
const REG_FORMAT1: u16 = 0x3820;
const REG_FORMAT2: u16 = 0x3821;
const REG_X_INC: u16 = 0x3814;
const REG_Y_INC: u16 = 0x3815;

/// Same gain in every test, so levels and noise are comparable.
const TEST_GAIN: u8 = 0x80;

const FMT_720P: &str = "MIPI_2lane_24Minput_RAW8_1280x720_50fps";
const FMT_400P: &str = "MIPI_2lane_24Minput_RAW8_640x400_100fps";

// ---------------------------------------------------------------------------------------------
// Frame ring shared with the CSI ISR callbacks.
// ---------------------------------------------------------------------------------------------

/// 5 buffers: one being filled, the latest complete one, two held by the application, one spare,
/// so the ISR always finds a free buffer and never overwrites the latest or a held frame.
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

fn reset_ring() {
    interrupt::free(|| {
        FILLING.store(NONE, Ordering::SeqCst);
        LATEST.store(NONE, Ordering::SeqCst);
        HELD.store(0, Ordering::SeqCst);
        FRAMES.store(0, Ordering::SeqCst);
        CSI_ERRORS.store(0, Ordering::SeqCst);
        CSI_ERROR_FLAGS.store(0, Ordering::SeqCst);
        for s in &SEQ {
            s.store(0, Ordering::SeqCst);
        }
    });
}

/// Called by the driver (from the ISR, and once from esp_cam_ctlr_start) for the next buffer.
unsafe extern "C" fn on_get_new_trans(
    _handle: sys::esp_cam_ctlr_handle_t,
    trans: *mut sys::esp_cam_ctlr_trans_t,
    _user_data: *mut c_void,
) -> bool {
    let cur = FILLING.load(Ordering::SeqCst); // buffer that just completed (or NONE at start)
    let latest = LATEST.load(Ordering::SeqCst);
    let held = HELD.load(Ordering::SeqCst);
    let free = |i: usize| i != cur && i != latest && held & (1 << i) == 0;
    if let Some(i) = (0..RING).find(|&i| free(i)) {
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

/// Take the latest complete frame for reading: (buffer index, frame sequence number).
fn claim_latest() -> Option<(usize, u32)> {
    interrupt::free(|| {
        let l = LATEST.load(Ordering::SeqCst);
        if l == NONE {
            return None;
        }
        HELD.fetch_or(1 << l, Ordering::SeqCst);
        Some((l, SEQ[l].load(Ordering::SeqCst)))
    })
}

fn release(i: usize) {
    HELD.fetch_and(!(1 << i), Ordering::SeqCst);
}

// ---------------------------------------------------------------------------------------------
// Sensor helpers.
// ---------------------------------------------------------------------------------------------

const fn cam_sensor_ioc(cmd: u32, len: u32) -> u32 {
    (cmd << sys::ESP_CAM_SENSOR_IOC_ID_SHIFT) | (len << sys::ESP_CAM_SENSOR_IOC_ARG_LEN_SHIFT)
}
const IOC_S_STREAM: u32 = cam_sensor_ioc(0x04, 4);
const IOC_S_REG: u32 = cam_sensor_ioc(0x07, 8);
const IOC_G_REG: u32 = cam_sensor_ioc(0x08, 8);

struct Sensor(*mut sys::esp_cam_sensor_device_t);

impl Sensor {
    fn write(&self, reg: u16, val: u8) -> Result<(), EspError> {
        let mut r = sys::esp_cam_sensor_reg_val_t { regaddr: reg as u32, value: val as u32 };
        esp!(unsafe { sys::esp_cam_sensor_ioctl(self.0, IOC_S_REG, &mut r as *mut _ as *mut c_void) })
    }

    fn read(&self, reg: u16) -> Result<u8, EspError> {
        let mut r = sys::esp_cam_sensor_reg_val_t { regaddr: reg as u32, value: 0 };
        esp!(unsafe { sys::esp_cam_sensor_ioctl(self.0, IOC_G_REG, &mut r as *mut _ as *mut c_void) })?;
        Ok(r.value as u8)
    }

    fn write16(&self, reg: u16, val: u16) -> Result<(), EspError> {
        self.write(reg, (val >> 8) as u8)?;
        self.write(reg + 1, val as u8)
    }

    fn read16(&self, reg: u16) -> Result<u16, EspError> {
        Ok(((self.read(reg)? as u16) << 8) | self.read(reg + 1)? as u16)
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

// ---------------------------------------------------------------------------------------------
// Test configurations.
// ---------------------------------------------------------------------------------------------

struct TestCfg {
    name: &'static str,
    base: &'static str,
    width: u32,
    height: u32,
    /// Register overrides applied (in standby) after the base table.
    regs: Vec<(u16, u8)>,
    hts: Option<u16>,
    vts: Option<u16>,
    exposure_lines: u32,
}

struct Measurement {
    fps: f32,
    csi_errors: u32,
    csi_error_flags: u32,
    mean: f32,
    noise: f32,
    ok: bool,
}

/// Central half (in each axis) of the full field of view, expressed in the coordinates of a mode.
fn roi(cfg: &TestCfg) -> (usize, usize, usize, usize) {
    if cfg.width == 1280 && cfg.height == 720 {
        // 720p is the full width and rows 40..760 of the 800-row array.
        (320, 960, 200 - 40, 600 - 40)
    } else {
        let (w, h) = (cfg.width as usize, cfg.height as usize);
        (w / 4, 3 * w / 4, h / 4, 3 * h / 4)
    }
}

fn stats(a: &[u8], b: &[u8], width: usize, (x0, x1, y0, y1): (usize, usize, usize, usize)) -> (f32, f32) {
    let (mut sum, mut dsum, mut dsq, mut n) = (0u64, 0i64, 0u64, 0u64);
    for y in y0..y1 {
        let ra = &a[y * width + x0..y * width + x1];
        let rb = &b[y * width + x0..y * width + x1];
        for (&pa, &pb) in ra.iter().zip(rb) {
            let d = pa as i64 - pb as i64;
            sum += pa as u64;
            dsum += d;
            dsq += (d * d) as u64;
            n += 1;
        }
    }
    let n_f = n as f64;
    let dmean = dsum as f64 / n_f;
    let dvar = dsq as f64 / n_f - dmean * dmean;
    ((sum as f64 / n_f) as f32, (dvar.max(0.0).sqrt() / core::f64::consts::SQRT_2) as f32)
}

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

// ---------------------------------------------------------------------------------------------

struct Rig {
    sensor: Sensor,
    formats: &'static [sys::esp_cam_sensor_format_t],
    notification: Notification,
}

impl Rig {
    fn init() -> Result<Self, EspError> {
        let mut ldo: sys::esp_ldo_channel_handle_t = ptr::null_mut();
        let ldo_cfg = sys::esp_ldo_channel_config_t {
            chan_id: MIPI_PHY_LDO_CHAN,
            voltage_mv: MIPI_PHY_LDO_MV,
            ..Default::default()
        };
        esp!(unsafe { sys::esp_ldo_acquire_channel(&ldo_cfg, &mut ldo) })?;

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
                log::error!("no OV9281 ACK at any of {:02x?}", SCCB_CANDIDATE_ADDRS);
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
            log::error!("ov9281_detect failed");
            return Err(EspError::from_infallible::<{ sys::ESP_ERR_NOT_FOUND }>());
        }

        let mut fa: sys::esp_cam_sensor_format_array_t = Default::default();
        esp!(unsafe { sys::esp_cam_sensor_query_format(dev, &mut fa) })?;
        let formats = unsafe { core::slice::from_raw_parts(fa.format_array, fa.count as usize) };

        // Ring buffers, sized for the largest mode, cache-line aligned (the driver does cache
        // maintenance on whole buffers from its ISR and asserts on misalignment).
        let caps = sys::MALLOC_CAP_SPIRAM | sys::MALLOC_CAP_DMA | sys::MALLOC_CAP_CACHE_ALIGNED;
        let line = sys::CONFIG_CACHE_L2_CACHE_LINE_SIZE as usize;
        let len = (1280 * 800usize).div_ceil(line) * line;
        for b in &BUFS {
            let p = unsafe { sys::heap_caps_calloc(1, len, caps) } as *mut u8;
            if p.is_null() {
                return Err(EspError::from_infallible::<{ sys::ESP_ERR_NO_MEM }>());
            }
            b.store(p, Ordering::SeqCst);
        }
        BUF_LEN.store(len, Ordering::SeqCst);

        let notification = Notification::new();
        // The notifier lives as long as the main task, i.e. forever.
        NOTIFIER.store(Arc::into_raw(notification.notifier()) as *mut Notifier, Ordering::SeqCst);

        Ok(Self { sensor: Sensor(dev), formats, notification })
    }

    fn format(&self, name: &str) -> &'static sys::esp_cam_sensor_format_t {
        self.formats
            .iter()
            .find(|f| unsafe { CStr::from_ptr(f.name) }.to_bytes() == name.as_bytes())
            .unwrap_or_else(|| panic!("format {name} not compiled in"))
    }

    /// Configure the sensor and the receiver for `cfg`, measure, tear the receiver down.
    fn run(&self, cfg: &TestCfg, preview: bool) -> Result<Measurement, EspError> {
        let s = &self.sensor;
        let fmt = self.format(cfg.base);
        esp!(unsafe { sys::esp_cam_sensor_set_format(s.0, fmt) })?; // the table ends with stream on
        s.write(REG_MODE_SELECT, 0)?;
        for &(r, v) in &cfg.regs {
            s.write(r, v)?;
        }
        if let Some(h) = cfg.hts {
            s.write16(REG_HTS, h)?;
        }
        if let Some(v) = cfg.vts {
            s.write16(REG_VTS, v)?;
        }
        s.set_exposure_lines(cfg.exposure_lines)?;
        s.write(REG_GAIN, TEST_GAIN)?;
        let (hts, vts) = (s.read16(REG_HTS)?, s.read16(REG_VTS)?);
        let (f1, f2, xi, yi) = (s.read(REG_FORMAT1)?, s.read(REG_FORMAT2)?, s.read(REG_X_INC)?, s.read(REG_Y_INC)?);

        let mipi = unsafe { fmt.__bindgen_anon_1.mipi_info };
        let mut csi_cfg = sys::esp_cam_ctlr_csi_config_t {
            ctlr_id: 0,
            clk_src: 0,
            h_res: cfg.width,
            v_res: cfg.height,
            data_lane_num: mipi.lane_num as u8,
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
            h_res: cfg.width,
            v_res: cfg.height,
            ..Default::default()
        };
        isp_cfg.flags.set_bypass_isp(1); // bypass: create only, esp_isp_enable() would refuse
        let mut isp: sys::isp_proc_handle_t = ptr::null_mut();
        esp!(unsafe { sys::esp_isp_new_processor(&isp_cfg, &mut isp) })?;

        reset_ring();
        esp!(unsafe { sys::esp_cam_ctlr_start(cam) })?;
        s.stream(true)?;

        // Let exposure settle, then count frames over a fixed window.
        std::thread::sleep(Duration::from_millis(300));
        let (f0, t0) = (FRAMES.load(Ordering::SeqCst), Instant::now());
        std::thread::sleep(Duration::from_millis(1500));
        let fps = (FRAMES.load(Ordering::SeqCst) - f0) as f32 / t0.elapsed().as_secs_f32();

        // Two consecutive frames for mean / temporal noise.
        let mut result = None;
        for _ in 0..3 {
            let Some((a, sa)) = claim_latest() else {
                self.notification.wait(200);
                continue;
            };
            let deadline = Instant::now() + Duration::from_millis(200);
            let mut b = None;
            while Instant::now() < deadline {
                self.notification.wait(50);
                if let Some((i, si)) = claim_latest() {
                    if si == sa + 1 {
                        b = Some(i);
                        break;
                    }
                    release(i);
                    if si > sa + 1 {
                        break;
                    }
                }
            }
            if let Some(b) = b {
                let n = (cfg.width * cfg.height) as usize;
                let fa = unsafe { core::slice::from_raw_parts(BUFS[a].load(Ordering::SeqCst), n) };
                let fb = unsafe { core::slice::from_raw_parts(BUFS[b].load(Ordering::SeqCst), n) };
                result = Some(stats(fa, fb, cfg.width as usize, roi(cfg)));
                if preview {
                    print_preview(fa, cfg.width as usize, cfg.height as usize);
                }
                release(b);
            }
            release(a);
            if result.is_some() {
                break;
            }
        }

        s.stream(false)?;
        esp!(unsafe { sys::esp_cam_ctlr_stop(cam) })?;
        esp!(unsafe { sys::esp_cam_ctlr_disable(cam) })?;
        esp!(unsafe { sys::esp_cam_ctlr_del(cam) })?;
        esp!(unsafe { sys::esp_isp_del_processor(isp) })?;

        let (mean, noise) = result.unwrap_or((f32::NAN, f32::NAN));
        let m = Measurement {
            fps,
            csi_errors: CSI_ERRORS.load(Ordering::SeqCst),
            csi_error_flags: CSI_ERROR_FLAGS.load(Ordering::SeqCst),
            mean,
            noise,
            ok: result.is_some(),
        };
        log::info!(
            "RESULT | {:<28} | {}x{} | exp {:4} | 3814={xi:02x} 3815={yi:02x} 3820={f1:02x} 3821={f2:02x} | HTS {hts:4} VTS {vts:4} | \
             {:6.1} fps (nominal {:6.1}) | mean {:6.2} | noise {:5.3} | CSI err {} (0x{:x}){}",
            cfg.name,
            cfg.width,
            cfg.height,
            cfg.exposure_lines,
            m.fps,
            // 9.1 us per HTS=728 line: line time = 2 * HTS / 160 MHz
            160e6 / (2.0 * hts as f32 * vts as f32),
            m.mean,
            m.noise,
            m.csi_errors,
            m.csi_error_flags,
            if m.ok { "" } else { " | NO FRAMES" }
        );
        Ok(m)
    }
}

fn main() {
    sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();
    if let Err(e) = experiments() {
        log::error!("experiment failed: {e}");
    }
    log::info!("DONE");
    loop {
        std::thread::sleep(Duration::from_secs(1));
    }
}

fn experiments() -> Result<(), EspError> {
    let rig = Rig::init()?;
    let p720 = |name, regs: Vec<(u16, u8)>| TestCfg {
        name, base: FMT_720P, width: 1280, height: 720, regs, hts: Some(0x2d8), vts: Some(0x71c), exposure_lines: 200,
    };
    let p400r = |name, regs: Vec<(u16, u8)>| TestCfg {
        name, base: FMT_400P, width: 640, height: 400, regs, hts: Some(0x2d8), vts: Some(0x448), exposure_lines: 200,
    };
    let p400 = |name, hts: u16, vts: u16, exposure_lines: u32| TestCfg {
        name, base: FMT_400P, width: 640, height: 400, regs: vec![], hts: Some(hts), vts: Some(vts), exposure_lines,
    };

    log::info!("=== 1. binning vs skipping (same exposure/gain/line time, static scene) ===");
    rig.run(&p720("720p full-res reference", vec![]), false)?;
    rig.run(&p400r("400p as shipped", vec![]), true)?;
    rig.run(&p400r("400p 3821.0=0", vec![(REG_FORMAT2, 0x00)]), false)?;
    rig.run(&p400r("400p 3820.5=0", vec![(REG_FORMAT1, 0x40)]), false)?;

    log::info!("=== 2. minimum valid VTS vs exposure (640x400 binned, HTS 728) ===");
    for exp in [50u32, 100, 200, 300] {
        for vts in [1096u16, 500, 480, 475, 472, 471, 470, 460] {
            rig.run(&p400("400p VTS/exp sweep", 0x2d8, vts, exp), false)?;
        }
    }

    log::info!("=== 3. maximum exposure at VTS 480 ===");
    for exp in [400u32, 460, 470, 474] {
        rig.run(&p400("400p max exposure", 0x2d8, 480, exp), false)?;
    }

    log::info!("=== 4. line length (HTS), VTS 1096, exposure 100 ===");
    for hts in [728u16, 724, 720, 716] {
        rig.run(&p400("400p HTS", hts, 1096, 100), false)?;
    }
    Ok(())
}
