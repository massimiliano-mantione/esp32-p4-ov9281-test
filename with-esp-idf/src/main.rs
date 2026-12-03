//! OV9281 (1 MP global-shutter mono sensor, MIPI CSI-2) bring-up on ESP32-P4.
//!
//! Pipeline:
//!   OV9281 --(2-lane MIPI CSI, RAW8)--> CSI controller --> ISP (bypassed) --> DMA --> PSRAM frame buffer
//!
//! The sensor itself is driven by Espressif's `esp_cam_sensor` component (`ov9281_detect`, see
//! Cargo.toml / sdkconfig.defaults); this file only wires up power, SCCB, the CSI receiver and
//! the frame loop, then logs frame rate, pixel statistics and an ASCII preview.

use core::ffi::{c_void, CStr};
use core::num::NonZeroU32;
use core::ptr;
use core::sync::atomic::{AtomicU32, Ordering};
use std::sync::Arc;
use std::time::Instant;

use esp_idf_svc::hal::task::notification::{Notification, Notifier};
use esp_idf_svc::sys::{self, esp, EspError};

// ---------------------------------------------------------------------------------------------
// Board configuration. Defaults match the ESP32-P4-Function-EV-Board and the boards that copy
// its CSI connector wiring (e.g. Waveshare ESP32-P4-NANO): SCCB on GPIO7/8, MIPI PHY on LDO3.
// ---------------------------------------------------------------------------------------------

/// SCCB (I2C) pins of the camera connector.
const SCCB_SDA_GPIO: i32 = 7;
const SCCB_SCL_GPIO: i32 = 8;
const SCCB_FREQ_HZ: u32 = 100_000;
/// 7-bit addresses the OV9281 can answer on (SID high = 0x60, SID low = 0x10; 0x70 is the
/// programmable default of register 0x302B). The first one that ACKs is used.
const SCCB_CANDIDATE_ADDRS: [u16; 3] = [0x60, 0x70, 0x10];

/// Optional sensor control pins; -1 when not wired (most RPi-style OV9281 modules have their own
/// 24 MHz oscillator and power the sensor as soon as 3.3 V is present).
const SENSOR_RESET_GPIO: i32 = -1;
const SENSOR_PWDN_GPIO: i32 = -1;
const SENSOR_XCLK_GPIO: i32 = -1;

/// On-chip LDO channel and voltage feeding the MIPI CSI/DSI PHY.
const MIPI_PHY_LDO_CHAN: i32 = 3;
const MIPI_PHY_LDO_MV: i32 = 2500;

/// Sensor mode, as named by the esp_cam_sensor OV9281 driver. Available:
///   "MIPI_2lane_24Minput_RAW8_1280x720_50fps"
///   "MIPI_2lane_24Minput_RAW8_640x400_100fps"
const SENSOR_FORMAT: &str = "MIPI_2lane_24Minput_RAW8_1280x720_50fps";

/// Enable the sensor's built-in test pattern (useful to validate the CSI link with no optics).
const TEST_PATTERN: bool = false;

/// ISP clock; the ISP is bypassed but its input stage still runs.
const ISP_CLK_HZ: u32 = 80_000_000;

/// Statistics / preview cadence.
const STATS_EVERY_FRAMES: u32 = 50;
const PREVIEW_EVERY_FRAMES: u32 = 250;
const FRAME_TIMEOUT_MS: u32 = 1000;

// ---------------------------------------------------------------------------------------------

/// Shared with the CSI driver's ISR callbacks.
struct CamCtx {
    frame_done: Arc<Notifier>,
    csi_errors: AtomicU32,
    csi_error_flags: AtomicU32,
}

unsafe extern "C" fn on_trans_finished(
    _handle: sys::esp_cam_ctlr_handle_t,
    _trans: *mut sys::esp_cam_ctlr_trans_t,
    user_data: *mut c_void,
) -> bool {
    let ctx = &*(user_data as *const CamCtx);
    let (_, woken) = ctx.frame_done.notify(NonZeroU32::new(1).unwrap());
    woken
}

unsafe extern "C" fn on_error(
    _handle: sys::esp_cam_ctlr_handle_t,
    edata: *const sys::esp_cam_ctlr_error_event_data_t,
    user_data: *mut c_void,
) -> bool {
    let ctx = &*(user_data as *const CamCtx);
    ctx.csi_errors.fetch_add(1, Ordering::Relaxed);
    if !edata.is_null() {
        ctx.csi_error_flags
            .fetch_or((*edata).csi_host_err_evts, Ordering::Relaxed);
    }
    false
}

const fn cam_sensor_ioc(cmd: u32, len: u32) -> u32 {
    (cmd << sys::ESP_CAM_SENSOR_IOC_ID_SHIFT) | (len << sys::ESP_CAM_SENSOR_IOC_ARG_LEN_SHIFT)
}
const IOC_S_TEST_PATTERN: u32 = cam_sensor_ioc(0x03, core::mem::size_of::<i32>() as u32);
const IOC_S_STREAM: u32 = cam_sensor_ioc(0x04, core::mem::size_of::<i32>() as u32);

fn main() {
    // It is necessary to call this function once. Otherwise, some patches to the runtime
    // implemented by esp-idf-sys might not link properly. See https://github.com/esp-rs/esp-idf-template/issues/71
    sys::link_patches();

    // Bind the log crate to the ESP Logging facilities
    esp_idf_svc::log::EspLogger::initialize_default();

    if let Err(e) = run() {
        log::error!("camera test failed: {e}");
    }
    loop {
        std::thread::sleep(std::time::Duration::from_secs(1));
    }
}

fn run() -> Result<(), EspError> {
    // ---- MIPI PHY power -------------------------------------------------------------------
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
                "no OV9281 ACK on SDA=GPIO{SCCB_SDA_GPIO} SCL=GPIO{SCCB_SCL_GPIO} at any of {:02x?} \
                 (check cable orientation, module power, pin config)",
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
    let sensor = unsafe { sys::ov9281_detect(&mut sensor_cfg) };
    if sensor.is_null() {
        log::error!("ov9281_detect failed (wrong chip ID or SCCB error)");
        return Err(EspError::from_infallible::<{ sys::ESP_ERR_NOT_FOUND }>());
    }

    let mut formats: sys::esp_cam_sensor_format_array_t = Default::default();
    esp!(unsafe { sys::esp_cam_sensor_query_format(sensor, &mut formats) })?;
    let formats = unsafe {
        core::slice::from_raw_parts(formats.format_array, formats.count as usize)
    };
    let mut fmt = None;
    for f in formats {
        let name = unsafe { CStr::from_ptr(f.name) }.to_string_lossy();
        log::info!("sensor format available: {name}");
        if name == SENSOR_FORMAT {
            fmt = Some(f);
        }
    }
    let fmt = fmt.ok_or_else(|| {
        log::error!("format {SENSOR_FORMAT} not compiled into the driver (check sdkconfig.defaults)");
        EspError::from_infallible::<{ sys::ESP_ERR_NOT_SUPPORTED }>()
    })?;
    esp!(unsafe { sys::esp_cam_sensor_set_format(sensor, fmt) })?;

    let (width, height) = (fmt.width as u32, fmt.height as u32);
    let mipi = unsafe { fmt.__bindgen_anon_1.mipi_info };
    log::info!(
        "using {SENSOR_FORMAT}: {width}x{height}, {} lanes, mipi_clk {} MHz, {} fps",
        mipi.lane_num,
        mipi.mipi_clk / 1_000_000,
        fmt.fps
    );

    if TEST_PATTERN {
        let mut on: i32 = 1;
        esp!(unsafe { sys::esp_cam_sensor_ioctl(sensor, IOC_S_TEST_PATTERN, &mut on as *mut _ as *mut c_void) })?;
        log::info!("sensor test pattern enabled");
    }

    // ---- CSI receiver -----------------------------------------------------------------------
    let mut csi_cfg = sys::esp_cam_ctlr_csi_config_t {
        ctlr_id: 0,
        clk_src: 0, // default
        h_res: width,
        v_res: height,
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

    let notification = Notification::new();
    let ctx: &'static CamCtx = Box::leak(Box::new(CamCtx {
        frame_done: notification.notifier(),
        csi_errors: AtomicU32::new(0),
        csi_error_flags: AtomicU32::new(0),
    }));
    let cbs = sys::esp_cam_ctlr_evt_cbs_t {
        on_get_new_trans: None, // frames are queued with esp_cam_ctlr_receive()
        on_trans_finished: Some(on_trans_finished),
        on_error: Some(on_error),
    };
    esp!(unsafe {
        sys::esp_cam_ctlr_register_event_callbacks(cam, &cbs, ctx as *const CamCtx as *mut c_void)
    })?;
    esp!(unsafe { sys::esp_cam_ctlr_enable(cam) })?;

    // ---- ISP (bypass: RAW8 straight through to memory) -------------------------------------
    let mut isp_cfg = sys::esp_isp_processor_cfg_t {
        clk_hz: ISP_CLK_HZ,
        input_data_source: sys::isp_input_data_source_t_ISP_INPUT_DATA_SOURCE_CSI,
        input_data_color_type: sys::isp_color_t_ISP_COLOR_RAW8,
        output_data_color_type: sys::isp_color_t_ISP_COLOR_RAW8,
        has_line_start_packet: mipi.line_sync_en,
        has_line_end_packet: mipi.line_sync_en,
        h_res: width,
        v_res: height,
        ..Default::default()
    };
    isp_cfg.flags.set_bypass_isp(1);
    let mut isp: sys::isp_proc_handle_t = ptr::null_mut();
    // In bypass mode the processor is only created (that configures the ISP input stage);
    // esp_isp_enable() is for the processing pipeline and rejects a bypassed processor.
    esp!(unsafe { sys::esp_isp_new_processor(&isp_cfg, &mut isp) })?;

    // ---- Frame buffer -----------------------------------------------------------------------
    // The driver does cache maintenance (esp_cache_msync) on the whole buffer from its ISR and
    // asserts if start or length are not cache-line aligned. esp_cam_ctlr_alloc_buffer() is a
    // plain heap_caps_calloc() that does not guarantee that, so allocate it ourselves:
    // MALLOC_CAP_CACHE_ALIGNED aligns the start, and the length is rounded up to a whole line.
    let buf_caps = sys::MALLOC_CAP_SPIRAM | sys::MALLOC_CAP_DMA | sys::MALLOC_CAP_CACHE_ALIGNED;
    let line = sys::CONFIG_CACHE_L2_CACHE_LINE_SIZE as usize;
    let frame_len = (width * height) as usize; // RAW8: 1 byte per pixel
    let fb_len = frame_len.div_ceil(line) * line;
    let fb = unsafe { sys::heap_caps_calloc(1, fb_len, buf_caps) } as *mut u8;
    if fb.is_null() {
        log::error!("cannot allocate {fb_len} byte frame buffer in PSRAM");
        return Err(EspError::from_infallible::<{ sys::ESP_ERR_NO_MEM }>());
    }

    // ---- Start ------------------------------------------------------------------------------
    esp!(unsafe { sys::esp_cam_ctlr_start(cam) })?;
    let mut on: i32 = 1;
    esp!(unsafe { sys::esp_cam_sensor_ioctl(sensor, IOC_S_STREAM, &mut on as *mut _ as *mut c_void) })?;
    log::info!("streaming");

    let mut frames: u32 = 0;
    let mut window_start = Instant::now();
    loop {
        // Hand our buffer to the driver; it fills it with the next complete frame (frames that
        // arrive while we hold the buffer go to the driver's internal backup buffer).
        let mut trans = sys::esp_cam_ctlr_trans_t {
            buffer: fb as *mut c_void,
            buflen: fb_len,
            received_size: 0,
        };
        esp!(unsafe { sys::esp_cam_ctlr_receive(cam, &mut trans, FRAME_TIMEOUT_MS) })?;

        if notification.wait(FRAME_TIMEOUT_MS).is_none() {
            log::warn!(
                "no frame within {FRAME_TIMEOUT_MS} ms (CSI errors: {}, flags 0x{:x})",
                ctx.csi_errors.load(Ordering::Relaxed),
                ctx.csi_error_flags.load(Ordering::Relaxed)
            );
            continue;
        }
        frames += 1;

        // The driver has already invalidated the cache for this buffer.
        let frame = unsafe { core::slice::from_raw_parts(fb, frame_len) };

        if frames % STATS_EVERY_FRAMES == 0 {
            let elapsed = window_start.elapsed().as_secs_f32();
            window_start = Instant::now();
            let (min, max, mean) = stats(frame);
            log::info!(
                "frames {frames}: {:.1} fps, pixel min {min} max {max} mean {mean:.1}, CSI errors {} (flags 0x{:x})",
                STATS_EVERY_FRAMES as f32 / elapsed,
                ctx.csi_errors.load(Ordering::Relaxed),
                ctx.csi_error_flags.load(Ordering::Relaxed)
            );
        }
        if frames % PREVIEW_EVERY_FRAMES == 0 {
            print_preview(frame, width as usize, height as usize);
        }
    }
}

/// Min / max / mean over a sparse grid of pixels (cheap enough to run every few frames).
fn stats(frame: &[u8]) -> (u8, u8, f32) {
    let (mut min, mut max, mut sum, mut n) = (u8::MAX, 0u8, 0u64, 0u64);
    for &p in frame.iter().step_by(61) {
        min = min.min(p);
        max = max.max(p);
        sum += p as u64;
        n += 1;
    }
    (min, max, sum as f32 / n.max(1) as f32)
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
