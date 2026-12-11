//! OV9281 over SCCB (I2C, 16-bit register addresses, 8-bit values), without esp_cam_sensor.
//!
//! The mode table is esp_cam_sensor's `MIPI_2lane_24Minput_RAW8_640x400_100fps` (2x2 binned
//! 640x400 RAW8 on 2 MIPI lanes at 400 Mbps each, 24 MHz input clock), copied verbatim. Its HTS,
//! VTS, exposure and gain are overridden afterwards. `set_mode_binned` crops its output window;
//! `set_mode_full` turns binning off (from ../no-hardware-binning).

use alloc::{format, string::String};
use esp_hal::{
    Blocking,
    i2c::master::I2c,
    time::{Duration, Instant},
};

pub const REG_MODE_SELECT: u16 = 0x0100;
const REG_SOFT_RESET: u16 = 0x0103;
pub const REG_EXPOSURE: u16 = 0x3500; // 20 bits, 1/16 line units, 0x3500..0x3502
pub const REG_GAIN: u16 = 0x3509;
pub const REG_HTS: u16 = 0x380c;
pub const REG_VTS: u16 = 0x380e;
const REG_CHIP_ID: u16 = 0x300a;
/// Rows of the full-resolution mode.
pub const FULL_HEIGHT: u16 = 800;
/// The binned image: the 1296x816 array binned 2x2. The table's 640x400 output sits at (4, 4).
pub const BINNED_WIDTH: u16 = 648;
pub const BINNED_HEIGHT: u16 = 408;
const CHIP_ID: u16 = 0x9281;

/// Lane bit rate of the mode table, in Mbps (the esp_cam_sensor format's `mipi_clk`).
pub const LANE_MBPS: u32 = 400;
pub const LANES: u32 = 2;

/// esp_cam_sensor `ov9281_input_24M_MIPI_2lane_raw8_640x400_100fps` (with its common init part).
#[rustfmt::skip]
const MODE_640X400_RAW8: &[(u16, u8)] = &[
    (0x0103, 0x01), (0x0106, 0x00), (0x0302, 0x32), (0x030d, 0x50), (0x030e, 0x02),
    (0x3001, 0x00), (0x3004, 0x00), (0x3005, 0x00), (0x3006, 0x04), (0x3011, 0x0a),
    (0x3013, 0x18), (0x301c, 0xf0), (0x3022, 0x01), (0x3030, 0x10), (0x3039, 0x32),
    (0x303a, 0x00), (0x3500, 0x00), (0x3501, 0x2a), (0x3502, 0x90), (0x3503, 0x08),
    (0x3505, 0x8c), (0x3507, 0x03), (0x3508, 0x00), (0x3509, 0x18), (0x3610, 0x80),
    (0x3611, 0xa0), (0x3620, 0x6e), (0x3632, 0x56), (0x3633, 0x78), (0x3662, 0x07),
    (0x3666, 0x00), (0x366f, 0x5a), (0x3680, 0x84), (0x3707, 0x56), (0x370d, 0x00),
    (0x370e, 0xfa), (0x3712, 0x80), (0x372d, 0x22), (0x3731, 0x80), (0x3732, 0x30),
    (0x3778, 0x10), (0x377d, 0x22), (0x3788, 0x02), (0x3789, 0xa4), (0x378a, 0x00),
    (0x378b, 0x4a), (0x3799, 0x20), (0x379c, 0x01), (0x3800, 0x00), (0x3801, 0x00),
    (0x3802, 0x00), (0x3803, 0x00), (0x3804, 0x05), (0x3805, 0x0f), (0x3806, 0x03),
    (0x3807, 0x2f), (0x3808, 0x02), (0x3809, 0x80), (0x380a, 0x01), (0x380b, 0x90),
    (0x380c, 0x02), (0x380d, 0xd8), (0x380e, 0x04), (0x380f, 0x48), (0x3810, 0x00),
    (0x3811, 0x04), (0x3812, 0x00), (0x3813, 0x04), (0x3814, 0x31), (0x3815, 0x22),
    (0x3820, 0x60), (0x3821, 0x01), (0x382b, 0x3a), (0x382c, 0x06), (0x382d, 0xc2),
    (0x389d, 0x00), (0x3881, 0x42), (0x3882, 0x02), (0x3883, 0x12), (0x3885, 0x07),
    (0x38a8, 0x02), (0x38a9, 0x80), (0x38b1, 0x03), (0x38b3, 0x07), (0x38c4, 0x00),
    (0x38c5, 0xc0), (0x38c6, 0x04), (0x38c7, 0x80), (0x3920, 0xff), (0x4003, 0x40),
    (0x4008, 0x02), (0x4009, 0x05), (0x400c, 0x01), (0x400d, 0x03), (0x4010, 0xf0),
    (0x4011, 0x3b), (0x4042, 0x01), (0x4043, 0x40), (0x4307, 0x30), (0x4317, 0x00),
    (0x4501, 0x00), (0x4507, 0x03), (0x4509, 0x80), (0x450a, 0x08), (0x4601, 0x30),
    (0x470f, 0x00), (0x4f07, 0x00), (0x4800, 0x60), (0x4837, 0x14), (0x5000, 0x9f),
    (0x5001, 0x00), (0x5e00, 0x00), (0x5d00, 0x07), (0x5d01, 0x00), (0x4f00, 0x0c),
    (0x4f10, 0x00), (0x4f11, 0x88), (0x4f12, 0x0f), (0x4f13, 0xc4), (0x0100, 0x01),
];

pub struct Sensor<'d> {
    i2c: I2c<'d, Blocking>,
    pub addr: u8,
}

fn delay_ms(ms: u64) {
    let t = Instant::now();
    while t.elapsed() < Duration::from_millis(ms) {}
}

impl<'d> Sensor<'d> {
    /// Find the sensor at the first of `candidates` that answers with the OV9281 chip ID.
    pub fn detect(mut i2c: I2c<'d, Blocking>, candidates: &[u8]) -> Result<Self, String> {
        let mut seen = String::new();
        for &addr in candidates {
            let mut id = [0u8; 2];
            match i2c.write_read(addr, &REG_CHIP_ID.to_be_bytes(), &mut id) {
                Ok(()) if u16::from_be_bytes(id) == CHIP_ID => return Ok(Self { i2c, addr }),
                Ok(()) => seen += &format!(" 0x{addr:02x}: chip ID 0x{:04x};", u16::from_be_bytes(id)),
                Err(e) => seen += &format!(" 0x{addr:02x}: {e:?};"),
            }
        }
        Err(format!("no OV9281 found:{seen}"))
    }

    pub fn write(&mut self, reg: u16, val: u8) -> Result<(), String> {
        let [hi, lo] = reg.to_be_bytes();
        self.i2c
            .write(self.addr, &[hi, lo, val])
            .map_err(|e| format!("SCCB write 0x{reg:04x}: {e:?}"))
    }

    pub fn write16(&mut self, reg: u16, val: u16) -> Result<(), String> {
        self.write(reg, (val >> 8) as u8)?;
        self.write(reg + 1, val as u8)
    }

    pub fn set_exposure_lines(&mut self, lines: u32) -> Result<(), String> {
        let v = lines << 4;
        self.write(REG_EXPOSURE, (v >> 16) as u8 & 0x0f)?;
        self.write(REG_EXPOSURE + 1, (v >> 8) as u8)?;
        self.write(REG_EXPOSURE + 2, v as u8)
    }

    /// Load the 640x400 RAW8 mode table (it ends by starting the stream, like the original).
    pub fn set_mode_640x400(&mut self) -> Result<(), String> {
        for &(reg, val) in MODE_640X400_RAW8 {
            self.write(reg, val)?;
            if reg == REG_SOFT_RESET {
                delay_ms(5);
            }
        }
        Ok(())
    }

    /// 2x2 binned RAW8, an output window of `width` x `height` binned pixels centred on the binned
    /// image (as the table's 640x400 is) plus (`x_shift`, `y_shift`).
    ///
    /// Horizontally only the output is cropped (output size and offset, 0x3808/09, 0x3810/11):
    /// the line time does not depend on it. Vertically the array window (0x3802/03 start, 0x3806/07
    /// end, in unbinned rows) is cut down to the output rows plus the 4 binned rows above and below
    /// that the table keeps (output y offset 4, 0x3812/13): cropping only the output leaves the
    /// sensor reading all 408 binned rows, and the frame cannot get shorter than ~430 lines
    /// (measured: README.md, step 3). The 640x400 table with these registers changed; it ends by
    /// starting the stream.
    pub fn set_mode_binned(&mut self, width: u16, height: u16, x_shift: i16, y_shift: i16) -> Result<(), String> {
        const BORDER: i16 = 4; // binned rows/columns the table keeps around its 640x400 output
        let x_off = (BINNED_WIDTH as i16 - width as i16) / 2 + x_shift;
        let y_off = (BINNED_HEIGHT as i16 - height as i16) / 2 + y_shift;
        if width % 16 != 0
            || height % 2 != 0
            || x_off < 0
            || x_off as u16 + width > BINNED_WIDTH
            || y_off < BORDER
            || y_off + height as i16 + BORDER > BINNED_HEIGHT as i16
        {
            return Err(format!("unsupported binned window: {width}x{height} at ({x_off}, {y_off})"));
        }
        let x_off = x_off as u16;
        // Array rows (unbinned): the output rows and BORDER binned rows on each side.
        let y_start = 2 * (y_off - BORDER) as u16;
        let y_end = y_start + 2 * (height + 2 * BORDER as u16) - 1;
        let over = |reg: u16| -> Option<u8> {
            Some(match reg {
                0x3802 => (y_start >> 8) as u8,
                0x3803 => y_start as u8,
                0x3806 => (y_end >> 8) as u8,
                0x3807 => y_end as u8,
                0x3808 => (width >> 8) as u8,
                0x3809 => width as u8,
                0x380a => (height >> 8) as u8,
                0x380b => height as u8,
                0x3810 => (x_off >> 8) as u8,
                0x3811 => x_off as u8,
                0x3812 => 0,
                0x3813 => BORDER as u8,
                _ => return None,
            })
        };
        for &(reg, val) in MODE_640X400_RAW8 {
            self.write(reg, over(reg).unwrap_or(val))?;
            if reg == REG_SOFT_RESET {
                delay_ms(5);
            }
        }
        Ok(())
    }

    /// Full resolution (no binning, no skipping) RAW8, all 800 rows, `width` columns centred on the
    /// array plus `x_shift`. The 640x400 table with the registers that esp_cam_sensor's
    /// 1280x720 table changes set to its values (binning off, BLC, timing), except the window:
    /// the whole 816-row array (as the 640x400 table), output `width` x 800 at offset
    /// (8 + (1280 - width) / 2 + x_shift, 8). It ends by starting the stream.
    pub fn set_mode_full(&mut self, width: u16, x_shift: i16) -> Result<(), String> {
        let x_off = (8 + (1280 - width as i16) / 2 + x_shift) as u16;
        if width % 16 != 0 || width > 1280 || x_off + width > 1296 {
            return Err(format!("unsupported crop: {width} columns at offset {x_off}"));
        }
        let over = |reg: u16| -> Option<u8> {
            Some(match reg {
                0x3778 => 0x00,
                0x3808 => (width >> 8) as u8,
                0x3809 => width as u8,
                0x380a => (FULL_HEIGHT >> 8) as u8,
                0x380b => FULL_HEIGHT as u8,
                0x380c => 0x03, // HTS 0x369 (720p table; overridden later)
                0x380d => 0x69,
                0x380e => 0x07, // VTS 0x71c (overridden later)
                0x380f => 0x1c,
                0x3810 => (x_off >> 8) as u8,
                0x3811 => x_off as u8,
                0x3813 => 0x08,
                0x3814 => 0x11, // x increment: every column
                0x3815 => 0x11, // y increment: every row
                0x3820 => 0x40, // no vertical binning
                0x3821 => 0x00, // no horizontal binning
                0x4008 => 0x04,
                0x4009 => 0x0b,
                0x400d => 0x07,
                0x4507 => 0x00,
                0x4509 => 0x00,
                _ => return None,
            })
        };
        for &(reg, val) in MODE_640X400_RAW8 {
            self.write(reg, over(reg).unwrap_or(val))?;
            if reg == REG_SOFT_RESET {
                delay_ms(5);
            }
        }
        Ok(())
    }

    pub fn stream(&mut self, on: bool) -> Result<(), String> {
        self.write(REG_MODE_SELECT, on as u8)
    }
}
