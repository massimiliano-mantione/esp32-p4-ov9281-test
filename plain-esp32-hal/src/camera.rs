//! Bare-metal MIPI CSI receive path of the ESP32-P4, for chip revision < v3 (this board: v1.3):
//! MIPI PHY LDO, CSI host + D-PHY, CSI bridge, ISP in bypass, DW-GDMA channel 0 into memory, plus
//! SYSTIMER comparator 2 (the section alarm) and L1 cache maintenance.
//!
//! esp-hal has no camera driver, so this follows what ESP-IDF v6.1 does for the original program
//! (`esp_ldo_acquire_channel`, `esp_cam_new_csi_ctlr` / `esp_cam_ctlr_start`, `esp_isp_new_processor`
//! with `bypass_isp`), register by register, with the addresses and fields of IDF's
//! `components/soc/esp32p4/register/hw_ver1` headers. The CSI host and DW-GDMA are the same on
//! rev v1 and v3; the bridge, ISP, clock tree and PMU registers are rev v1 specific.

use core::ptr;

// ---------------------------------------------------------------------------------------------
// Register access.
// ---------------------------------------------------------------------------------------------

const HP_SYS_CLKRST: usize = 0x500E_6000;
const PMU: usize = 0x5011_5000;
const EFUSE: usize = 0x5012_D000;
const CSI_HOST: usize = 0x5009_F000;
const CSI_BRG: usize = 0x5009_F800;
/// The CSI bridge's FIFO, read by the DMA (`MIPI_CSI_BRG_MEM_BASE`).
const CSI_BRG_MEM: usize = 0x5010_4000;
const ISP: usize = 0x500A_1000;
const DMAC: usize = 0x5008_1000;
const SYSTIMER: usize = 0x500E_2000;

#[inline(always)]
fn rd(addr: usize) -> u32 {
    unsafe { ptr::read_volatile(addr as *const u32) }
}

#[inline(always)]
fn wr(addr: usize, v: u32) {
    unsafe { ptr::write_volatile(addr as *mut u32, v) }
}

/// Write the `width`-bit field at bit `shift` of a register.
#[inline(always)]
fn field(addr: usize, shift: u32, width: u32, v: u32) {
    let mask = (u32::MAX >> (32 - width)) << shift;
    wr(addr, (rd(addr) & !mask) | ((v << shift) & mask));
}

#[inline(always)]
fn bit(addr: usize, b: u32, on: bool) {
    field(addr, b, 1, on as u32);
}

fn get_field(addr: usize, shift: u32, width: u32) -> u32 {
    (rd(addr) >> shift) & (u32::MAX >> (32 - width))
}

// ---------------------------------------------------------------------------------------------
// Clock tree / resets (HP_SYS_CLKRST, rev v1 layout).
// ---------------------------------------------------------------------------------------------

const CLK_SOC_CTRL0: usize = HP_SYS_CLKRST + 0x14;
const CLK_SOC_CTRL1: usize = HP_SYS_CLKRST + 0x18;
const CLK_REF_CTRL1: usize = HP_SYS_CLKRST + 0x28;
const CLK_REF_CTRL2: usize = HP_SYS_CLKRST + 0x2c;
const CLK_PERI_CTRL03: usize = HP_SYS_CLKRST + 0x3c;
const CLK_PERI_CTRL25: usize = HP_SYS_CLKRST + 0xa8;
const CLK_PERI_CTRL26: usize = HP_SYS_CLKRST + 0xac;
const RST_EN0: usize = HP_SYS_CLKRST + 0xc0;

const RST_GDMA: u32 = 21;
const RST_CSI_HOST: u32 = 27;
const RST_CSI_BRG: u32 = 28;
const RST_ISP: u32 = 29;

fn reset_pulse(b: u32) {
    bit(RST_EN0, b, true);
    bit(RST_EN0, b, false);
}

// ---------------------------------------------------------------------------------------------
// MIPI PHY power: LDO channel 3 (internal unit 2, PMU "ext_ldo_p1_0p1a" registers).
// ---------------------------------------------------------------------------------------------

const LDO_CTRL: usize = PMU + 0x1c0;
const LDO_ANA: usize = PMU + 0x1c4;
const EFUSE_RD_MAC_SYS_3: usize = EFUSE + 0x50;

/// LDO calibration from eFuse (`ldo_ll_*` in IDF), or the nominal values.
fn ldo_calibration() -> (i32, i32, i32) {
    let k = get_field(EFUSE_RD_MAC_SYS_3, 6, 8) as i32;
    let vos = get_field(EFUSE_RD_MAC_SYS_3, 14, 6) as i32;
    let c = get_field(EFUSE_RD_MAC_SYS_3, 20, 6) as i32;
    let k = match k {
        0 => 1000,
        k if k & 0x80 != 0 => -(k & 0x7f) + 975,
        k => k + 975,
    };
    let vos = match vos {
        0 => 0,
        v if v & 0x20 != 0 => -(v & 0x1f) - 3,
        v => v - 3,
    };
    let c = match c {
        0 => 1000,
        c if c & 0x20 != 0 => -(c & 0x1f) + 990,
        c => c + 990,
    };
    (k, vos, c)
}

/// The (dref, mul) register values that give the output voltage closest to `mv`.
fn ldo_dref_mul(mv: i32) -> (u32, u32) {
    let (k, vos, c) = ldo_calibration();
    let mut best = (0, 0, i64::MAX);
    for dref in 0..16 {
        let vref_20 = if dref < 9 { 10 + dref } else { 20 + (dref - 9) * 2 } as i64;
        for mul in 0..8 {
            let v = (vref_20 * k as i64 + 20 * vos as i64) * (4000 + mul as i64 * c as i64);
            let err = (mv as i64 * 80_000 - v).abs();
            if err < best.2 {
                best = (dref as u32, mul, err);
            }
        }
    }
    (best.0, best.1)
}

/// Power the MIPI D-PHY: LDO channel 3 at `mv` millivolts (as `esp_ldo_acquire_channel`).
pub fn ldo_enable(mv: i32) -> (u32, u32) {
    let (dref, mul) = ldo_dref_mul(mv);
    bit(LDO_ANA, 27, true); // current limit while ramping up
    field(LDO_ANA, 28, 4, dref);
    field(LDO_ANA, 23, 3, mul);
    bit(LDO_CTRL, 14, false); // tieh
    bit(LDO_CTRL, 7, true); // force_tieh_sel: software owns the LDO
    field(LDO_CTRL, 9, 3, 0); // tieh_sel
    bit(LDO_ANA, 26, true); // en_vdet
    bit(LDO_CTRL, 8, true); // xpd
    bit(LDO_ANA, 27, false);
    (dref, mul)
}

// ---------------------------------------------------------------------------------------------
// CSI host (DesignWare CSI-2 host + D-PHY).
// ---------------------------------------------------------------------------------------------

const HOST_N_LANES: usize = CSI_HOST + 0x04;
const HOST_CSI2_RESETN: usize = CSI_HOST + 0x08;
const HOST_INT_ST_MAIN: usize = CSI_HOST + 0x0c;
const HOST_PHY_SHUTDOWNZ: usize = CSI_HOST + 0x40;
const HOST_DPHY_RSTZ: usize = CSI_HOST + 0x44;
const HOST_PHY_TEST_CTRL0: usize = CSI_HOST + 0x50;
const HOST_PHY_TEST_CTRL1: usize = CSI_HOST + 0x54;
const HOST_VC_EXTENSION: usize = CSI_HOST + 0xc8;
const HOST_SCRAMBLING: usize = CSI_HOST + 0x300;

/// Error interrupt sources: (bit in INT_ST_MAIN, status register offset, mask value). The mask
/// register follows each status register; status registers clear on read.
const HOST_ERR_INTS: [(u32, usize, u32); 9] = [
    (0, 0xe0, 0x3),      // PHY fatal
    (1, 0xf0, 0x3),      // packet fatal
    (2, 0x280, 0xffff),  // frame boundary
    (3, 0x290, 0xffff),  // frame sequence
    (4, 0x2a0, 0xffff),  // frame CRC
    (5, 0x2b0, 0xffff),  // payload CRC
    (6, 0x2c0, 0xffff),  // data ID
    (7, 0x2d0, 0xffff),  // ECC corrected
    (16, 0x110, 0x30003), // PHY
];

/// `esp_cam_ctlr_csi_host_err_t` flags, as the original program reported them.
pub const ERR_PHY: u32 = 1 << 0;
pub const ERR_PACKET: u32 = 1 << 1;
pub const ERR_FRAME: u32 = 1 << 2;
pub const ERR_CRC: u32 = 1 << 3;
pub const ERR_DATA_ID: u32 = 1 << 4;

fn phy_write(addr: u8, val: u8) {
    wr(HOST_PHY_TEST_CTRL0, 0);
    wr(HOST_PHY_TEST_CTRL1, (1 << 16) | addr as u32); // testen + address
    wr(HOST_PHY_TEST_CTRL0, 2); // testclk high
    wr(HOST_PHY_TEST_CTRL0, 0); // falling edge latches the address
    wr(HOST_PHY_TEST_CTRL1, val as u32); // testen low + data
    wr(HOST_PHY_TEST_CTRL0, 2); // rising edge latches the data
    wr(HOST_PHY_TEST_CTRL0, 0);
}

/// D-PHY `hsfreqrange` for a lane rate (IDF's `soc_mipi_csi_phy_pll_ranges`).
fn hs_freq_range(mbps: u32) -> Result<u8, &'static str> {
    #[rustfmt::skip]
    const RANGES: &[(u32, u32, u8)] = &[
        (90, 99, 0x00), (100, 109, 0x10), (110, 129, 0x20), (130, 139, 0x01), (140, 149, 0x11),
        (150, 169, 0x21), (170, 179, 0x02), (180, 199, 0x12), (200, 219, 0x22), (220, 239, 0x03),
        (240, 249, 0x13), (250, 269, 0x23), (270, 299, 0x04), (300, 329, 0x14), (330, 359, 0x05),
        (360, 399, 0x15), (400, 449, 0x25), (450, 499, 0x06), (500, 549, 0x16), (550, 599, 0x07),
        (600, 649, 0x17), (650, 699, 0x08), (700, 749, 0x18), (750, 799, 0x09), (800, 849, 0x19),
        (850, 899, 0x29), (900, 949, 0x39), (950, 999, 0x0a), (1000, 1049, 0x1a),
        (1050, 1099, 0x2a), (1100, 1149, 0x3a), (1150, 1199, 0x0b), (1200, 1249, 0x1b),
        (1250, 1299, 0x2b), (1300, 1349, 0x3b), (1350, 1399, 0x0c), (1400, 1449, 0x1c),
        (1450, 1500, 0x2c),
    ];
    RANGES
        .iter()
        .find(|r| (r.0..=r.1).contains(&mbps))
        .map(|r| r.2)
        .ok_or("lane rate not supported")
}

/// Bring up the CSI host and D-PHY (`mipi_csi_hal_init` without the bridge part).
fn csi_host_init(lanes: u32, lane_mbps: u32) -> Result<(), &'static str> {
    let hs_freq = hs_freq_range(lane_mbps)?;
    // Host bus clock and reset (the `csi_host` claim).
    bit(CLK_SOC_CTRL1, 11, false);
    bit(CLK_SOC_CTRL1, 11, true);
    reset_pulse(RST_CSI_HOST);
    // D-PHY configuration clock: PLL_F20M.
    bit(CLK_REF_CTRL2, 8, true);
    field(CLK_PERI_CTRL03, 2, 2, 0);
    bit(CLK_PERI_CTRL03, 4, false);
    bit(CLK_PERI_CTRL03, 4, true);

    wr(HOST_PHY_SHUTDOWNZ, 0);
    wr(HOST_DPHY_RSTZ, 0);
    wr(HOST_CSI2_RESETN, 0);
    wr(HOST_PHY_TEST_CTRL1, 1 << 16);
    wr(HOST_PHY_TEST_CTRL0, 1); // testclr
    wr(HOST_PHY_TEST_CTRL0, 0);
    phy_write(0x44, hs_freq << 1);
    wr(HOST_PHY_SHUTDOWNZ, 1);
    wr(HOST_DPHY_RSTZ, 1);
    wr(HOST_CSI2_RESETN, 1);

    wr(HOST_N_LANES, lanes - 1);
    wr(HOST_VC_EXTENSION, 1); // 1 = virtual channel extension disabled
    wr(HOST_SCRAMBLING, 0);
    Ok(())
}

/// Clear and unmask all CSI host error interrupts.
fn csi_host_enable_errors() {
    for &(_, st, mask) in &HOST_ERR_INTS {
        let _ = rd(CSI_HOST + st);
        wr(CSI_HOST + st + 4, mask);
    }
}

/// CSI host error interrupt: clear the sources, return them as `ERR_*` flags.
pub fn csi_host_take_errors() -> u32 {
    let main = rd(HOST_INT_ST_MAIN);
    for &(b, st, _) in &HOST_ERR_INTS {
        if main & (1 << b) != 0 {
            let _ = rd(CSI_HOST + st);
        }
    }
    let mut flags = 0;
    if main & (1 << 0 | 1 << 16) != 0 {
        flags |= ERR_PHY;
    }
    if main & (1 << 1 | 1 << 7) != 0 {
        flags |= ERR_PACKET;
    }
    if main & (1 << 2 | 1 << 3) != 0 {
        flags |= ERR_FRAME;
    }
    if main & (1 << 4 | 1 << 5) != 0 {
        flags |= ERR_CRC;
    }
    if main & (1 << 6) != 0 {
        flags |= ERR_DATA_ID;
    }
    flags
}

// ---------------------------------------------------------------------------------------------
// CSI bridge (rev v1).
// ---------------------------------------------------------------------------------------------

const BRG_CSI_EN: usize = CSI_BRG + 0x04;
const BRG_DMA_REQ_CFG: usize = CSI_BRG + 0x08;
const BRG_BUF_FLOW_CTL: usize = CSI_BRG + 0x0c;
const BRG_DATA_TYPE_CFG: usize = CSI_BRG + 0x10;
const BRG_FRAME_CFG: usize = CSI_BRG + 0x14;
const BRG_ENDIAN_MODE: usize = CSI_BRG + 0x18;
const BRG_HOST_CTRL: usize = CSI_BRG + 0x40;

/// Bridge bus clock, reset, and the CSI host's clock, which the bridge gates (`mipi_csi_brg_claim`):
/// the host's registers fault until this is done.
fn csi_bridge_claim() {
    bit(CLK_SOC_CTRL1, 10, true);
    reset_pulse(RST_CSI_BRG);
    bit(BRG_HOST_CTRL, 0, true);
}

fn csi_bridge_init(width: u32, height: u32) {
    field(BRG_FRAME_CFG, 12, 12, width);
    field(BRG_FRAME_CFG, 0, 12, height);
    field(BRG_BUF_FLOW_CTL, 0, 14, 960);
    bit(BRG_ENDIAN_MODE, 0, false);
    field(BRG_DMA_REQ_CFG, 0, 12, 512);
    field(BRG_DATA_TYPE_CFG, 0, 6, 0x12);
    field(BRG_DATA_TYPE_CFG, 8, 6, 0x2f);
    // Color conversion (RAW8 in, RAW8 out) does not exist on rev v1: nothing to configure.
}

fn csi_bridge_enable(on: bool) {
    bit(BRG_CSI_EN, 0, on);
}

// ---------------------------------------------------------------------------------------------
// ISP, only as the input stage in front of the bridge (bypass).
// ---------------------------------------------------------------------------------------------

const ISP_CLK_EN: usize = ISP + 0x04;
const ISP_CNTL: usize = ISP + 0x08;
const ISP_FRAME_CFG: usize = ISP + 0x10;
const ISP_INT_ENA: usize = ISP + 0x6c;
const ISP_INT_CLR: usize = ISP + 0x70;
const ISP_YUV_FORMAT: usize = ISP + 0x234;

/// `esp_isp_new_processor` with `bypass_isp`, RAW8 from CSI, 80 MHz ISP clock.
fn isp_bypass_init(width: u32, height: u32, line_sync: bool) {
    bit(CLK_REF_CTRL1, 30, true); // PLL_F240M
    bit(CLK_PERI_CTRL25, 25, true);
    reset_pulse(RST_ISP);
    field(CLK_PERI_CTRL25, 23, 2, 1); // source: PLL_F240M
    field(CLK_PERI_CTRL26, 0, 8, 2); // / 3 = 80 MHz

    wr(ISP_CNTL, 0);
    field(ISP_CNTL, 27, 2, 0); // input: CSI
    bit(ISP_CNTL, 0, true); // mipi_data_en
    wr(ISP_INT_CLR, u32::MAX);
    wr(ISP_INT_ENA, 0);
    bit(ISP_CLK_EN, 0, true);
    field(ISP_FRAME_CFG, 0, 12, height - 1);
    field(ISP_FRAME_CFG, 12, 12, width / 4 - 1);
    field(ISP_FRAME_CFG, 27, 2, 0); // bayer mode (unused for mono)
    bit(ISP_FRAME_CFG, 29, line_sync); // hsync start packets
    bit(ISP_FRAME_CFG, 30, line_sync); // hsync end packets
    bit(ISP_YUV_FORMAT, 0, false);
}

// ---------------------------------------------------------------------------------------------
// DW-GDMA channel 0: CSI bridge FIFO -> frame buffer.
// ---------------------------------------------------------------------------------------------

const DMAC_CFG0: usize = DMAC + 0x10;
const DMAC_CHEN0: usize = DMAC + 0x18;
const DMAC_RESET0: usize = DMAC + 0x58;
const CH: usize = DMAC + 0x100; // channel 0
const CH_SAR: usize = CH;
const CH_DAR: usize = CH + 0x08;
const CH_BLOCK_TS: usize = CH + 0x10;
const CH_CTL0: usize = CH + 0x18;
const CH_CTL1: usize = CH + 0x1c;
const CH_CFG0: usize = CH + 0x20;
const CH_CFG1: usize = CH + 0x24;
const CH_SSTATAR0: usize = CH + 0x70;
const CH_INTSTATUS_ENABLE0: usize = CH + 0x80;
const CH_INTSTATUS0: usize = CH + 0x88;
const CH_INTSIGNAL_ENABLE0: usize = CH + 0x90;
const CH_INTCLEAR0: usize = CH + 0x98;
const CH_EVENT_DMA_TFR_DONE: u32 = 1 << 1;

/// Source: CSI FIFO on master 0, fixed address; destination: memory on master 1, incrementing;
/// both 64-bit wide, 512-item bursts (`csi_dma_transfer_config` in the IDF driver).
const CTL0: u32 = (0 << 0) | (1 << 2) | (1 << 4) | (0 << 6) | (3 << 8) | (3 << 11) | (8 << 14) | (8 << 18);
/// AXI burst length 16 on both sides.
const CTL1: u32 = (1 << 6) | (16 << 7) | (1 << 15) | (16 << 16);

static mut DMA_DST: u32 = 0;
static mut DMA_BLOCK_TS: u32 = 0;

fn dma_init() {
    bit(CLK_SOC_CTRL0, 13, true);
    bit(CLK_SOC_CTRL1, 5, true);
    reset_pulse(RST_GDMA);
    bit(DMAC_RESET0, 0, true);
    while rd(DMAC_RESET0) & 1 != 0 {}
    wr(DMAC_CFG0, 0b11); // dmac_en, int_en

    wr(DMAC_CHEN0, 0x100); // channel 0 disabled (write-enable bit 8)
    wr(CH_CFG0, 0); // contiguous source and destination blocks
    let cfg1 = 4 // tt_fc: peripheral to memory, the source (CSI) is the flow controller
        | (0 << 3) | (0 << 4) // hardware handshakes
        | (1 << 7) // src_per: CSI
        | (1 << 17) // priority
        | (4 << 23) | (4 << 27); // 5 outstanding requests each side
    wr(CH_CFG1, cfg1);
    wr(CH_SSTATAR0, CSI_BRG_MEM as u32);
    wr(CH_INTSTATUS_ENABLE0, u32::MAX);
    wr(CH_INTSIGNAL_ENABLE0, 0);
    wr(CH_INTCLEAR0, u32::MAX);
    wr(CH_INTSIGNAL_ENABLE0, CH_EVENT_DMA_TFR_DONE);
}

/// Program one block transfer of the whole frame into `dst` and enable the channel.
fn dma_start_block() {
    let (dst, ts) = unsafe { (DMA_DST, DMA_BLOCK_TS) };
    wr(CH_SAR, CSI_BRG_MEM as u32);
    wr(CH_SAR + 4, 0);
    wr(CH_DAR, dst);
    wr(CH_DAR + 4, 0);
    wr(CH_BLOCK_TS, ts);
    wr(CH_CTL0, CTL0);
    wr(CH_CTL1, CTL1);
    wr(DMAC_CHEN0, 0x101);
}

/// DMA interrupt: returns true when a frame transfer completed (the channel was then restarted on
/// the same buffer, as soon as possible: the next frame's data is already arriving).
#[inline(always)]
pub fn dma_isr_restart() -> bool {
    let st = rd(CH_INTSTATUS0);
    wr(CH_INTCLEAR0, st);
    if st & CH_EVENT_DMA_TFR_DONE == 0 {
        return false;
    }
    dma_start_block();
    true
}

// ---------------------------------------------------------------------------------------------
// The whole receive path.
// ---------------------------------------------------------------------------------------------

pub struct CsiConfig {
    pub width: u32,
    pub height: u32,
    pub lanes: u32,
    pub lane_mbps: u32,
    pub line_sync: bool,
}

/// Configure host, bridge, ISP and DMA (`esp_cam_new_csi_ctlr` + `esp_isp_new_processor`). The
/// LDO must already be on. Nothing is received until `start`.
pub fn csi_init(cfg: &CsiConfig, buf: *mut u8, len: usize) -> Result<(), &'static str> {
    let bytes = (cfg.width * cfg.height) as usize; // RAW8
    if len < bytes || bytes % 8 != 0 || buf as usize % 64 != 0 {
        return Err("frame buffer too small or misaligned");
    }
    unsafe {
        DMA_DST = buf as u32;
        DMA_BLOCK_TS = (bytes / 8 - 1) as u32;
    }
    csi_bridge_claim();
    csi_host_init(cfg.lanes, cfg.lane_mbps)?;
    csi_bridge_init(cfg.width, cfg.height);
    dma_init();
    csi_host_enable_errors();
    isp_bypass_init(cfg.width, cfg.height, cfg.line_sync);
    Ok(())
}

/// Start receiving (`esp_cam_ctlr_start`): DMA armed on the buffer, then the bridge enabled.
pub fn csi_start() {
    dma_start_block();
    csi_bridge_enable(true);
}

// ---------------------------------------------------------------------------------------------
// SYSTIMER comparator 2 on unit 0 (16 MHz, the time base of `esp_hal::time::Instant`).
// ---------------------------------------------------------------------------------------------

const ST_CONF: usize = SYSTIMER;
const ST_TARGET2_HI: usize = SYSTIMER + 0x2c;
const ST_TARGET2_LO: usize = SYSTIMER + 0x30;
const ST_TARGET2_CONF: usize = SYSTIMER + 0x3c;
const ST_COMP2_LOAD: usize = SYSTIMER + 0x58;
const ST_INT_ENA: usize = SYSTIMER + 0x64;
const ST_INT_CLR: usize = SYSTIMER + 0x6c;
pub const TICKS_PER_US: u64 = 16;

pub fn alarm_init() {
    wr(ST_TARGET2_CONF, 0); // one-shot, unit 0
    alarm_set(u64::MAX); // nothing pending: a comparator left at 0 would match right away
    bit(ST_CONF, 22, true); // target2_work_en
    wr(ST_INT_CLR, 1 << 2);
    bit(ST_INT_ENA, 2, true);
}

/// Fire the alarm interrupt when the unit 0 counter reaches `ticks`.
#[inline(always)]
pub fn alarm_set(ticks: u64) {
    wr(ST_TARGET2_HI, (ticks >> 32) as u32 & 0xf_ffff);
    wr(ST_TARGET2_LO, ticks as u32);
    wr(ST_COMP2_LOAD, 1);
}

#[inline(always)]
pub fn alarm_clear() {
    wr(ST_INT_CLR, 1 << 2);
}

// ---------------------------------------------------------------------------------------------
// L1 data cache maintenance (shared by both cores), through the ROM.
// ---------------------------------------------------------------------------------------------

const CACHE_MAP_L1_DCACHE: u32 = 1 << 4;

unsafe extern "C" {
    fn Cache_Invalidate_Addr(map: u32, addr: u32, size: u32) -> i32;
    fn Cache_WriteBack_Addr(map: u32, addr: u32, size: u32) -> i32;
}

/// Drop cached lines of a range: the next reads come from memory (`ESP_CACHE_MSYNC_FLAG_DIR_M2C`).
#[inline(always)]
pub fn cache_invalidate(addr: *const u8, len: usize) {
    unsafe { Cache_Invalidate_Addr(CACHE_MAP_L1_DCACHE, addr as u32, len as u32) };
}

/// Write dirty lines back to memory, then drop them.
#[inline(always)]
pub fn cache_writeback_invalidate(addr: *const u8, len: usize) {
    unsafe {
        Cache_WriteBack_Addr(CACHE_MAP_L1_DCACHE, addr as u32, len as u32);
        Cache_Invalidate_Addr(CACHE_MAP_L1_DCACHE, addr as u32, len as u32);
    }
}
