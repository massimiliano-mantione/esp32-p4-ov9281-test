//! Bare-metal MIPI CSI receive path of the ESP32-P4, for chip revision < v3 (this board: v1.3):
//! MIPI PHY LDO, CSI host + D-PHY, CSI bridge, ISP in bypass, DW-GDMA channel 0 into memory
//! (single-block or a circular ring of slice buffers), and L1 cache maintenance.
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
const BRG_INT_RAW: usize = CSI_BRG + 0x1c;
const BRG_INT_CLR: usize = CSI_BRG + 0x20;
const BRG_DMABLK_SIZE: usize = CSI_BRG + 0x30;
const BRG_HOST_CTRL: usize = CSI_BRG + 0x40;

/// Bridge bus clock, reset, and the CSI host's clock, which the bridge gates (`mipi_csi_brg_claim`):
/// the host's registers fault until this is done.
fn csi_bridge_claim() {
    bit(CLK_SOC_CTRL1, 10, true);
    reset_pulse(RST_CSI_BRG);
    bit(BRG_HOST_CTRL, 0, true);
}

fn csi_bridge_init(width: u32, height: u32, burst_words: u32, block_bursts: u32) {
    field(BRG_FRAME_CFG, 12, 12, width);
    field(BRG_FRAME_CFG, 0, 12, height);
    field(BRG_BUF_FLOW_CTL, 0, 14, 960);
    bit(BRG_ENDIAN_MODE, 0, false);
    field(BRG_DMA_REQ_CFG, 0, 12, burst_words);
    field(BRG_DMABLK_SIZE, 0, 13, block_bursts);
    wr(BRG_INT_CLR, u32::MAX);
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

/// `esp_isp_new_processor` with `bypass_isp`, RAW8 from CSI, ISP clock PLL_F240M / (div + 1).
fn isp_bypass_init(width: u32, height: u32, line_sync: bool, div: u32) {
    bit(CLK_REF_CTRL1, 30, true); // PLL_F240M
    bit(CLK_PERI_CTRL25, 25, true);
    reset_pulse(RST_ISP);
    field(CLK_PERI_CTRL25, 23, 2, 1); // source: PLL_F240M
    field(CLK_PERI_CTRL26, 0, 8, div); // 2: / 3 = 80 MHz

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
// DW-GDMA channel 0: CSI bridge FIFO -> memory.
//
// The CSI bridge is the flow controller: it ends a DMA block after `dmablk_size` of its bursts
// (`burst_words` 64-bit words each), or at the end of a frame. Two modes:
//   - single block (`dma_single`): one block per frame into one buffer, restarted by
//     `dma_isr` (the original program's mode);
//   - slice ring (`dma_ring`): linked-list multi-block transfer through a circular list of
//     `RING_MAX` at most items, one per slice buffer. The controller moves on to the next item
//     by itself; each block raises a block-done interrupt, and `dma_isr` validates the item just
//     consumed again (the controller clears the valid bit when it writes the item back).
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
const CH_LLP0: usize = CH + 0x28;
const CH_STATUS0: usize = CH + 0x30;
const CH_BLK_TFR_RESUMEREQ0: usize = CH + 0x48;
const CH_SSTATAR0: usize = CH + 0x70;
const CH_INTSTATUS_ENABLE0: usize = CH + 0x80;
const CH_INTSTATUS0: usize = CH + 0x88;
const CH_INTSIGNAL_ENABLE0: usize = CH + 0x90;
const CH_INTCLEAR0: usize = CH + 0x98;
pub const CH_EVENT_BLOCK_TFR_DONE: u32 = 1 << 0;
pub const CH_EVENT_DMA_TFR_DONE: u32 = 1 << 1;
/// "Shadow register or LLI invalid" error: the controller fetched an item whose valid bit was
/// clear, and suspended the channel until `BLK_TFR_RESUMEREQ`.
pub const CH_EVENT_LLI_INVALID: u32 = 1 << 13;

/// Source: CSI FIFO on master 0, fixed address; destination: memory on master 1, incrementing;
/// both 64-bit wide; bursts of `burst_words` items (msize code = log2(burst) - 1: 512 -> 8).
const fn ctl0(burst_words: u32) -> u32 {
    let msize = burst_words.trailing_zeros() - 1;
    (0 << 0) | (1 << 2) | (1 << 4) | (0 << 6) | (3 << 8) | (3 << 11) | (msize << 14) | (msize << 18)
}
/// AXI burst length 16 on both sides.
const CTL1: u32 = (1 << 6) | (16 << 7) | (1 << 15) | (16 << 16);
const CTL1_IOC_BLKTFR: u32 = 1 << 26;
const CTL1_LLI_VALID: u32 = 1 << 31;

/// Non-cacheable alias of internal RAM (how ESP-IDF's DW-GDMA driver writes link-list items).
const NON_CACHE_OFFSET: usize = 0x4000_0000;

/// One link-list item, as the controller reads and writes it back (64-byte aligned).
#[repr(C, align(64))]
#[derive(Clone, Copy)]
struct Lli {
    sar: [u32; 2],
    dar: [u32; 2],
    block_ts: u32,
    _r0: u32,
    llp: [u32; 2],
    ctl: [u32; 2],
    sstat: u32,
    dstat: u32,
    status: [u32; 2],
    _r1: [u32; 2],
}

pub const RING_MAX: usize = 16;
static mut LLIS: [Lli; RING_MAX] = [Lli {
    sar: [0; 2],
    dar: [0; 2],
    block_ts: 0,
    _r0: 0,
    llp: [0; 2],
    ctl: [0; 2],
    sstat: 0,
    dstat: 0,
    status: [0; 2],
    _r1: [0; 2],
}; RING_MAX];

/// The LLI `i`, through the non-cacheable alias.
fn lli_nc(i: usize) -> *mut Lli {
    unsafe { ((&raw mut LLIS[i]) as usize + NON_CACHE_OFFSET) as *mut Lli }
}

struct DmaState {
    dst: u32,
    block_ts: u32,
    ctl0: u32,
    /// Slice ring: number of items (0 = single-block mode) and the next one to complete.
    ring: usize,
    next: usize,
}
static mut DMA: DmaState = DmaState { dst: 0, block_ts: 0, ctl0: 0, ring: 0, next: 0 };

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
    // Block and transfer done, and the error bits (not the per-transaction "transcomp" bits).
    wr(CH_INTSTATUS_ENABLE0, 0x003f_7fe3);
    wr(CH_INTSIGNAL_ENABLE0, 0);
    wr(CH_INTCLEAR0, u32::MAX);
}

/// Program one block transfer of the whole frame into `dst` and enable the channel.
fn dma_start_block() {
    let s = unsafe { &*(&raw const DMA) };
    wr(CH_SAR, CSI_BRG_MEM as u32);
    wr(CH_SAR + 4, 0);
    wr(CH_DAR, s.dst);
    wr(CH_DAR + 4, 0);
    wr(CH_BLOCK_TS, s.block_ts);
    wr(CH_CTL0, s.ctl0);
    wr(CH_CTL1, CTL1);
    wr(DMAC_CHEN0, 0x101);
}

/// Single-block mode: every frame (or bridge block) goes to `dst` (at most `bytes`).
pub fn dma_single(dst: *mut u8, bytes: usize, burst_words: u32) {
    unsafe {
        DMA = DmaState { dst: dst as u32, block_ts: (bytes / 8 - 1) as u32, ctl0: ctl0(burst_words), ring: 0, next: 0 };
    }
    wr(CH_INTCLEAR0, u32::MAX);
    wr(CH_INTSIGNAL_ENABLE0, CH_EVENT_DMA_TFR_DONE | CH_EVENT_BLOCK_TFR_DONE);
}

/// Slice-ring mode: block i of the stream goes to `slots[i % slots.len()]` (`bytes` each, the
/// bridge's block size). Link-list items are circular, none is ever the last one.
pub fn dma_ring(slots: &[*mut u8], bytes: usize, burst_words: u32) {
    assert!(slots.len() >= 2 && slots.len() <= RING_MAX && bytes % 8 == 0);
    let n = slots.len();
    for (i, &slot) in slots.iter().enumerate() {
        let next = unsafe { (&raw const LLIS[(i + 1) % n]) as u32 };
        let item = Lli {
            sar: [CSI_BRG_MEM as u32, 0],
            dar: [slot as u32, 0],
            block_ts: (bytes / 8 - 1) as u32,
            _r0: 0,
            llp: [next | 1, 0], // lms = 1: items are fetched through master 1 (memory)
            ctl: [ctl0(burst_words), CTL1 | CTL1_IOC_BLKTFR | CTL1_LLI_VALID],
            sstat: 0,
            dstat: 0,
            status: [0; 2],
            _r1: [0; 2],
        };
        unsafe { ptr::write_volatile(lli_nc(i), item) };
    }
    unsafe {
        DMA = DmaState { dst: 0, block_ts: 0, ctl0: 0, ring: n, next: 0 };
    }
    // Drop any cached copy of the items: the controller reads memory.
    cache_invalidate((&raw const LLIS).cast(), core::mem::size_of::<[Lli; RING_MAX]>());
    wr(CH_CFG0, 0b1111); // linked-list multi-block on both sides
    wr(CH_INTCLEAR0, u32::MAX);
    wr(CH_INTSIGNAL_ENABLE0, CH_EVENT_BLOCK_TFR_DONE | CH_EVENT_DMA_TFR_DONE | CH_EVENT_LLI_INVALID);
}

fn dma_start() {
    let s = unsafe { &*(&raw const DMA) };
    if s.ring == 0 {
        dma_start_block();
    } else {
        wr(CH_LLP0, unsafe { (&raw const LLIS[0]) as u32 } | 1);
        wr(CH_LLP0 + 4, 0);
        wr(DMAC_CHEN0, 0x101);
    }
}

/// What a DMA interrupt meant.
#[derive(Clone, Copy, Default)]
pub struct DmaEvent {
    /// Raw channel status (`CH_EVENT_*`).
    pub status: u32,
    /// Single-block mode: a block ended and the channel was restarted on the same buffer.
    pub restarted: bool,
    /// Slice-ring mode: number of blocks that completed (normally 1).
    pub blocks: u32,
    /// Bytes of the block, from the channel status (single-block mode only), or 0.
    pub block_bytes: u32,
}

/// DMA interrupt: acknowledge, restart (single block) or keep the ring valid (slice ring).
#[inline(always)]
pub fn dma_isr() -> DmaEvent {
    let st = rd(CH_INTSTATUS0);
    wr(CH_INTCLEAR0, st);
    let s = unsafe { &mut *(&raw mut DMA) };
    let mut ev = DmaEvent { status: st, ..Default::default() };
    if s.ring == 0 {
        if st & (CH_EVENT_DMA_TFR_DONE | CH_EVENT_BLOCK_TFR_DONE) != 0 {
            ev.block_bytes = (rd(CH_STATUS0) & 0x3f_ffff) * 8;
            dma_start_block();
            ev.restarted = true;
        }
        return ev;
    }
    if st & CH_EVENT_BLOCK_TFR_DONE != 0 {
        // Every item whose block completed has its valid bit cleared by the write-back: count
        // them (normally exactly one) and validate them again.
        let mut n = 0;
        while n < s.ring as u32 {
            let item = lli_nc(s.next);
            let ctl_hi = unsafe { ptr::read_volatile(&raw const (*item).ctl[1]) };
            if ctl_hi & CTL1_LLI_VALID != 0 {
                break;
            }
            unsafe { ptr::write_volatile(&raw mut (*item).ctl[1], ctl_hi | CTL1_LLI_VALID) };
            s.next = (s.next + 1) % s.ring;
            n += 1;
        }
        ev.blocks = n;
    }
    if st & CH_EVENT_LLI_INVALID != 0 {
        wr(CH_BLK_TFR_RESUMEREQ0, 1); // the item is valid again now
    }
    ev
}

/// Debugging: (channel status low word, current link-list pointer, destination address).
pub fn dma_debug() -> (u32, u32, u32) {
    (rd(CH_STATUS0), rd(CH_LLP0), rd(CH_DAR))
}

/// Debugging: (ctl high word, status low word) of link-list item `i`, as written back.
pub fn lli_debug(i: usize) -> (u32, u32) {
    let item = lli_nc(i);
    unsafe { (ptr::read_volatile(&raw const (*item).ctl[1]), ptr::read_volatile(&raw const (*item).status[0])) }
}

/// Address of link-list item 0 (as the controller sees it).
pub fn lli_base() -> u32 {
    unsafe { (&raw const LLIS[0]) as u32 }
}

/// Raw interrupt status of the channel, without clearing it (for polling).
pub fn dma_status() -> u32 {
    rd(CH_INTSTATUS0)
}

pub fn dma_stop() {
    wr(DMAC_CHEN0, 0x100);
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
    /// CSI bridge burst, in 64-bit words (a power of 2: the DMA's burst follows it).
    pub burst_words: u32,
    /// Bursts per DMA block (the bridge ends a block after this many, or at the end of a frame).
    pub block_bursts: u32,
    /// ISP clock = PLL_F240M / (isp_div + 1).
    pub isp_div: u32,
}

/// Configure host, bridge, ISP and DMA (`esp_cam_new_csi_ctlr` + `esp_isp_new_processor`). The
/// LDO must already be on. Then choose the DMA mode (`dma_single` or `dma_ring`); nothing is
/// received until `csi_start`.
pub fn csi_init(cfg: &CsiConfig) -> Result<(), &'static str> {
    if !cfg.burst_words.is_power_of_two() || !(4..=512).contains(&cfg.burst_words) || cfg.block_bursts >= 8192 {
        return Err("unsupported burst or block size");
    }
    csi_bridge_claim();
    csi_host_init(cfg.lanes, cfg.lane_mbps)?;
    csi_bridge_init(cfg.width, cfg.height, cfg.burst_words, cfg.block_bursts);
    dma_init();
    m2m_init();
    csi_host_enable_errors();
    isp_bypass_init(cfg.width, cfg.height, cfg.line_sync, cfg.isp_div);
    Ok(())
}

/// Start receiving (`esp_cam_ctlr_start`): DMA armed, then the bridge enabled.
pub fn csi_start() {
    dma_start();
    csi_bridge_enable(true);
}

pub fn csi_stop() {
    csi_bridge_enable(false);
    dma_stop();
}

/// Bridge FIFO fill level (64-bit words) and raw interrupt status (overruns etc.).
pub fn bridge_debug() -> (u32, u32) {
    (get_field(BRG_BUF_FLOW_CTL, 16, 14), rd(BRG_INT_RAW))
}

// ---------------------------------------------------------------------------------------------
// L1 data cache maintenance (shared by both cores), through the ROM.
// ---------------------------------------------------------------------------------------------

const CACHE_MAP_L1_DCACHE: u32 = 1 << 4;
const CACHE_MAP_L2_CACHE: u32 = 1 << 5;

unsafe extern "C" {
    fn Cache_Invalidate_Addr(map: u32, addr: u32, size: u32) -> i32;
    fn Cache_WriteBack_Addr(map: u32, addr: u32, size: u32) -> i32;
}

/// Drop cached lines of a range: the next reads come from memory (`ESP_CACHE_MSYNC_FLAG_DIR_M2C`).
#[inline(always)]
pub fn cache_invalidate(addr: *const u8, len: usize) {
    unsafe { Cache_Invalidate_Addr(CACHE_MAP_L1_DCACHE, addr as u32, len as u32) };
}

/// Write dirty lines back to memory through L1 and L2 (PSRAM: for a DMA or the other core).
#[inline(always)]
pub fn cache_writeback_l1_l2(addr: *const u8, len: usize) {
    unsafe { Cache_WriteBack_Addr(CACHE_MAP_L1_DCACHE | CACHE_MAP_L2_CACHE, addr as u32, len as u32) };
}

/// Drop the cached lines of a range in L1 and L2, without writing them back (PSRAM written by a
/// DMA: the range must hold no dirty lines).
#[inline(always)]
pub fn cache_invalidate_l1_l2(addr: *const u8, len: usize) {
    unsafe { Cache_Invalidate_Addr(CACHE_MAP_L1_DCACHE | CACHE_MAP_L2_CACHE, addr as u32, len as u32) };
}

/// Write dirty lines of a range back to memory (L1 only: internal RAM, for a DMA to read).
#[inline(always)]
pub fn cache_writeback(addr: *const u8, len: usize) {
    unsafe { Cache_WriteBack_Addr(CACHE_MAP_L1_DCACHE, addr as u32, len as u32) };
}

/// Write dirty lines back to memory, then drop them.
#[inline(always)]
pub fn cache_writeback_invalidate(addr: *const u8, len: usize) {
    unsafe {
        Cache_WriteBack_Addr(CACHE_MAP_L1_DCACHE, addr as u32, len as u32);
        Cache_Invalidate_Addr(CACHE_MAP_L1_DCACHE, addr as u32, len as u32);
    }
}

// ---------------------------------------------------------------------------------------------
// DW-GDMA channel 1: memory -> memory copies (internal RAM -> PSRAM slots), as linked-list chains
// of single blocks. The controller is reset by `csi_init` (`dma_init`), which also configures
// this channel again (`m2m_init`): a chain in flight then is lost (restart it).
// ---------------------------------------------------------------------------------------------

const CH1: usize = DMAC + 0x200;
const CH1_CFG0: usize = CH1 + 0x20;
const CH1_CFG1: usize = CH1 + 0x24;
const CH1_LLP0: usize = CH1 + 0x28;
const CH1_INTSTATUS_ENABLE0: usize = CH1 + 0x80;
const CH1_INTSTATUS0: usize = CH1 + 0x88;
const CH1_INTSIGNAL_ENABLE0: usize = CH1 + 0x90;
const CH1_INTCLEAR0: usize = CH1 + 0x98;
/// Both sides memory (master 1), incrementing, 64-bit wide, bursts of 16 items.
const M2M_CTL0: u32 = (1 << 0) | (1 << 2) | (0 << 4) | (0 << 6) | (3 << 8) | (3 << 11) | (3 << 14) | (3 << 18);
const CTL1_LLI_LAST: u32 = 1 << 30;

/// Link-list items of one chain.
pub const M2M_ITEMS: usize = 32;
static mut M2M_LLIS: [Lli; M2M_ITEMS] = [Lli {
    sar: [0; 2],
    dar: [0; 2],
    block_ts: 0,
    _r0: 0,
    llp: [0; 2],
    ctl: [0; 2],
    sstat: 0,
    dstat: 0,
    status: [0; 2],
    _r1: [0; 2],
}; M2M_ITEMS];

fn m2m_lli_nc(i: usize) -> *mut Lli {
    unsafe { ((&raw mut M2M_LLIS[i]) as usize + NON_CACHE_OFFSET) as *mut Lli }
}

/// One copy: `len` bytes (a multiple of 8, addresses 8-byte aligned).
#[derive(Clone, Copy, Debug)]
pub struct M2mCopy {
    pub src: *const u8,
    pub dst: *mut u8,
    pub len: usize,
}

fn m2m_init() {
    wr(DMAC_CHEN0, 0x200); // channel 1 disabled (write-enable bit 9)
    wr(CH1_CFG0, 0b1111); // linked-list multi-block on both sides
    let cfg1 = 0 // tt_fc: memory to memory, the controller is the flow controller
        | (1 << 3) | (1 << 4) // software handshakes (unused for memory)
        | (0 << 17) // priority below the camera's channel 0
        | (4 << 23) | (4 << 27);
    wr(CH1_CFG1, cfg1);
    wr(CH1_INTSTATUS_ENABLE0, 0x003f_7fe3);
    wr(CH1_INTSIGNAL_ENABLE0, 0); // polled
    wr(CH1_INTCLEAR0, u32::MAX);
}

/// Start a chain of `copies` (at most `M2M_ITEMS`) on channel 1, which must be idle.
pub fn m2m_start(copies: impl Iterator<Item = M2mCopy>) -> usize {
    let mut n = 0;
    for (i, c) in copies.take(M2M_ITEMS).enumerate() {
        let item = Lli {
            sar: [c.src as u32, 0],
            dar: [c.dst as u32, 0],
            block_ts: (c.len / 8 - 1) as u32,
            _r0: 0,
            llp: [(unsafe { (&raw const M2M_LLIS[(i + 1).min(M2M_ITEMS - 1)]) as u32 }) | 1, 0],
            ctl: [M2M_CTL0, CTL1 | CTL1_LLI_VALID],
            sstat: 0,
            dstat: 0,
            status: [0; 2],
            _r1: [0; 2],
        };
        unsafe { ptr::write_volatile(m2m_lli_nc(i), item) };
        n = i + 1;
    }
    if n == 0 {
        return 0;
    }
    unsafe {
        let last = m2m_lli_nc(n - 1);
        let ctl1 = ptr::read_volatile(&raw const (*last).ctl[1]);
        ptr::write_volatile(&raw mut (*last).ctl[1], ctl1 | CTL1_LLI_LAST);
    }
    wr(CH1_INTCLEAR0, u32::MAX);
    wr(CH1_LLP0, unsafe { (&raw const M2M_LLIS[0]) as u32 } | 1);
    wr(CH1_LLP0 + 4, 0);
    wr(DMAC_CHEN0, 0x202);
    n
}

/// True while channel 1 runs a chain.
pub fn m2m_busy() -> bool {
    rd(DMAC_CHEN0) & 2 != 0
}

/// Channel 1's interrupt status (the error bits: 0x003f_7fe0), cleared.
pub fn m2m_take_status() -> u32 {
    let st = rd(CH1_INTSTATUS0);
    wr(CH1_INTCLEAR0, st);
    st
}

// ---------------------------------------------------------------------------------------------
// DW-GDMA channel 2: core 0's reads of the PSRAM slots into internal RAM (one block at a time).
// Core 0 reading PSRAM through the cache tears camera-core frames even at ~300 KB/s; a DMA
// read does not go through the cache. Configured at each start: `csi_init` (on the camera core)
// resets the controller, which then loses a read in flight (`m2m2_wait` times out: retry).
// ---------------------------------------------------------------------------------------------

const CH2: usize = DMAC + 0x300;
const CH2_CFG0: usize = CH2 + 0x20;
const CH2_CFG1: usize = CH2 + 0x24;
const CH2_LLP0: usize = CH2 + 0x28;
const CH2_INTSTATUS_ENABLE0: usize = CH2 + 0x80;
const CH2_INTSTATUS0: usize = CH2 + 0x88;
const CH2_INTSIGNAL_ENABLE0: usize = CH2 + 0x90;
const CH2_INTCLEAR0: usize = CH2 + 0x98;

static mut M2M2_LLI: Lli = Lli {
    sar: [0; 2],
    dar: [0; 2],
    block_ts: 0,
    _r0: 0,
    llp: [0; 2],
    ctl: [0; 2],
    sstat: 0,
    dstat: 0,
    status: [0; 2],
    _r1: [0; 2],
};

/// Start copying `len` bytes (a multiple of 8, 8-byte aligned) from `src` to `dst` (internal
/// RAM) on channel 2, which must be idle. The caller invalidates `dst` (L1) when it is done.
pub fn m2m2_start(src: *const u8, dst: *mut u8, len: usize) {
    wr(DMAC_CHEN0, 0x400); // channel 2 disabled (write-enable bit 10)
    wr(CH2_CFG0, 0b1111);
    wr(CH2_CFG1, (1 << 3) | (1 << 4) | (4 << 23) | (4 << 27));
    wr(CH2_INTSTATUS_ENABLE0, 0x003f_7fe3);
    wr(CH2_INTSIGNAL_ENABLE0, 0);
    let item = Lli {
        sar: [src as u32, 0],
        dar: [dst as u32, 0],
        block_ts: (len / 8 - 1) as u32,
        _r0: 0,
        llp: [0, 0],
        ctl: [M2M_CTL0, CTL1 | CTL1_LLI_VALID | CTL1_LLI_LAST],
        sstat: 0,
        dstat: 0,
        status: [0; 2],
        _r1: [0; 2],
    };
    let nc = ((&raw mut M2M2_LLI) as usize + NON_CACHE_OFFSET) as *mut Lli;
    unsafe { ptr::write_volatile(nc, item) };
    wr(CH2_INTCLEAR0, u32::MAX);
    wr(CH2_LLP0, (&raw const M2M2_LLI) as u32 | 1);
    wr(CH2_LLP0 + 4, 0);
    wr(DMAC_CHEN0, 0x404);
}

/// True while channel 2 runs.
pub fn m2m2_busy() -> bool {
    rd(DMAC_CHEN0) & 4 != 0
}

/// Channel 2's interrupt status (the error bits: 0x003f_7fe0), cleared.
pub fn m2m2_take_status() -> u32 {
    let st = rd(CH2_INTSTATUS0);
    wr(CH2_INTCLEAR0, st);
    st
}
