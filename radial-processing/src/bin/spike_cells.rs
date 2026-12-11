//! Spike: cell edgels on the board (src/cells.rs, asm/cells_pie.S) against the host spec
//! (tools/cellref.py), and their cost.
//!
//! Needs the vectors: `python3 tools/cellref.py export` (writes scratchpad/vectors/*.raw, *.exp
//! and src/cell_tables.rs). For each test frame (448x400 raw, copied to internal RAM):
//! 1. block sums of the whole frame (PIE) -> thresholds (as the next frame would use them; here
//!    the frame's own, like the vectors);
//! 2. the whole pass, scalar reference then PIE, block row by block row as the slice pipeline
//!    would run it (blocks of row j, their moments, then the cells of row j - 1);
//! 3. checks: thresholds byte for byte, every block row's bitmaps and sums and every cell row by
//!    FNV-1a hash, the counts; then cycles per phase (second, cache-hot run).

#![no_std]
#![no_main]

#[path = "../console.rs"]
mod console;
#[path = "../cells.rs"]
mod cells;

use cells::{BlockRow, CellCounts, Thresholds, TileStats};
use esp_hal::{
    clock::{ClockConfig, ll::*},
    main,
};

esp_bootloader_esp_idf::esp_app_desc!();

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

const W: usize = 448;
const H: usize = 400;
const BW: usize = W / 4;
const BH: usize = H / 4;
const NT: usize = W / cells::TILE;

struct Vector {
    name: &'static str,
    raw: &'static [u8],
    exp: &'static [u8],
}

static VECTORS: [Vector; 3] = [
    Vector {
        name: "dump11a_f00",
        raw: include_bytes!("../../scratchpad/vectors/dump11a_f00.raw"),
        exp: include_bytes!("../../scratchpad/vectors/dump11a_f00.exp"),
    },
    Vector {
        name: "dump8f_f00",
        raw: include_bytes!("../../scratchpad/vectors/dump8f_f00.raw"),
        exp: include_bytes!("../../scratchpad/vectors/dump8f_f00.exp"),
    },
    Vector {
        name: "dump7f_f00",
        raw: include_bytes!("../../scratchpad/vectors/dump7f_f00.raw"),
        exp: include_bytes!("../../scratchpad/vectors/dump7f_f00.exp"),
    },
];

#[repr(C, align(16))]
struct Bufs {
    frame: [u8; W * H],
    black: [u16; BW * BH],
    notblack: [u16; BW * BH],
    white: [u16; BW * BH],
    sums: [u16; BW * BH],
    count: [u8; CS * BH],
    cand: [u8; CS],
    edgels: [u8; ES * (BH - 1)],
}

/// Stride of the edgel rows (BW - 1 cells, rounded up to 4).
const ES: usize = (BW - 1).next_multiple_of(4);
/// Stride of the black-count rows: BW rounded up to 16, plus the 16 bytes cand_pie reads past.
const CS: usize = BW.next_multiple_of(16) + 16;

#[unsafe(link_section = ".high_ram")]
static mut BUFS: Bufs = Bufs {
    frame: [0; W * H],
    black: [0; BW * BH],
    notblack: [0; BW * BH],
    white: [0; BW * BH],
    sums: [0; BW * BH],
    count: [0; CS * BH],
    cand: [0; CS],
    edgels: [0; ES * (BH - 1)],
};

static mut TH: Thresholds = Thresholds::new();
static mut TH2: Thresholds = Thresholds::new();
static mut STATS: TileStats = TileStats::new();

#[inline(always)]
fn mcycle() -> u32 {
    let c: u32;
    unsafe { core::arch::asm!("csrr {0}, mcycle", out(reg) c) };
    c
}

fn fnv1a(bytes: impl Iterator<Item = u8>) -> u32 {
    let mut h = 0x811C_9DC5u32;
    for b in bytes {
        h = (h ^ b as u32).wrapping_mul(0x0100_0193);
    }
    h
}

fn hash16(v: &[u16]) -> u32 {
    fnv1a(v.iter().flat_map(|x| x.to_le_bytes()))
}

fn word(exp: &[u8], i: usize) -> u32 {
    u32::from_le_bytes([exp[4 * i], exp[4 * i + 1], exp[4 * i + 2], exp[4 * i + 3]])
}

/// Cycles per phase of one pass.
#[derive(Default, Clone, Copy)]
struct Phases {
    blocks: u32,
    cand: u32,
    cells: u32,
}

/// The whole pass over the frame, block row by block row.
fn pass(b: &mut Bufs, th: &Thresholds, st: &mut TileStats, pie: bool) -> (CellCounts, Phases) {
    let mut counts = CellCounts::default();
    let mut ph = Phases::default();
    for j in 0..BH {
        let c0 = mcycle();
        st.begin_row(j, NT);
        let r = j * BW..(j + 1) * BW;
        let src = &b.frame[j * 4 * W..];
        let f = if pie { cells::block_row_pie } else { cells::block_row_ref };
        f(src, W, NT, th.row(j), &mut b.black[r.clone()], &mut b.notblack[r.clone()], &mut b.white[r.clone()], &mut b.count[j * CS..(j + 1) * CS], &mut b.sums[r], st);
        st.end_row(j, BH);
        let c1 = mcycle();
        let mut c2 = c1;
        if j > 0 {
            let (top, bot) = b.count[(j - 1) * CS..(j + 1) * CS].split_at(CS);
            let f = if pie { cells::cand_pie } else { cells::cand_ref };
            f(top, bot, BW - 1, &mut b.cand);
            c2 = mcycle();
            let (t, u) = ((j - 1) * BW..j * BW, j * BW..(j + 1) * BW);
            let top = BlockRow { black: &b.black[t.clone()], notblack: &b.notblack[t.clone()], white: &b.white[t] };
            let bot = BlockRow { black: &b.black[u.clone()], notblack: &b.notblack[u.clone()], white: &b.white[u] };
            cells::cell_row(&top, &bot, &b.cand, BW - 1, &mut b.edgels[(j - 1) * ES..j * ES], &mut counts);
        }
        let c3 = mcycle();
        ph.blocks += c1.wrapping_sub(c0);
        ph.cand += c2.wrapping_sub(c1);
        ph.cells += c3.wrapping_sub(c2);
    }
    (counts, ph)
}

/// Compare a pass's results with the vector; returns the number of mismatching rows/fields.
fn check(v: &Vector, b: &Bufs, th: &Thresholds, counts: &CellCounts, what: &str) -> u32 {
    let e = v.exp;
    let mut bad = 0;
    if word(e, 0) != 0x3156_4543 || word(e, 1) as usize != BW || word(e, 2) as usize != BH {
        println!("  {what}: bad vector header");
        return 1;
    }
    let (tx, ty) = (word(e, 3) as usize, word(e, 4) as usize);
    let nt = tx * ty;
    let tbl = &e[32..32 + 3 * nt];
    if th.tx != tx || th.ty != ty || th.tb[..nt] != tbl[..nt] || th.tn1[..nt] != tbl[nt..2 * nt] || th.tw1[..nt] != tbl[2 * nt..] {
        println!("  {what}: thresholds differ");
        bad += 1;
    }
    let base = (32 + 3 * nt).div_ceil(4);
    let names = ["black", "notblack", "white", "sums"];
    let mut first = true;
    for j in 0..BH {
        let r = j * BW..(j + 1) * BW;
        let got = [hash16(&b.black[r.clone()]), hash16(&b.notblack[r.clone()]), hash16(&b.white[r.clone()]), hash16(&b.sums[r])];
        for k in 0..4 {
            if got[k] != word(e, base + 4 * j + k) {
                bad += 1;
                if first {
                    println!("  {what}: first difference: block row {j} {}", names[k]);
                    first = false;
                }
            }
        }
    }
    let ebase = base + 4 * BH;
    for j in 0..BH - 1 {
        let got = fnv1a(b.edgels[j * ES..j * ES + BW - 1].iter().copied());
        if got != word(e, ebase + j) {
            bad += 1;
            if first {
                println!("  {what}: first difference: cell row {j}");
                first = false;
            }
        }
    }
    let want = (word(e, 5), word(e, 6), word(e, 7));
    if (counts.edgels, counts.prefilter, counts.centroid) != want {
        println!("  {what}: counts (edgels, prefilter, centroid) {:?}, expected {want:?}", (counts.edgels, counts.prefilter, counts.centroid));
        bad += 1;
    }
    bad
}

/// "; in cell() N = M/candidate" with cells::PROFILE, else nothing.
struct Profile(CellCounts);

impl core::fmt::Display for Profile {
    fn fmt(&self, f: &mut core::fmt::Formatter) -> core::fmt::Result {
        if cells::PROFILE {
            write!(f, "; in cell() {} = {:.0}/candidate", self.0.cell_cycles, self.0.cell_cycles as f32 / self.0.prefilter.max(1) as f32)
        } else {
            Ok(())
        }
    }
}

fn us(c: u32) -> u32 {
    c / 360
}

#[main]
fn main() -> ! {
    console::init_logger(log::LevelFilter::Info);
    let _p = esp_hal::init(esp_hal::Config::default().with_cpu_clock(clock_config_360()));
    unsafe { core::arch::asm!("csrwi 0x7f2, 1") }; // PIE on
    println!("spike_cells: CPU {} MHz, frame {W}x{H}, {BW}x{BH} blocks, {} cells", esp_hal::clock::cpu_clock().as_mhz(), (BW - 1) * (BH - 1));

    let b = unsafe { &mut *(&raw mut BUFS) };
    let th = unsafe { &mut *(&raw mut TH) };
    let th2 = unsafe { &mut *(&raw mut TH2) };
    let st = unsafe { &mut *(&raw mut STATS) };
    let mut all_bad = 0;
    for v in &VECTORS {
        b.frame.copy_from_slice(v.raw);
        // Block pass (PIE) of the whole frame with any thresholds: only its sums and tile stats are
        // used -> thresholds (here the frame's own, like the vectors).
        let mut th0 = Thresholds::new();
        th0.tx = NT;
        let _ = pass(b, &th0, st, true);
        let c0 = mcycle();
        th.from_stats(st);
        let c1 = mcycle();
        th2.update(&b.sums, BW, BH);
        let same = th.tb == th2.tb && th.tn1 == th2.tn1 && th.tw1 == th2.tw1;
        println!("{}: thresholds from the tile stats: {} cycles ({} us), {} the scalar ones from the sums", v.name, c1.wrapping_sub(c0), us(c1.wrapping_sub(c0)), if same { "same as" } else { "DIFFERENT from" });
        all_bad += !same as u32;

        for (pie, what) in [(false, "scalar"), (true, "PIE")] {
            b.edgels.fill(0xAA);
            b.black.fill(0x5555);
            let _ = pass(b, th, st, pie); // warm the caches
            let (counts, ph) = pass(b, th, st, pie);
            let bad = check(v, b, th, &counts, what);
            all_bad += bad;
            let total = ph.blocks + ph.cand + ph.cells;
            println!(
                "  {what:6}: {} | edgels {} (prefilter {}, centroid {}) | cycles: blocks {} ({:.2}/px), prefilter {} ({:.2}/cell), cells {} ({:.0}/candidate{}) = {} us",
                if bad == 0 { "MATCH" } else { "DIFFERENT" },
                counts.edgels, counts.prefilter, counts.centroid,
                ph.blocks, ph.blocks as f32 / (W * H) as f32,
                ph.cand, ph.cand as f32 / ((BW - 1) * (BH - 1)) as f32,
                ph.cells, ph.cells as f32 / counts.prefilter.max(1) as f32,
                Profile(counts),
                us(total)
            );
        }
    }
    println!("spike_cells: {}", if all_bad == 0 { "all frames match the host" } else { "MISMATCHES" });
    loop {}
}
