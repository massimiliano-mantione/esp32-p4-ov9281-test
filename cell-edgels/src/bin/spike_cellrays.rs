//! Spike: cell rays on the board (src/cellrays.rs) against the host spec (tools/cellraysref.py),
//! and its cost.
//!
//! Needs the vectors: `python3 tools/cellraysref.py export`. Each vector holds the cell pass
//! output of a frame in `CellOut`'s layout (edgel map, block counts; computed by cellref.py,
//! which the board's cell pass matches bit for bit). Per frame: the search (hit kind and cell of
//! every ray must match exactly, radii within 1e-3 px), then the interpretation from scratch
//! (RANSAC) and from its own centre as the prior; cycles of each (first run = cold caches, then
//! the best of 3).

#![no_std]
#![no_main]

#[path = "../console.rs"]
mod console;
#[path = "../cellrays.rs"]
mod cellrays;

use cellrays::{Interp, CS, ES, LUT_LEN, N};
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

const EM_LEN: usize = ES * 99;
const CM_LEN: usize = CS * 100;

struct Vector {
    name: &'static str,
    input: &'static [u8],
    exp: &'static [u8],
}

macro_rules! vector {
    ($name:literal, $file:literal) => {
        Vector {
            name: $name,
            input: include_bytes!(concat!("../../scratchpad/vectors/rays_", $file, ".in")),
            exp: include_bytes!(concat!("../../scratchpad/vectors/rays_", $file, ".exp")),
        }
    };
}

static VECTORS: [Vector; 5] = [
    vector!("centre_opp", "centre_opp_f00"),
    vector!("edge_opp_contact", "edge_opp_contact_f00"),
    vector!("far_opp", "far_opp_f00"),
    vector!("edge_out", "edge_out_f00"),
    vector!("dump11a (real, not fisheye)", "dump11a_f00"),
];

#[repr(C, align(16))]
struct Bufs {
    em: [u8; EM_LEN],
    cm: [u8; CM_LEN],
}

static mut BUFS: Bufs = Bufs { em: [0; EM_LEN], cm: [0; CM_LEN] };
static mut INTERP: Interp = Interp::new();

#[inline(always)]
fn mcycle() -> u32 {
    let c: u32;
    unsafe { core::arch::asm!("csrr {0}, mcycle", out(reg) c) };
    c
}

fn us(c: u32) -> f32 {
    c as f32 / 360.0
}

struct Exp<'a> {
    e: &'a [u8],
}

impl Exp<'_> {
    fn u32(&self, o: usize) -> u32 {
        u32::from_le_bytes(self.e[o..o + 4].try_into().unwrap())
    }
    fn u16(&self, o: usize) -> u16 {
        u16::from_le_bytes(self.e[o..o + 2].try_into().unwrap())
    }
    fn f32(&self, o: usize) -> f32 {
        f32::from_le_bytes(self.e[o..o + 4].try_into().unwrap())
    }
}

/// (first, best of 3) cycles of `f`.
fn time(mut f: impl FnMut()) -> (u32, u32) {
    let mut first = 0;
    let mut best = u32::MAX;
    for k in 0..4 {
        let c0 = mcycle();
        f();
        let c = mcycle().wrapping_sub(c0);
        if k == 0 {
            first = c;
        } else {
            best = best.min(c);
        }
    }
    (first, best)
}

#[main]
fn main() -> ! {
    console::init_logger(log::LevelFilter::Info);
    let _p = esp_hal::init(esp_hal::Config::default().with_cpu_clock(clock_config_360()));
    println!(
        "spike_cellrays: CPU {} MHz, {N} rays, LUT {LUT_LEN} cells ({} B), Interp {} B",
        esp_hal::clock::cpu_clock().as_mhz(),
        2 * LUT_LEN,
        core::mem::size_of::<Interp>()
    );
    let b = unsafe { &mut *(&raw mut BUFS) };
    let it = unsafe { &mut *(&raw mut INTERP) };
    let mut all_bad = 0u32;
    for v in &VECTORS {
        let e = Exp { e: v.exp };
        if e.u32(0) != 0x3159_4152 || e.u32(4) as usize != N || e.u32(8) as usize != EM_LEN + CM_LEN || v.input.len() != EM_LEN + CM_LEN {
            println!("{}: bad vector header", v.name);
            all_bad += 1;
            continue;
        }
        let nsp = e.u32(12) as usize;
        b.em.copy_from_slice(&v.input[..EM_LEN]);
        b.cm.copy_from_slice(&v.input[EM_LEN..]);

        // Search.
        let (s_first, s_best) = time(|| cellrays::search(&b.em, &b.cm, &mut it.hits));
        let mut bad = 0;
        let mut max_dr = 0.0f32;
        let mut kinds = [0u32; 4];
        for a in 0..N {
            let o = 16 + 8 * a;
            let (kind, k, r) = (e.e[o], e.u16(o + 2), e.f32(o + 4));
            let h = it.hits[a];
            kinds[h.kind as usize] += 1;
            if h.kind != kind || h.k != k {
                if bad < 3 {
                    println!("  ray {a}: kind {} cell {} vs host {kind} {k}", h.kind, h.k);
                }
                bad += 1;
            } else {
                max_dr = max_dr.max((h.r - r).abs());
            }
        }
        let search_ok = bad == 0 && max_dr < 1e-3;
        println!(
            "{}: search {} (edgel {} cell {} contact {} none {}, max |dr| {:.1e} px) | {:.0} us cold, {:.0} us warm",
            v.name,
            if search_ok { "MATCH" } else { "DIFFERENT" },
            kinds[1],
            kinds[2],
            kinds[3],
            kinds[0],
            max_dr,
            us(s_first),
            us(s_best)
        );
        all_bad += !search_ok as u32;

        // Interpretation, from scratch (RANSAC) then from its own centre as the prior.
        let (f_first, f_best) = time(|| cellrays::fit(None, it));
        let fresh = (it.centre, it.inliers, it.npts, it.nspans);
        let spans_fresh = it.spans;
        let (_, p_best) = time(|| cellrays::fit(fresh.0, it));
        let prior_kept = !it.ransac;
        let (_, t_best) = time(|| cellrays::interpret(&b.em, &b.cm, fresh.0, it));
        let o_fit = 16 + 8 * N;
        let (ex, ey, einl, epts) = (e.f32(o_fit), e.f32(o_fit + 4), e.u32(o_fit + 8), e.u32(o_fit + 12));
        let mut fit_ok = fresh.2 as u32 == epts && fresh.3 == nsp;
        match fresh.0 {
            Some((x, y)) => {
                fit_ok &= (x - ex).abs() < 0.5 && (y - ey).abs() < 0.5 && (fresh.1 as i32 - einl as i32).abs() <= 2;
                println!(
                    "  fit: centre {x:.1},{y:.1} (host {ex:.1},{ey:.1}), inliers {} (host {einl}) of {} floor ends | \
                     RANSAC {:.0} us cold, {:.0} us warm; from the prior {:.0} us ({}); search + fit from the prior {:.0} us",
                    fresh.1,
                    fresh.2,
                    us(f_first),
                    us(f_best),
                    us(p_best),
                    if prior_kept { "kept" } else { "lost" },
                    us(t_best)
                );
            }
            None => {
                fit_ok &= ex.is_nan();
                println!("  fit: no dohyo (host {}) {:.0} us", if ex.is_nan() { "none" } else { "found" }, us(f_best));
            }
        }
        for k in 0..nsp.max(fresh.3) {
            let o = o_fit + 16 + 16 * k;
            let s = spans_fresh[k];
            let (ha0, ha1, hn, hd) = if k < nsp { (e.u32(o), e.u32(o + 4), e.u32(o + 8), e.f32(o + 12)) } else { (0, 0, 0, f32::NAN) };
            let same = k < fresh.3 && k < nsp && s.a0 as u32 == ha0 && s.a1 as u32 == ha1 && s.n as u32 == hn && (s.nearest - hd).abs() < 1.0;
            fit_ok &= same;
            println!("  span: rays {}..{} ({}), nearest {:.0} mm | host {ha0}..{ha1} ({hn}) {hd:.0} mm", s.a0, s.a1, s.n, s.nearest);
        }
        println!("  fit vs host: {}", if fit_ok { "MATCH" } else { "DIFFERENT" });
        all_bad += !fit_ok as u32;
    }
    println!("spike_cellrays: {}", if all_bad == 0 { "all frames match the host" } else { "MISMATCHES" });
    loop {}
}
