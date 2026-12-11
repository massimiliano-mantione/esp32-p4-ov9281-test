//! Spike: radial processing on the board (src/radial.rs, src/radial_fit.rs) against the host
//! spec (tools/radialref.py), and its cost.
//!
//! Needs the vectors: `python3 tools/radialref.py export`. For each test frame (448x400 raw, in
//! flash), slice by slice as the pipeline would run it (each slice first copied into an
//! internal-RAM slice buffer, not timed): the area resampling of the slice, then the groups it
//! completes (normalise, runs), then the levels from the samples (core 0's job, timed apart).
//! Pass 1 starts from the initial levels, pass 2 uses pass 1's levels (like the vectors) and is
//! checked: samples, runs, levels; pass 3 is timed. Scalar references first, then the kernels. Then the core-0 interpretation (RANSAC, then again from the found centre as a prior):
//! cycles, and its results vs the host's (f32 vs f64: close, not bit for bit).

#![no_std]
#![no_main]

#[path = "../console.rs"]
mod console;
#[path = "../radial.rs"]
mod radial;
#[path = "../radial_fit.rs"]
mod radial_fit;

use esp_hal::{
    clock::{ClockConfig, ll::*},
    main,
};
use radial::{FloorStats, Levels, RayRuns, Samples, Sums, H, LUT_LEN, MAX_RUNS, N, NG, SLICE_ROWS, TOTAL, W};
use radial_fit::Interp;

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

struct Vector {
    name: &'static str,
    raw: &'static [u8],
    exp: &'static [u8],
}

static VECTORS: [Vector; 4] = [
    Vector {
        name: "centre_opp",
        raw: include_bytes!("../../scratchpad/vectors/radial_centre_opp_f00.raw"),
        exp: include_bytes!("../../scratchpad/vectors/radial_centre_opp_f00.exp"),
    },
    Vector {
        name: "edge_opp_contact",
        raw: include_bytes!("../../scratchpad/vectors/radial_edge_opp_contact_f00.raw"),
        exp: include_bytes!("../../scratchpad/vectors/radial_edge_opp_contact_f00.exp"),
    },
    Vector {
        name: "far_opp",
        raw: include_bytes!("../../scratchpad/vectors/radial_far_opp_f00.raw"),
        exp: include_bytes!("../../scratchpad/vectors/radial_far_opp_f00.exp"),
    },
    Vector {
        name: "dump11a (real, not fisheye)",
        raw: include_bytes!("../../scratchpad/vectors/radial_dump11a_f00.raw"),
        exp: include_bytes!("../../scratchpad/vectors/radial_dump11a_f00.exp"),
    },
];

static LUT_BYTES: &[u8] = include_bytes!("../../scratchpad/vectors/radial_lut.bin");

#[repr(C, align(16))]
struct Bufs {
    lut: [u16; LUT_LEN],
    sums: Sums,
    out: Samples,
    runs: [RayRuns; N],
    slice: [u8; W * SLICE_ROWS],
}

#[unsafe(link_section = ".high_ram")]
static mut BUFS: core::mem::MaybeUninit<Bufs> = core::mem::MaybeUninit::uninit();
static mut INTERP: Interp = Interp::new();
static mut STATS: FloorStats = FloorStats::new();

#[inline(always)]
fn mcycle() -> u32 {
    let c: u32;
    unsafe { core::arch::asm!("csrr {0}, mcycle", out(reg) c) };
    c
}

fn us(c: u32) -> u32 {
    c / 360
}

#[derive(Default, Clone, Copy)]
struct Phases {
    resample: u32,
    normalize: u32,
    runs: u32,
    levels: u32,
    max_slice: u32,
}

/// One frame, slice by slice (`pie`: the asm kernels, else the scalar references); then the
/// levels as core 0 computes them from the samples.
fn pass(b: &mut Bufs, st: &mut FloorStats, raw: &[u8], lev: &Levels, pie: bool) -> (Levels, Phases) {
    let mut ph = Phases::default();
    for k in 0..H / SLICE_ROWS {
        b.slice.copy_from_slice(&raw[k * W * SLICE_ROWS..(k + 1) * W * SLICE_ROWS]);
        let c0 = mcycle();
        radial::slice(k, &b.slice, &b.lut, &mut b.sums, pie);
        let c1 = mcycle();
        let (mut tn, mut tr) = (0, 0);
        for g in radial::groups_ready(k) {
            let c2 = mcycle();
            radial::normalize(g, &mut b.sums, &mut b.out, pie);
            let c3 = mcycle();
            radial::group_runs(g, lev, &b.out, &mut b.runs);
            let c4 = mcycle();
            tn += c3.wrapping_sub(c2);
            tr += c4.wrapping_sub(c3);
        }
        ph.resample += c1.wrapping_sub(c0);
        ph.normalize += tn;
        ph.runs += tr;
        ph.max_slice = ph.max_slice.max(c1.wrapping_sub(c0) + tn + tr);
    }
    let c0 = mcycle();
    st.compute(&b.out, lev);
    let nl = radial::next_levels(st, lev);
    ph.levels = mcycle().wrapping_sub(c0);
    (nl, ph)
}

struct Exp<'a> {
    e: &'a [u8],
}

impl Exp<'_> {
    fn u32(&self, o: usize) -> u32 {
        u32::from_le_bytes(self.e[o..o + 4].try_into().unwrap())
    }
    fn f32(&self, o: usize) -> f32 {
        f32::from_le_bytes(self.e[o..o + 4].try_into().unwrap())
    }
    fn levels(&self, o: usize) -> Levels {
        let mut l = Levels { peak: self.u32(o) as i32, lv: [0; NG] };
        for g in 0..NG {
            l.lv[g] = self.e[o + 4 + g] as i8 as i32;
        }
        l
    }
}

unsafe extern "C" {
    fn radial_scatter(px: *const u8, lut: *const u16, n: u32, sums: *mut u16);
}

/// Memory behaviour of the scatter: the real LUT of the busiest slices vs destinations confined
/// to 2 KB vs one destination. Cycles per pixel, cache-warm (second run).
fn microbench(b: &mut Bufs) {
    b.slice.copy_from_slice(&VECTORS[0].raw[5 * W * SLICE_ROWS..6 * W * SLICE_ROWS]);
    let (s0, s1) = (radial::SLICE_SPANS[5] as usize, radial::SLICE_SPANS[6] as usize);
    let (o0, o1) = (radial::SPANS[s0].3 as usize, radial::SPANS[s1].3 as usize);
    let n = o1 - o0;
    static mut LUT2: [u16; 8192] = [0; 8192];
    let l2 = unsafe { &mut *(&raw mut LUT2) };
    let mut run = |lut: &[u16], what: &str| {
        let mut best = u32::MAX;
        for _ in 0..3 {
            let c0 = mcycle();
            unsafe { radial_scatter(b.slice.as_ptr(), lut.as_ptr(), n as u32, b.sums.0.as_mut_ptr()) };
            best = best.min(mcycle().wrapping_sub(c0));
        }
        println!("  scatter {what}: {n} px, {:.2} cycles/px", best as f32 / n as f32);
    };
    run(&b.lut[o0..o1].to_owned_array(), "real LUT (slice 5)");
    for (i, d) in l2.iter_mut().enumerate() {
        *d = (i % 1024) as u16;
    }
    run(&l2[..n], "dests in 2 KB, sequential");
    for (i, d) in l2.iter_mut().enumerate() {
        *d = ((i * 37) % 1024) as u16;
    }
    run(&l2[..n], "dests in 2 KB, scattered");
    l2.fill(0);
    run(&l2[..n], "one dest");
    for s in b.sums.0.iter_mut() {
        *s = 0;
    }
}

trait ToOwnedArray {
    fn to_owned_array(&self) -> &Self;
}
impl ToOwnedArray for [u16] {
    fn to_owned_array(&self) -> &Self {
        self
    }
}

const RUN_BYTES: usize = 1 + MAX_RUNS + 2 * MAX_RUNS;

#[main]
fn main() -> ! {
    console::init_logger(log::LevelFilter::Info);
    let _p = esp_hal::init(esp_hal::Config::default().with_cpu_clock(clock_config_360()));
    unsafe { core::arch::asm!("csrwi 0x7f2, 1") }; // PIE on
    println!(
        "spike_radial: CPU {} MHz, {N} rays, {TOTAL} samples (padded), LUT {LUT_LEN} entries ({} B), sums {} B",
        esp_hal::clock::cpu_clock().as_mhz(),
        2 * LUT_LEN,
        core::mem::size_of::<Sums>()
    );
    // SAFETY: Bufs is integers only; zeroed is valid (sums must start zeroed).
    let b = unsafe {
        let p = (&raw mut BUFS).cast::<Bufs>();
        core::ptr::write_bytes(p, 0, 1);
        &mut *p
    };
    radial::load_lut(LUT_BYTES, &mut b.lut);
    println!("LUT entries all in range: {}", radial::check_lut(&b.lut));
    let it = unsafe { &mut *(&raw mut INTERP) };
    microbench(b);
    let mut all_bad = 0u32;
    for v in &VECTORS {
        let e = Exp { e: v.exp };
        if e.u32(0) != 0x3144_4152 || e.u32(4) as usize != N || e.u32(8) as usize != TOTAL {
            println!("{}: bad vector header", v.name);
            all_bad += 1;
            continue;
        }
        let nsp = e.u32(12) as usize;
        let lev_exp = e.levels(16);
        let next_exp = e.levels(16 + 4 + NG);
        let o_out = 16 + 2 * (4 + NG);
        let o_runs = o_out + TOTAL;
        let o_fit = o_runs + N * RUN_BYTES;

        let st = unsafe { &mut *(&raw mut STATS) };
        let mut lev = Levels::new();
        for pie in [false, true] {
            let (l1, _) = pass(b, st, v.raw, &Levels::new(), pie);
            let (next, _) = pass(b, st, v.raw, &l1, pie);
            lev = l1;
            let mut bad = 0;
            if l1 != lev_exp || next != next_exp {
                println!("  levels differ: peak {} / {} (expected {} / {})", l1.peak, next.peak, lev_exp.peak, next_exp.peak);
                bad += 1;
            }
            if let Some(d) = (0..TOTAL).find(|&d| b.out.0[d] != v.exp[o_out + d]) {
                println!("  samples differ, first at {d}: {} vs {}", b.out.0[d], v.exp[o_out + d]);
                bad += 1;
            }
            let mut first_run_bad = None;
            let mut nruns = 0;
            for a in 0..N {
                let r = &b.runs[a];
                let x = &v.exp[o_runs + a * RUN_BYTES..o_runs + (a + 1) * RUN_BYTES];
                nruns += r.count();
                let same = r.n == x[0]
                    && r.kind[..] == x[1..1 + MAX_RUNS]
                    && (0..MAX_RUNS).all(|k| r.pos[k] == u16::from_le_bytes([x[1 + MAX_RUNS + 2 * k], x[2 + MAX_RUNS + 2 * k]]));
                if !same && first_run_bad.is_none() {
                    first_run_bad = Some(a);
                }
            }
            if let Some(a) = first_run_bad {
                let r = &b.runs[a];
                println!("  runs differ, first at ray {a}: n {} kinds {:?} pos {:?}", r.n, r.kind, r.pos);
                bad += 1;
            }
            let (_, ph) = pass(b, st, v.raw, &l1, pie);
            let total = ph.resample + ph.normalize + ph.runs;
            println!(
                "{} {}: {} | peak {}, {:.2} runs/ray | camera core kcycles: resample {} ({:.2}/px), normalise {} ({:.2}/sample), \
                 runs {} ({:.2}/sample) = {} us/frame, slowest slice {} us | core 0 levels {} us",
                v.name,
                if pie { "kernels" } else { "scalar " },
                if bad == 0 { "MATCH" } else { "DIFFERENT" },
                l1.peak,
                nruns as f32 / N as f32,
                ph.resample / 1000,
                ph.resample as f32 / LUT_LEN as f32,
                ph.normalize / 1000,
                ph.normalize as f32 / TOTAL as f32,
                ph.runs / 1000,
                ph.runs as f32 / TOTAL as f32,
                us(total),
                us(ph.max_slice),
                us(ph.levels)
            );
            all_bad += bad;
        }
        let _ = lev;

        // Core 0: interpretation, from scratch (RANSAC) then from its own centre as the prior.
        let c0 = mcycle();
        radial_fit::interpret(&b.runs, None, it);
        let c1 = mcycle();
        let fresh = (it.centre, it.inliers, it.npts, it.nspans);
        let spans_fresh = it.spans;
        let c2 = mcycle();
        radial_fit::interpret(&b.runs, fresh.0, it);
        let c3 = mcycle();
        let (ex, ey, einl, epts) = (e.f32(o_fit), e.f32(o_fit + 4), e.u32(o_fit + 8), e.u32(o_fit + 12));
        let mut fit_ok = fresh.2 as u32 == epts && fresh.3 == nsp;
        match fresh.0 {
            Some((x, y)) => {
                fit_ok &= (x - ex).abs() < 0.5 && (y - ey).abs() < 0.5 && (fresh.1 as i32 - einl as i32).abs() <= 2;
                println!(
                    "  core 0: centre {x:.1},{y:.1} (host {ex:.1},{ey:.1}), inliers {} (host {einl}) of {} floor ends; \
                     {} us with RANSAC, {} us from the prior ({})",
                    fresh.1, fresh.2, us(c1.wrapping_sub(c0)), us(c3.wrapping_sub(c2)), if it.ransac { "prior failed" } else { "prior kept" }
                );
            }
            None => {
                fit_ok &= ex.is_nan();
                println!("  core 0: no dohyo (host {}) {} us", if ex.is_nan() { "none" } else { "found" }, us(c1.wrapping_sub(c0)));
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
        println!("  core 0 vs host: {}", if fit_ok { "MATCH" } else { "DIFFERENT" });
        all_bad += !fit_ok as u32;
    }
    println!("spike_radial: {}", if all_bad == 0 { "all frames match the host" } else { "MISMATCHES" });
    loop {}
}
