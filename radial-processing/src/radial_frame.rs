//! Radial processing in the slice pipeline (`PIPELINE = Pipeline::Radial`).
//!
//! Camera core (`RadialState`): each slice's ring pixels are added into the sums as the slice
//! lands (`radial::slice`); every 16-ray group whose last slice is in is normalised (PIE) and its
//! rays are split into floor / not-floor runs, with the floor levels core 0 last published.
//! Core 0 (`radial_task`): per complete frame, the floor statistics -> the next levels (published
//! back to the camera core), then the interpretation (`radial_fit`: dohyo circle from the last
//! frame's centre if it still fits, else RANSAC; obstacle spans) and the robot step.
//!
//! # Output (`RadialOut`, one per frame, double-buffered)
//! The normalised samples (compact, ray-major, `radial::OFF`/`LEN`/`GSTART`), the runs of every
//! ray and the levels the frame used. `repr(C)`: a processed slot capture saves it as is
//! (`proc_format` 2; not decoded by `tools/slots.py` yet).
//!
//! # Hand-off (no locks, like `cell_frame`)
//! Frame f goes to buffer f % 2, whose generation is 0 while it is written and a new number once
//! complete; core 0 takes the newest complete one and checks after reading that its generation
//! did not change (it has one frame period), else the frame is abandoned. The levels go back
//! through a sequence lock (`LEVELS_SEQ` odd while core 0 writes them).

use core::future::poll_fn;
use core::sync::atomic::{AtomicPtr, AtomicU32, Ordering::SeqCst};
use core::task::Poll;

use embassy_sync::waitqueue::AtomicWaker;

use crate::radial::{self, FloorStats, Levels, RayRuns, Samples, Sums, LUT_LEN, N, NG};
use crate::radial_fit::{self, Interp};
use crate::results::FrameResult;
use crate::robot;
use crate::{HEIGHT, SLICE_ROWS, WIDTH};

const _: () = assert!(WIDTH as usize == radial::W && HEIGHT as usize == radial::H && SLICE_ROWS == radial::SLICE_ROWS);

static LUT_BYTES: &[u8] = include_bytes!("../scratchpad/vectors/radial_lut.bin");

pub const MAGIC: u32 = 0x3144_4152; // "RAD1"

#[repr(C, align(16))]
pub struct RadialOut {
    pub magic: u32,
    pub frame: u32,
    pub t_last_slice_us: u32,
    /// Camera-core time of the radial work in this frame (us).
    pub busy_us: u32,
    /// The levels this frame used.
    pub levels: Levels,
    pub samples: Samples,
    pub runs: [RayRuns; N],
}

impl RadialOut {
    pub fn bytes(&self) -> &[u8] {
        unsafe { core::slice::from_raw_parts((self as *const Self).cast::<u8>(), core::mem::size_of::<Self>()) }
    }
}

pub const OUT_BYTES: usize = core::mem::size_of::<RadialOut>();

/// Zeroed, on the heap (integers only: all-zero is valid).
fn boxed_zeroed<T>() -> alloc::boxed::Box<T> {
    let layout = core::alloc::Layout::new::<T>();
    unsafe {
        let p = alloc::alloc::alloc_zeroed(layout) as *mut T;
        assert!(!p.is_null(), "out of memory for the radial buffers ({} B)", layout.size());
        alloc::boxed::Box::from_raw(p)
    }
}

/// `Interp` on the heap, built in place (~21 KB: not through core 0's stack).
fn interp_boxed() -> alloc::boxed::Box<Interp> {
    let layout = core::alloc::Layout::new::<Interp>();
    // SAFETY: zeroed is valid for every field but `centre` (an Option), written here.
    unsafe {
        let p = alloc::alloc::alloc_zeroed(layout) as *mut Interp;
        assert!(!p.is_null(), "out of memory for Interp");
        core::ptr::addr_of_mut!((*p).centre).write(None);
        alloc::boxed::Box::from_raw(p)
    }
}

// ---------------------------------------------------------------------------------------------
// Shared state.
// ---------------------------------------------------------------------------------------------

static OUTS: [AtomicPtr<RadialOut>; 2] = [AtomicPtr::new(core::ptr::null_mut()), AtomicPtr::new(core::ptr::null_mut())];
static GENS: [AtomicU32; 2] = [AtomicU32::new(0), AtomicU32::new(0)];
static WAKER: AtomicWaker = AtomicWaker::new();

/// Levels from core 0 (sequence lock).
static LEVELS_SEQ: AtomicU32 = AtomicU32::new(0);
static mut LEVELS: Levels = Levels::new();

/// Statistics for the report (swapped out by it).
pub static PUBLISHED: AtomicU32 = AtomicU32::new(0);
pub static ABANDONED: AtomicU32 = AtomicU32::new(0);
pub static RESETS: AtomicU32 = AtomicU32::new(0);
/// Camera core: cycles per phase (scatter, normalise, runs), summed over frames; frame us.
pub static PHASES: [AtomicU32; 3] = [const { AtomicU32::new(0) }; 3];
pub static PASS_US: AtomicU32 = AtomicU32::new(0);
pub static PASS_US_MAX: AtomicU32 = AtomicU32::new(0);
/// Busiest slice (us, scatter + its groups).
pub static SLICE_US_MAX: AtomicU32 = AtomicU32::new(0);
/// Core 0: us per phase (levels, fit + spans, robot step), summed; max of the total.
pub static CORE0_US: [AtomicU32; 3] = [const { AtomicU32::new(0) }; 3];
pub static CORE0_US_MAX: AtomicU32 = AtomicU32::new(0);
pub static FIT_US_MAX: AtomicU32 = AtomicU32::new(0);
pub static RANSACS: AtomicU32 = AtomicU32::new(0);
pub static FITS: AtomicU32 = AtomicU32::new(0);
pub static FLOOR_ENDS: AtomicU32 = AtomicU32::new(0);
pub static INLIERS: AtomicU32 = AtomicU32::new(0);
pub static SPANS: AtomicU32 = AtomicU32::new(0);
pub static RUNS: AtomicU32 = AtomicU32::new(0);
pub static PEAK: AtomicU32 = AtomicU32::new(0);

#[inline(always)]
fn mcycle() -> u32 {
    let c: u32;
    unsafe { core::arch::asm!("csrr {0}, mcycle", out(reg) c) };
    c
}

// ---------------------------------------------------------------------------------------------
// Camera core.
// ---------------------------------------------------------------------------------------------

pub struct RadialState {
    lut: alloc::boxed::Box<[u16; LUT_LEN]>,
    sums: alloc::boxed::Box<Sums>,
    outs: [alloc::boxed::Box<RadialOut>; 2],
    cur: usize,
    gen: u32,
    levels: Levels,
    levels_seq: u32,
    /// Groups normalised in this frame (all of them: the sums are clean for the next frame).
    groups_done: usize,
    busy_us: u32,
    phases: [u32; 3],
}

impl RadialState {
    pub fn new() -> alloc::boxed::Box<Self> {
        let mut lut: alloc::boxed::Box<[u16; LUT_LEN]> = boxed_zeroed();
        radial::load_lut(LUT_BYTES, &mut lut[..]);
        assert!(radial::check_lut(&lut[..]), "radial LUT out of range");
        let outs = [boxed_zeroed::<RadialOut>(), boxed_zeroed::<RadialOut>()];
        for (k, o) in outs.iter().enumerate() {
            OUTS[k].store((&**o as *const RadialOut).cast_mut(), SeqCst);
        }
        alloc::boxed::Box::new(Self {
            lut,
            sums: boxed_zeroed(),
            outs,
            cur: 0,
            gen: 0,
            levels: Levels::new(),
            levels_seq: 0,
            groups_done: NG,
            busy_us: 0,
            phases: [0; 3],
        })
    }

    /// Heap taken (bytes).
    pub fn memory() -> usize {
        2 * LUT_LEN + core::mem::size_of::<Sums>() + 2 * OUT_BYTES + core::mem::size_of::<Self>()
    }

    /// A frame starts: the newest levels from core 0, the next buffer.
    pub fn start(&mut self, frame: u32) {
        let s1 = LEVELS_SEQ.load(SeqCst);
        if s1 != self.levels_seq && s1 % 2 == 0 {
            let l = unsafe { core::ptr::read_volatile(&raw const LEVELS) };
            if LEVELS_SEQ.load(SeqCst) == s1 {
                self.levels = l;
                self.levels_seq = s1;
            }
        }
        if self.groups_done != NG {
            // The last frame was cut short: some sums were never normalised (reset).
            self.sums.0.fill(0);
            RESETS.fetch_add(1, SeqCst);
        }
        self.groups_done = 0;
        self.cur ^= 1;
        GENS[self.cur].store(0, SeqCst);
        let o = &mut self.outs[self.cur];
        o.magic = MAGIC;
        o.frame = frame;
        o.levels = self.levels;
        self.busy_us = 0;
        self.phases = [0; 3];
    }

    /// Slice k of the frame (SLICE_ROWS rows).
    pub fn slice(&mut self, k: usize, pixels: &[u8]) {
        let t = crate::now_us();
        let c0 = mcycle();
        radial::slice(k, pixels, &self.lut[..], &mut self.sums, true);
        let c1 = mcycle();
        self.phases[0] += c1.wrapping_sub(c0);
        let o = &mut *self.outs[self.cur];
        for g in radial::groups_ready(k) {
            let c2 = mcycle();
            radial::normalize(g, &mut self.sums, &mut o.samples, true);
            let c3 = mcycle();
            radial::group_runs(g, &self.levels, &o.samples, &mut o.runs);
            let c4 = mcycle();
            self.phases[1] += c3.wrapping_sub(c2);
            self.phases[2] += c4.wrapping_sub(c3);
            self.groups_done += 1;
        }
        let dt = crate::now_us().wrapping_sub(t);
        SLICE_US_MAX.fetch_max(dt, SeqCst);
        self.busy_us += dt;
    }

    /// The frame is complete: publish it to core 0. Returns the output (for a slot copy).
    pub fn finish(&mut self, t_last_slice_us: u32) -> &RadialOut {
        let o = &mut *self.outs[self.cur];
        o.t_last_slice_us = t_last_slice_us;
        o.busy_us = self.busy_us;
        PASS_US.fetch_add(self.busy_us, SeqCst);
        PASS_US_MAX.fetch_max(self.busy_us, SeqCst);
        for (a, p) in PHASES.iter().zip(&mut self.phases) {
            a.fetch_add(core::mem::take(p), SeqCst);
        }
        self.gen = self.gen.wrapping_add(1).max(1);
        GENS[self.cur].store(self.gen, SeqCst);
        WAKER.wake();
        o
    }
}

// ---------------------------------------------------------------------------------------------
// Core 0.
// ---------------------------------------------------------------------------------------------

/// Core 0: each complete frame -> next levels, interpretation, robot step.
#[embassy_executor::task]
pub async fn radial_task() {
    let mut result = FrameResult::boxed();
    let mut logic = robot::Logic::new();
    let mut stats: alloc::boxed::Box<FloorStats> = boxed_zeroed();
    let mut it = interp_boxed();
    let mut prior: Option<(f32, f32)> = None;
    let mut done_gen = 0u32;
    let mut seq = 0u32;
    loop {
        let (gen, k) = poll_fn(|cx| {
            WAKER.register(cx.waker());
            let best = (0..2)
                .map(|k| (GENS[k].load(SeqCst), k))
                .filter(|&(g, _)| g != 0 && g.wrapping_sub(done_gen) as i32 > 0)
                .max_by_key(|&(g, _)| g.wrapping_sub(done_gen));
            match best {
                Some(b) => Poll::Ready(b),
                None => Poll::Pending,
            }
        })
        .await;
        if gen.wrapping_sub(done_gen) > 1 && done_gen != 0 {
            ABANDONED.fetch_add(gen.wrapping_sub(done_gen) - 1, SeqCst);
        }
        done_gen = gen;
        let t0 = crate::now_us();
        let o = unsafe { &*OUTS[k].load(SeqCst) };

        // Levels for a later frame.
        stats.compute(&o.samples, &o.levels);
        let next = radial::next_levels(&stats, &o.levels);
        let t1 = crate::now_us();

        // Interpretation (reads the runs in place).
        radial_fit::interpret(&o.runs, prior, &mut it);
        let nruns: u32 = o.runs.iter().map(|r| r.count() as u32).sum();
        let (frame, t_last) = (o.frame, o.t_last_slice_us);
        if GENS[k].load(SeqCst) != gen {
            ABANDONED.fetch_add(1, SeqCst);
            continue;
        }
        prior = it.centre;
        let t2 = crate::now_us();

        let s = LEVELS_SEQ.load(SeqCst);
        LEVELS_SEQ.store(s.wrapping_add(1), SeqCst);
        unsafe { core::ptr::write_volatile(&raw mut LEVELS, next) };
        LEVELS_SEQ.store(s.wrapping_add(2), SeqCst);

        RANSACS.fetch_add(it.ransac as u32, SeqCst);
        FITS.fetch_add(it.centre.is_some() as u32, SeqCst);
        FLOOR_ENDS.fetch_add(it.npts as u32, SeqCst);
        INLIERS.fetch_add(it.inliers as u32, SeqCst);
        SPANS.fetch_add(it.nspans as u32, SeqCst);
        RUNS.fetch_add(nruns, SeqCst);
        PEAK.store(next.peak as u32, SeqCst);

        let r = &mut *result;
        r.clear(0);
        seq = seq.wrapping_add(1);
        r.seq = seq;
        (r.frame, r.t_last_slice_us) = (frame, t_last);
        r.t_ready_us = crate::now_us();
        logic.step(r);
        let t3 = crate::now_us();
        PUBLISHED.fetch_add(1, SeqCst);
        CORE0_US[0].fetch_add(t1.wrapping_sub(t0), SeqCst);
        CORE0_US[1].fetch_add(t2.wrapping_sub(t1), SeqCst);
        CORE0_US[2].fetch_add(t3.wrapping_sub(t2), SeqCst);
        CORE0_US_MAX.fetch_max(t3.wrapping_sub(t0), SeqCst);
        FIT_US_MAX.fetch_max(t2.wrapping_sub(t1), SeqCst);
    }
}
