//! Cell edgels in the slice pipeline (`PIPELINE = Pipeline::Cells`): the camera core runs the
//! cell pass (`cells.rs`) on each slice as it lands, over the whole window, with the thresholds
//! computed at the frame's start from the previous complete frame's tile statistics; core 0
//! (`cells_task`) gets each complete frame's output and runs the robot step on it.
//!
//! # Output (`CellOut`, one per frame, double-buffered)
//! The edgel map, the non-black bitmap of the whole frame (1 bit per pixel: px >= tn, in the
//! block layout of the kernels: one u16 per 4x4 block, bit c*4 + r) and the black pixel count of
//! every 4x4 block (0..16), plus the thresholds the frame used. `repr(C)` with a fixed layout: a
//! processed slot capture saves it as is (`proc_format` 1; `tools/slots.py` decodes and checks it
//! against `tools/cellref.py`).
//!
//! # Hand-off (no locks, like `edge_task`'s jobs)
//! Frame f is written into buffer f % 2, whose generation is 0 while it is written and a new
//! (increasing) number once complete. Core 0 reads the newest complete buffer and checks after
//! reading that its generation did not change (the camera core starts rewriting a buffer two
//! frames later: core 0 has one frame period); otherwise the frame is abandoned.

use core::future::poll_fn;
use core::sync::atomic::{AtomicPtr, AtomicU32, Ordering::SeqCst};
use core::task::Poll;

use embassy_sync::waitqueue::AtomicWaker;

use crate::cellrays::{self, Interp};
use crate::cells::{self, BlockRow, CellCounts, Thresholds, TileStats};
use crate::results::FrameResult;
use crate::robot;
use crate::{HEIGHT, SLICE_ROWS, WIDTH};

/// Blocks across and down.
pub const BW: usize = WIDTH as usize / 4;
pub const BH: usize = HEIGHT as usize / 4;
/// Tiles across.
const NT: usize = WIDTH as usize / cells::TILE;
/// Stride of the edgel rows (BW - 1 cells, rounded up to 4).
pub const ES: usize = (BW - 1).next_multiple_of(4);
/// Stride of the black-count rows: BW rounded up to 16, plus the 16 bytes `cand_pie` reads past.
pub const CS: usize = BW.next_multiple_of(16) + 16;
const BLOCK_ROWS_PER_SLICE: usize = SLICE_ROWS / 4;
const _: () = assert!(ES == cellrays::ES && CS == cellrays::CS && BH - 1 == cellrays::EM_ROWS);
const _: () = assert!(WIDTH as usize % cells::TILE == 0 && SLICE_ROWS % 4 == 0 && HEIGHT as usize % 4 == 0);

pub const MAGIC: u32 = 0x314C_4543; // "CEL1"

/// One frame's output (see the module documentation). Field order keeps every array the kernels
/// write 16-byte aligned.
#[repr(C, align(16))]
pub struct CellOut {
    pub magic: u32,
    pub bw: u32,
    pub bh: u32,
    pub tx: u32,
    pub ty: u32,
    pub edgels: u32,
    pub prefilter: u32,
    pub centroid: u32,
    pub frame: u32,
    pub t_last_slice_us: u32,
    /// Camera-core time of the cell pass in this frame (us).
    pub busy_us: u32,
    pub _reserved: u32,
    /// The thresholds this frame used (tiles row-major, `tx` x `ty` of them valid):
    /// black = px < tb, not black = px > tn1, white = px > tw1.
    pub tb: [u8; cells::MAX_TX * cells::MAX_TY],
    pub tn1: [u8; cells::MAX_TX * cells::MAX_TY],
    pub tw1: [u8; cells::MAX_TX * cells::MAX_TY],
    /// Black pixels per block, row stride `CS`.
    pub count: [u8; CS * BH],
    /// Non-black bitmap: per block one u16, bit c*4 + r = pixel (row r, column c) >= tn.
    pub notblack: [u16; BW * BH],
    /// Edgel bytes (`cells.rs`), row stride `ES`, `BH - 1` rows of `BW - 1` cells.
    pub edgel_map: [u8; ES * (BH - 1)],
}

const _: () = assert!(core::mem::offset_of!(CellOut, count) % 16 == 0 && core::mem::offset_of!(CellOut, notblack) % 16 == 0);
const _: () = assert!((BW * 2) % 16 == 0 && core::mem::size_of::<CellOut>() % 16 == 0);

impl CellOut {
    /// Zeroed, on the heap (too big for the stack).
    fn boxed() -> alloc::boxed::Box<Self> {
        let layout = core::alloc::Layout::new::<Self>();
        // SAFETY: all-zero is a valid CellOut (integers only).
        unsafe {
            let p = alloc::alloc::alloc_zeroed(layout) as *mut Self;
            assert!(!p.is_null(), "out of memory for the cell output");
            alloc::boxed::Box::from_raw(p)
        }
    }

    pub fn bytes(&self) -> &[u8] {
        unsafe { core::slice::from_raw_parts((self as *const Self).cast::<u8>(), core::mem::size_of::<Self>()) }
    }
}

pub const OUT_BYTES: usize = core::mem::size_of::<CellOut>();

// ---------------------------------------------------------------------------------------------
// Hand-off to core 0.
// ---------------------------------------------------------------------------------------------

static OUTS: [AtomicPtr<CellOut>; 2] = [AtomicPtr::new(core::ptr::null_mut()), AtomicPtr::new(core::ptr::null_mut())];
static GENS: [AtomicU32; 2] = [AtomicU32::new(0), AtomicU32::new(0)];
static WAKER: AtomicWaker = AtomicWaker::new();

/// Statistics for the report (core 0 swaps them out).
pub static PUBLISHED: AtomicU32 = AtomicU32::new(0);
pub static ABANDONED: AtomicU32 = AtomicU32::new(0);
pub static PASS_US: AtomicU32 = AtomicU32::new(0);
pub static PASS_US_MAX: AtomicU32 = AtomicU32::new(0);
pub static THRESH_US: AtomicU32 = AtomicU32::new(0);
pub static PREFILTER: AtomicU32 = AtomicU32::new(0);
pub static CENTROID: AtomicU32 = AtomicU32::new(0);
pub static KINDS: [AtomicU32; 4] = [const { AtomicU32::new(0) }; 4];
pub static FULL_BLACK: AtomicU32 = AtomicU32::new(0);
pub static NO_BLACK: AtomicU32 = AtomicU32::new(0);
pub static CORE0_US: AtomicU32 = AtomicU32::new(0);
/// Core-0 cell rays (`cellrays.rs`): time of search + fit (us, sum and max), frames that needed
/// RANSAC, frames with a dohyo, hits per kind and obstacle spans (sums), the last frame's result.
pub static RAYS_US: AtomicU32 = AtomicU32::new(0);
pub static RAYS_US_MAX: AtomicU32 = AtomicU32::new(0);
pub static RAYS_RANSAC: AtomicU32 = AtomicU32::new(0);
pub static RAYS_DOHYO: AtomicU32 = AtomicU32::new(0);
pub static RAYS_HITS: [AtomicU32; 4] = [const { AtomicU32::new(0) }; 4];
pub static RAYS_SPANS: AtomicU32 = AtomicU32::new(0);
/// Last frame: dohyo centre (robot frame, mm, i16 x | y << 16; 0x8000_8000 = none), inliers |
/// floor points << 16, first span (a0 | a1 << 8 | nearest mm << 16; 0 = none).
pub static RAYS_LAST: [AtomicU32; 3] = [const { AtomicU32::new(0) }; 3];
/// Camera-core cycles per phase (blocks, prefilter, candidates), summed over frames.
pub static PHASES: [AtomicU32; 3] = [const { AtomicU32::new(0) }; 3];

#[inline(always)]
fn mcycle() -> u32 {
    let c: u32;
    unsafe { core::arch::asm!("csrr {0}, mcycle", out(reg) c) };
    c
}

// ---------------------------------------------------------------------------------------------
// Camera core.
// ---------------------------------------------------------------------------------------------

#[repr(C, align(16))]
struct Rows {
    /// Bitmaps of the last two block rows (j % 2), the sums of the current one, the prefilter.
    black: [[u16; BW]; 2],
    white: [[u16; BW]; 2],
    sums: [u16; BW],
    cand: [u8; CS],
}

pub struct CellState {
    outs: [alloc::boxed::Box<CellOut>; 2],
    /// Buffer of the frame in progress.
    cur: usize,
    gen: u32,
    th: Thresholds,
    /// `th` holds real thresholds (else nothing is black: no edgels).
    th_valid: bool,
    stats: TileStats,
    /// `stats` hold a whole frame.
    stats_complete: bool,
    rows: alloc::boxed::Box<Rows>,
    counts: CellCounts,
    busy_us: u32,
    phases: [u32; 3],
}

impl CellState {
    pub fn new() -> alloc::boxed::Box<Self> {
        let outs = [CellOut::boxed(), CellOut::boxed()];
        for (k, o) in outs.iter().enumerate() {
            OUTS[k].store((&**o as *const CellOut).cast_mut(), SeqCst);
        }
        // SAFETY: all-zero is a valid Rows.
        let rows = unsafe {
            let p = alloc::alloc::alloc_zeroed(core::alloc::Layout::new::<Rows>()) as *mut Rows;
            assert!(!p.is_null());
            alloc::boxed::Box::from_raw(p)
        };
        let mut th = Thresholds::new();
        th.tx = NT;
        th.ty = BH.div_ceil(cells::TILE / 4);
        alloc::boxed::Box::new(Self {
            outs,
            cur: 0,
            gen: 0,
            th,
            th_valid: false,
            stats: TileStats::new(),
            stats_complete: false,
            rows,
            counts: CellCounts::default(),
            busy_us: 0,
            phases: [0; 3],
        })
    }

    /// Heap taken (bytes).
    pub fn memory() -> usize {
        2 * OUT_BYTES + core::mem::size_of::<Rows>() + core::mem::size_of::<Self>()
    }

    /// A frame starts: thresholds from the last complete frame's statistics, the next buffer.
    pub fn start(&mut self, frame: u32) {
        let t = crate::now_us();
        if self.stats_complete {
            self.th.from_stats(&self.stats);
            self.th_valid = true;
        }
        self.stats_complete = false;
        THRESH_US.fetch_max(crate::now_us().wrapping_sub(t), SeqCst);
        self.cur ^= 1;
        GENS[self.cur].store(0, SeqCst);
        let o = &mut self.outs[self.cur];
        o.magic = MAGIC;
        (o.bw, o.bh, o.tx, o.ty) = (BW as u32, BH as u32, self.th.tx as u32, self.th.ty as u32);
        o.frame = frame;
        o.tb = self.th.tb;
        o.tn1 = self.th.tn1;
        o.tw1 = self.th.tw1;
        self.counts = CellCounts::default();
        self.busy_us = 0;
        self.phases = [0; 3];
    }

    /// Slice k of the frame (SLICE_ROWS rows).
    pub fn slice(&mut self, k: usize, pixels: &[u8]) {
        let t = crate::now_us();
        let o = &mut *self.outs[self.cur];
        let r = &mut *self.rows;
        for b in 0..BLOCK_ROWS_PER_SLICE {
            let j = k * BLOCK_ROWS_PER_SLICE + b;
            let c0 = mcycle();
            self.stats.begin_row(j, NT);
            let src = &pixels[b * 4 * WIDTH as usize..];
            cells::block_row_pie(
                src,
                WIDTH as usize,
                NT,
                self.th.row(j),
                &mut r.black[j % 2],
                &mut o.notblack[j * BW..(j + 1) * BW],
                &mut r.white[j % 2],
                &mut o.count[j * CS..(j + 1) * CS],
                &mut r.sums,
                &mut self.stats,
            );
            self.stats.end_row(j, BH);
            let c1 = mcycle();
            self.phases[0] += c1.wrapping_sub(c0);
            if j > 0 {
                let (top, bot) = o.count[(j - 1) * CS..(j + 1) * CS].split_at(CS);
                cells::cand_pie(top, bot, BW - 1, &mut r.cand);
                let c2 = mcycle();
                self.phases[1] += c2.wrapping_sub(c1);
                let (t, u) = ((j - 1) % 2, j % 2);
                let top = BlockRow { black: &r.black[t], notblack: &o.notblack[(j - 1) * BW..j * BW], white: &r.white[t] };
                let bot = BlockRow { black: &r.black[u], notblack: &o.notblack[j * BW..(j + 1) * BW], white: &r.white[u] };
                cells::cell_row(&top, &bot, &r.cand, BW - 1, &mut o.edgel_map[(j - 1) * ES..j * ES], &mut self.counts);
                self.phases[2] += mcycle().wrapping_sub(c2);
            }
        }
        self.busy_us += crate::now_us().wrapping_sub(t);
    }

    /// The frame is complete: publish it to core 0. Returns the output (for a slot copy).
    pub fn finish(&mut self, t_last_slice_us: u32) -> &CellOut {
        self.stats_complete = true;
        let t = crate::now_us();
        let o = &mut *self.outs[self.cur];
        (o.edgels, o.prefilter, o.centroid) = (self.counts.edgels, self.counts.prefilter, self.counts.centroid);
        o.t_last_slice_us = t_last_slice_us;
        self.busy_us += crate::now_us().wrapping_sub(t);
        o.busy_us = self.busy_us;
        PASS_US.fetch_add(self.busy_us, SeqCst);
        for (a, p) in PHASES.iter().zip(&mut self.phases) {
            a.fetch_add(core::mem::take(p), SeqCst);
        }
        PASS_US_MAX.fetch_max(self.busy_us, SeqCst);
        self.gen = self.gen.wrapping_add(1).max(1);
        GENS[self.cur].store(self.gen, SeqCst);
        WAKER.wake();
        o
    }
}

// ---------------------------------------------------------------------------------------------
// Core 0.
// ---------------------------------------------------------------------------------------------

/// Core 0: each complete cell frame -> summary statistics and the robot step.
#[embassy_executor::task]
pub async fn cells_task() {
    let mut result = FrameResult::boxed();
    let mut logic = robot::Logic::new();
    let mut done_gen = 0u32;
    let mut seq = 0u32;
    // SAFETY: all-zero is a valid Interp except `centre`, written right after.
    let mut it: alloc::boxed::Box<Interp> = unsafe {
        let p = alloc::alloc::alloc_zeroed(core::alloc::Layout::new::<Interp>()) as *mut Interp;
        assert!(!p.is_null(), "out of memory for the cell rays");
        core::ptr::addr_of_mut!((*p).centre).write(None);
        alloc::boxed::Box::from_raw(p)
    };
    let mut prior: Option<(f32, f32)> = None;
    loop {
        // The newest complete buffer not seen yet.
        let pick = poll_fn(|cx| {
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
        let (gen, k) = pick;
        if gen.wrapping_sub(done_gen) > 1 && done_gen != 0 {
            ABANDONED.fetch_add(gen.wrapping_sub(done_gen) - 1, SeqCst);
        }
        done_gen = gen;
        let t = crate::now_us();
        let o = unsafe { &*OUTS[k].load(SeqCst) };
        let mut kinds = [0u32; 4];
        for j in 0..BH - 1 {
            for &e in &o.edgel_map[j * ES..j * ES + BW - 1] {
                kinds[(e >> 6) as usize] += 1;
            }
        }
        // Black blocks (count 16) and blocks with no black pixel.
        let (mut full, mut none) = (0u32, 0u32);
        for j in 0..BH {
            for &c in &o.count[j * CS..j * CS + BW] {
                full += (c == 16) as u32;
                none += (c == 0) as u32;
            }
        }
        let (frame, t_last, edgels) = (o.frame, o.t_last_slice_us, o.edgels);
        let (prefilter, centroid) = (o.prefilter, o.centroid);
        // Cell rays: the search reads the buffer (before the generation check), the fit does not.
        let t_rays = crate::now_us();
        cellrays::search(&o.edgel_map, &o.count, &mut it.hits);
        if GENS[k].load(SeqCst) != gen {
            ABANDONED.fetch_add(1, SeqCst);
            continue;
        }
        cellrays::fit(prior, &mut it);
        prior = it.centre;
        let rays_us = crate::now_us().wrapping_sub(t_rays);
        RAYS_US.fetch_add(rays_us, SeqCst);
        RAYS_US_MAX.fetch_max(rays_us, SeqCst);
        RAYS_RANSAC.fetch_add(it.ransac as u32, SeqCst);
        RAYS_DOHYO.fetch_add(it.centre.is_some() as u32, SeqCst);
        RAYS_SPANS.fetch_add(it.nspans as u32, SeqCst);
        let mut hk = [0u32; 4];
        for h in &it.hits {
            hk[h.kind as usize] += 1;
        }
        for (a, &v) in RAYS_HITS.iter().zip(&hk) {
            a.fetch_add(v, SeqCst);
        }
        let c = it.centre.map_or(0x8000_8000, |(x, y)| (x as i16 as u16 as u32) | ((y as i16 as u16 as u32) << 16));
        RAYS_LAST[0].store(c, SeqCst);
        RAYS_LAST[1].store(it.inliers as u32 | (it.npts as u32) << 16, SeqCst);
        let sp = if it.nspans > 0 {
            let s0 = it.spans[0];
            s0.a0 as u32 | (s0.a1 as u32) << 8 | ((s0.nearest as u32).min(0xffff)) << 16
        } else {
            0
        };
        RAYS_LAST[2].store(sp, SeqCst);
        for (a, &v) in KINDS.iter().zip(&kinds) {
            a.fetch_add(v, SeqCst);
        }
        PREFILTER.fetch_add(prefilter, SeqCst);
        CENTROID.fetch_add(centroid, SeqCst);
        FULL_BLACK.fetch_add(full, SeqCst);
        NO_BLACK.fetch_add(none, SeqCst);
        let r = &mut *result;
        r.clear(0);
        seq = seq.wrapping_add(1);
        r.seq = seq;
        (r.frame, r.t_last_slice_us) = (frame, t_last);
        r.edgels = edgels;
        r.t_ready_us = crate::now_us();
        logic.step(r);
        PUBLISHED.fetch_add(1, SeqCst);
        CORE0_US.fetch_add(crate::now_us().wrapping_sub(t), SeqCst);
    }
}
