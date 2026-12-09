//! What the camera core reports to core 0 for each processed frame: per rectangle the counts of
//! the edge detector (`edges.rs`), and the frame's edge segments (up to `MAX_PER_RECT` per
//! rectangle, best first, at most `MAX_FRAME_EDGES` in all).
//!
//! Core 0's edge task (`edge_task.rs`) runs the detector on each rectangle as soon as the camera
//! core has completed it, and publishes the frame's result when its last rectangle is done.
//! Delivery is "latest wins", through a triple buffer (`Publisher` in the edge task, `Receiver`
//! in the robot task): no copies (a result is ~4 KB) and no lock; the robot reads the newest
//! result in place and sees from `seq` how many it missed.

// Fields not read on the board yet are the interface for the robot logic.
#![allow(dead_code)]

use core::future::poll_fn;
use core::sync::atomic::{AtomicPtr, AtomicU8, Ordering::SeqCst};
use core::task::Poll;

use embassy_sync::waitqueue::AtomicWaker;

pub use crate::edges::Edge;
use crate::edges::{self, EdgeDetector, EdgeParams, RectGeom, Tables, MAX_PER_RECT};
use crate::rects::Rect;

/// Rectangles with a result (the others are encoded but not reported).
pub const RESULT_RECTS: usize = 64;
/// Most segments per frame (more are dropped, counted in `FrameResult::edges_dropped`).
pub const MAX_FRAME_EDGES: usize = 160;

/// Edge detection counts of one rectangle, and where its segments are in `FrameResult::edges`.
#[derive(Clone, Copy, Debug, Default)]
pub struct RectResult {
    /// The rectangle's position this frame (window pixels).
    pub x: u16,
    pub y: u16,
    /// Edgels (thinned edge pixels) and chains.
    pub edgels: u16,
    pub chains: u16,
    /// Its segments: `FrameResult::edges[first .. first + n]`, best first.
    pub first: u8,
    pub n: u8,
    /// The frame's edgel budget ran out before or during this rectangle.
    pub truncated: bool,
}

#[derive(Clone, Copy, Debug)]
pub struct FrameResult {
    /// Results published so far (from 1): a jump means core 0 missed some.
    pub seq: u32,
    /// Frame number (as in the slot headers).
    pub frame: u32,
    /// Last slice of the frame in memory, and result published (us, low 32 bits).
    pub t_last_slice_us: u32,
    pub t_ready_us: u32,
    /// Camera-core time spent on this frame: encoding, edge detection, copying to slots.
    pub encode_us: u32,
    pub edge_us: u32,
    pub copy_us: u32,
    /// Gray stretch range used.
    pub gray_lo: u16,
    pub gray_hi: u16,
    /// Edgels in the frame.
    pub edgels: u32,
    /// Segments that did not fit in `edges`.
    pub edges_dropped: u16,
    pub n_edges: u16,
    pub n_rects: u8,
    pub rects: [RectResult; RESULT_RECTS],
    pub edges: [Edge; MAX_FRAME_EDGES],
}

impl FrameResult {
    /// A zeroed result on the heap, built in place (it is ~4 KB: no stack temporary).
    pub fn boxed() -> alloc::boxed::Box<Self> {
        // All fields are integers, bools and arrays of them: all zeros is a valid value.
        unsafe { alloc::boxed::Box::<Self>::new_zeroed().assume_init() }
    }

    pub const fn new() -> Self {
        Self {
            seq: 0,
            frame: 0,
            t_last_slice_us: 0,
            t_ready_us: 0,
            encode_us: 0,
            edge_us: 0,
            copy_us: 0,
            gray_lo: 0,
            gray_hi: 0,
            edgels: 0,
            edges_dropped: 0,
            n_edges: 0,
            n_rects: 0,
            rects: [RectResult { x: 0, y: 0, edgels: 0, chains: 0, first: 0, n: 0, truncated: false }; RESULT_RECTS],
            edges: [Edge { x0: 0, y0: 0, x1: 0, y1: 0, nx: 0, ny: 0, edgels: 0, dark: 0, bright: 0, contrast: 0, rms: 0, rect: 0, flags: 0 };
                MAX_FRAME_EDGES],
        }
    }

    pub fn rects(&self) -> &[RectResult] {
        &self.rects[..self.n_rects as usize]
    }

    pub fn edges(&self) -> &[Edge] {
        &self.edges[..self.n_edges as usize]
    }

    /// The segments of rectangle `i` (if it has a result).
    pub fn rect_edges(&self, i: usize) -> &[Edge] {
        self.rects().get(i).map_or(&[], |r| &self.edges[r.first as usize..r.first as usize + r.n as usize])
    }

    /// Start a frame of `n_rects` rectangles.
    pub fn clear(&mut self, n_rects: usize) {
        self.n_rects = n_rects.min(RESULT_RECTS) as u8;
        self.edgels = 0;
        self.edges_dropped = 0;
        self.n_edges = 0;
    }
}

// ---------------------------------------------------------------------------------------------
// Camera core -> core 0, latest result wins: a triple buffer.
// ---------------------------------------------------------------------------------------------

/// The three buffers (allocated by `Publisher::new`).
static BUFFERS: AtomicPtr<FrameResult> = AtomicPtr::new(core::ptr::null_mut());
/// The buffer in the middle (bits 0..1) and whether it holds a result not taken yet (`FRESH`).
/// The publisher owns one other buffer (the back one), the receiver the third (the front one).
static MIDDLE: AtomicU8 = AtomicU8::new(1);
const FRESH: u8 = 4;
static WAKER: AtomicWaker = AtomicWaker::new();

fn buffer(i: u8) -> *mut FrameResult {
    unsafe { BUFFERS.load(SeqCst).add(i as usize) }
}

/// The camera core's end (one only).
pub struct Publisher {
    back: u8,
    last: u8,
    seq: u32,
}

impl Publisher {
    pub fn new() -> Self {
        assert!(BUFFERS.load(SeqCst).is_null(), "one publisher only");
        // Three zeroed results, built in place (no stack temporaries).
        let p = unsafe { alloc::boxed::Box::<[FrameResult; 3]>::new_zeroed().assume_init() };
        BUFFERS.store(alloc::boxed::Box::into_raw(p).cast(), SeqCst);
        Self { back: 0, last: 1, seq: 0 }
    }

    /// The result being built.
    pub fn back(&mut self) -> &mut FrameResult {
        unsafe { &mut *buffer(self.back) }
    }

    /// The last result published (read-only: the receiver may be reading it too).
    pub fn last(&self) -> &FrameResult {
        unsafe { &*buffer(self.last) }
    }

    /// Publish the back buffer (setting its `seq`) and take the middle one as the next back one.
    pub fn publish(&mut self) {
        self.seq = self.seq.wrapping_add(1);
        self.back().seq = self.seq;
        let old = MIDDLE.swap(self.back | FRESH, SeqCst);
        (self.last, self.back) = (self.back, old & 3);
        WAKER.wake();
    }
}

/// Core 0's end (one only).
pub struct Receiver {
    front: u8,
}

impl Receiver {
    pub const fn new() -> Self {
        Self { front: 2 }
    }

    /// The newest result not received yet (waits for one). Valid until the next call.
    pub async fn next(&mut self) -> &FrameResult {
        poll_fn(|cx| {
            WAKER.register(cx.waker());
            if MIDDLE.load(SeqCst) & FRESH == 0 {
                return Poll::Pending;
            }
            let old = MIDDLE.swap(self.front, SeqCst);
            self.front = old & 3;
            Poll::Ready(())
        })
        .await;
        unsafe { &*buffer(self.front) }
    }
}

/// Edge detection (core 0): the detector, its parameters, this frame's tables and edgel
/// budget.
pub struct FrameEdges {
    pub detector: EdgeDetector,
    pub params: EdgeParams,
    tables: Tables,
    /// Edgels per frame (the chaining costs per edgel: a cluttered scene must not overrun the
    /// frame).
    pub budget: u32,
    left: u32,
    /// The detector's output (kept: zeroing it per rectangle cost a ROM memset).
    found: [Edge; MAX_PER_RECT],
}

impl FrameEdges {
    pub fn new(rects: &[Rect], params: EdgeParams, budget: u32) -> Self {
        let (w, h) = rects.iter().fold((8, 1), |(w, h), r| (w.max(r.w as usize), h.max(r.h as usize)));
        Self { detector: EdgeDetector::new(w, h), params, tables: Tables::new(&[0; 16]), budget, left: budget, found: [Edge::default(); MAX_PER_RECT] }
    }

    /// Frame start, with the encoder's kernel parameters of this frame.
    pub fn start(&mut self, kernel_params: &[i16; 16]) {
        self.tables.update(kernel_params);
        self.left = self.budget;
    }

    /// Detect the segments of rectangle `i` (`r`, output `out`) into `result`.
    pub fn rect(&mut self, i: usize, r: &Rect, out: &[u16], result: &mut FrameResult) {
        let g = RectGeom { x: r.x, y: r.y, w: r.w, h: r.h, bin: r.bin };
        let found = &mut self.found;
        let s = self.detector.detect(&g, i as u8, out, &self.tables, &self.params, self.left, found);
        self.left -= (s.edgels as u32).min(self.left);
        result.edgels += s.edgels as u32;
        let first = result.n_edges as usize;
        let n = (s.found as usize).min(MAX_FRAME_EDGES - first);
        result.edges[first..first + n].copy_from_slice(&found[..n]);
        result.n_edges += n as u16;
        result.edges_dropped += s.found as u16 - n as u16;
        if i < RESULT_RECTS {
            result.rects[i] = RectResult {
                x: r.x,
                y: r.y,
                edgels: s.edgels,
                chains: s.chains,
                first: first.min(255) as u8,
                n: n as u8,
                truncated: s.truncated,
            };
        }
    }
}

/// The PIE kernels (steps 1 + 2) against the scalar reference: random outputs with realistic
/// gradients and fully random ones, odd and even widths, several thresholds. Then the whole
/// detector (PIE vs reference masks) on the same data. Returns the number of cases.
pub fn check_edges() -> Result<usize, alloc::string::String> {
    // On the heap without a stack temporary: the camera core's stack is 16 KB.
    let mut buf = crate::rects::InternalBuf::<u16>::zeroed(448 * 34).ok_or("edge check: no memory")?;
    let mut det = EdgeDetector::new(448, 34);
    let mut seed = 0x1234_5678u32;
    let mut rnd = move || {
        seed ^= seed << 13;
        seed ^= seed >> 17;
        seed ^= seed << 5;
        seed
    };
    let mut cases = 0;
    let shapes = [(8u16, 1u16, 1u8), (16, 16, 1), (24, 3, 1), (64, 16, 2), (192, 34, 1), (440, 16, 1), (448, 16, 1), (56, 8, 2)];
    for (k, &(w, h, bin)) in shapes.iter().enumerate() {
        let n = w as usize * h as usize;
        for kind in 0..3 {
            for v in buf[..n].iter_mut() {
                let s = rnd();
                *v = match kind {
                    0 => s as u16,                                                                           // anything
                    1 => (s as u16) & 0xC7C7 ^ if s & 0x1_0000 != 0 { 0xF8F8 } else { 0 },                 // small
                    _ => if s & 0x7 == 0 { s as u16 } else { (s as u16) & 0x0303 },                          // sparse
                };
                // The encoder saturates q at +-31: q = -32 (bytes 0x80..0x83) never occurs (and
                // would overflow the kernels' byte lanes).
                for shift in [0, 8] {
                    if (*v >> shift) & 0xFC == 0x80 {
                        *v ^= 0x40 << shift;
                    }
                }
            }
            // Smooth ramps along x so that chains and segments occur.
            if kind == 2 {
                for j in 0..h as usize {
                    let c = (rnd() as usize) % w as usize;
                    for i in c.saturating_sub(1)..(c + 2).min(w as usize) {
                        buf[j * w as usize + i] = 0x0040 | if i == c { 0x0080 } else { 0 }; // dx > 0
                    }
                }
            }
            let g = RectGeom { x: 16 * bin as u16, y: 4 * bin as u16, w, h, bin };
            let out = &buf[..n];
            for t in [0u8, 1, 4, 8, 16, 31, 62] {
                let a: alloc::vec::Vec<u16> = det.masks(&g, out, t, false).to_vec();
                let b = det.masks(&g, out, t, true);
                if a != b {
                    let m = a.iter().zip(b).position(|(x, y)| x != y).unwrap_or(0);
                    return Err(alloc::format!(
                        "edge masks: {w}x{h} kind {kind} threshold {t}: word {m}: reference {:04x}, PIE {:04x}",
                        a[m],
                        b[m]
                    ));
                }
                cases += 1;
            }
            let tables = Tables::new(&[1024, 64, 3, 1024, 64, 3, 400, 16, 1024, 2048, 0, 0, 0, 0, 0, 0]);
            let mut p = EdgeParams::default();
            p.min_edgels = 3;
            p.min_length = 4.0;
            let (mut fa, mut fb) = ([Edge::default(); MAX_PER_RECT], [Edge::default(); MAX_PER_RECT]);
            det.use_pie = false;
            let sa = det.detect(&g, k as u8, out, &tables, &p, u32::MAX, &mut fa);
            det.use_pie = true;
            let sb = det.detect(&g, k as u8, out, &tables, &p, u32::MAX, &mut fb);
            if (sa.edgels, sa.chains, sa.found) != (sb.edgels, sb.chains, sb.found) || fa != fb {
                return Err(alloc::format!("edge detector: {w}x{h} kind {kind}: reference {sa:?}, PIE {sb:?}"));
            }
            cases += 1;
        }
    }
    let _ = edges::MAX_CHAINS;
    Ok(cases)
}
