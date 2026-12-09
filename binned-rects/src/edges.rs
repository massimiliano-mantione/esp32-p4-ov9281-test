//! Edge segments of one encoded rectangle: the "remarkable" straight edges that the robot logic
//! assembles into the arena border, the line and the opponent's sides.
//!
//! Self-contained (`core` + `alloc` only): the host tool `tools/edges-host` includes this very
//! file and runs it on dumped slots, so that the board and the host compute the same segments.
//!
//! # Pipeline (per rectangle, as soon as it is encoded)
//! 1. **Candidates** (`edge_mag_rows`, PIE, 16 px per step): from each encoded pixel the byte
//!    `M = 2 (|q(dx)| + |q(dy)|) + v` where `v` = 1 if |q(dy)| > |q(dx)| (gradient mostly vertical),
//!    or 0 below the threshold (`2 (|q(dx)| + |q(dy)|) < 2 T`). M is even for horizontal
//!    gradients, odd for vertical ones, and at most 125 (the encoder saturates q at +-31; q = -32
//!    would overflow the kernels' signed byte lanes). Rows go into a map with a zero row above
//!    and below and 16 zero bytes between rows (`MapLayout`).
//! 2. **Thinning** (`edge_nms_rows`, PIE): non-maximum suppression along the gradient's main axis.
//!    A candidate C is an edge pixel ("edgel") if `C + 1 > A` and `C > B`, with A, B its left and
//!    right neighbours (M even) or those above and below (M odd); out of the rectangle M = 0. The
//!    result is a bit mask, 16 bits per 16 pixels, in the order the PIE produces it: bit b < 8 is
//!    pixel 2b, bit 8 + b is pixel 2b + 1.
//! 3. **Chaining** (scalar, only over the edgels): rows top to bottom, pixels left to right; an
//!    edgel joins the chain of an 8-connected neighbour already seen (left, up-left, up, up-right)
//!    whose gradient direction is within the link angle (`link_cos`) of its own, and it merges two
//!    such chains if they are compatible with each other. Integers only: directions in 1/256
//!    turns, an edgel's from a table on its two q values, a chain's from its gradient sums
//!    (`Tables::dir`, refreshed at 2, 4, 8, then every 16 edgels, and at merges). So a chain
//!    has one gradient direction and polarity: curves split where they turn, zigzags never link.
//!    Each chain keeps moments (position, gradient, magnitude), its extreme points and the gray
//!    levels sampled on both sides (`side_px` away along the gradient).
//! 4. **Segments**: the line through the chain's centroid, normal to its mean gradient. Kept if
//!    the edgels lie close to it (rms distance <= `max_rms` output px), the directions agree (coherence
//!    |sum g| / sum |g| >= `min_coherence`), and it is long enough: >= `min_length` window px, or,
//!    for a segment that runs from the rectangle's top row to its bottom row (a steep edge across a
//!    band), >= `span_fraction` of the rectangle's height. Score = length x contrast, x
//!    `dark_bonus` if the dark side is darker than `dark_dn`. The best `MAX_PER_RECT` are reported.

#![allow(dead_code)]

use alloc::vec;
use alloc::vec::Vec;

/// Segments reported per rectangle.
pub const MAX_PER_RECT: usize = 8;
/// Fixed point of the segment coordinates (window px x 16).
pub const SUBPX: f32 = 16.0;
/// Fixed point of the unit normals.
pub const UNIT: f32 = 16384.0;
/// Most chains per rectangle (edgels that would start another one are dropped).
pub const MAX_CHAINS: usize = 256;
/// Filter gain: a clean step of 1 DN gives a derivative of 96 (2 x 3 x 16, see rects.rs).
pub const DN_GAIN: f32 = 96.0;

/// Flags of an `Edge`.
pub const TOUCH_TOP: u8 = 1;
pub const TOUCH_BOTTOM: u8 = 2;
pub const TOUCH_LEFT: u8 = 4;
pub const TOUCH_RIGHT: u8 = 8;
/// The dark side is darker than `EdgeParams::dark_dn`.
pub const DARK: u8 = 16;
/// Kept for spanning the rectangle top to bottom, although shorter than `min_length`.
pub const SPAN: u8 = 32;

/// One segment, in window coordinates (x to the right, y downwards).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Edge {
    /// End points (window px x `SUBPX`). Walking from 0 to 1, the bright side is on the right.
    pub x0: i16,
    pub y0: i16,
    pub x1: i16,
    pub y1: i16,
    /// Unit normal (x `UNIT`), towards the bright side: the mean gradient direction.
    pub nx: i16,
    pub ny: i16,
    /// Edgels in the chain.
    pub edgels: u16,
    /// Gray level on each side (raw DN, from the 16 levels of the gray stretch).
    pub dark: u8,
    pub bright: u8,
    /// Mean step height (DN): mean gradient magnitude / `DN_GAIN`.
    pub contrast: u8,
    /// Rms distance of the edgels from the line (window px x `SUBPX`).
    pub rms: u8,
    /// Rectangle index in the frame's set.
    pub rect: u8,
    pub flags: u8,
}

impl Edge {
    pub fn p0(&self) -> (f32, f32) {
        (self.x0 as f32 / SUBPX, self.y0 as f32 / SUBPX)
    }

    pub fn p1(&self) -> (f32, f32) {
        (self.x1 as f32 / SUBPX, self.y1 as f32 / SUBPX)
    }

    pub fn normal(&self) -> (f32, f32) {
        (self.nx as f32 / UNIT, self.ny as f32 / UNIT)
    }

    pub fn length(&self) -> f32 {
        let (a, b) = (self.p0(), self.p1());
        sqrt((b.0 - a.0) * (b.0 - a.0) + (b.1 - a.1) * (b.1 - a.1))
    }
}

/// A rectangle's geometry (as `rects::Rect`): window pixels x .. x + bin * w, y .. y + bin * h.
#[derive(Clone, Copy, Debug)]
pub struct RectGeom {
    pub x: u16,
    pub y: u16,
    pub w: u16,
    pub h: u16,
    pub bin: u8,
}

#[derive(Clone, Copy, Debug)]
pub struct EdgeParams {
    /// Candidate threshold T on |q(dx)| + |q(dy)| (companded units), at bin 1 and at bin 2.
    pub threshold: [u8; 2],
    /// Fewest edgels in a chain worth fitting.
    pub min_edgels: u16,
    /// Shortest segment (window px).
    pub min_length: f32,
    /// A segment from the top row to the bottom row is kept from this fraction of the height.
    pub span_fraction: f32,
    /// Largest rms distance of the edgels from the line (output px: the staircase of a diagonal
    /// edge alone gives 0.3..0.5 at any bin).
    pub max_rms: f32,
    pub min_coherence: f32,
    /// Cosine of the largest angle between an edgel's gradient and its chain's.
    pub link_cos: f32,
    /// Distance of the side samples from the edgel (window px).
    pub side_px: f32,
    pub dark_dn: u8,
    pub dark_bonus: f32,
}

impl Default for EdgeParams {
    fn default() -> Self {
        Self {
            threshold: [12, 8],
            min_edgels: 8,
            min_length: 20.0,
            span_fraction: 0.75,
            max_rms: 0.75,
            min_coherence: 0.9,
            link_cos: 0.906, // 25 degrees
            side_px: 3.0,
            dark_dn: 40,
            dark_bonus: 2.0,
        }
    }
}

/// Per-frame decoding tables, from the encoder's kernel parameters (`RectEncoder::params`).
#[derive(Clone, Debug)]
pub struct Tables {
    /// Derivative of each companded |q| (the middle of its interval; the encoder saturates at 31,
    /// but the byte can hold -32).
    pub deriv: [i32; 33],
    /// The signed derivative of a byte `b` of an output pixel, at `b >> 2` (6 bits, two's
    /// complement q).
    pub deriv_signed: [i32; 64],
    /// Raw DN of each gray level (the middle of its interval of s = 32 x DN).
    pub gray_dn: [u8; 16],
    /// Gradient direction (1/256 turns, atan2(gy, gx)) of an output pixel, at
    /// `(lo >> 2) | (hi >> 2) << 6` (`EDGEL_DIR` entries).
    pub edgel_dir: Vec<u8>,
    /// Direction of a small vector (x, y), both in -32..31, at `(x & 63) | (y & 63) << 6`.
    pub small_dir: Vec<u8>,
    /// The kernel parameters these tables were made for.
    pub params: [i16; 16],
}

/// Direction in 1/256 turns.
fn turns(y: f32, x: f32) -> u8 {
    (libm::roundf(libm::atan2f(y, x) * (128.0 / core::f32::consts::PI)) as i32 & 255) as u8
}

impl Tables {
    /// Without the direction tables.
    fn new_light(params: &[i16; 16]) -> Self {
        let (knee, fine, coarse) = (params[0] as i32, (params[1] as i32).max(1), (params[2] as i32).max(1));
        let q_knee = (knee * fine) >> 12;
        let deriv = core::array::from_fn(|q| {
            let a = q as i32;
            if a == 0 {
                0
            } else if a <= q_knee {
                ((2 * a + 1) * 4096) / (2 * fine)
            } else {
                knee + ((2 * (a - q_knee) + 1) * 4096) / (2 * coarse)
            }
        });
        let (off, sc) = (params[6] as f32, (params[7] as f32).max(1.0));
        let gray_dn = core::array::from_fn(|l| ((off + (l as f32 + 0.5) * 4096.0 / sc) / 32.0).clamp(0.0, 255.0) as u8);
        let deriv_signed: [i32; 64] = core::array::from_fn(|k| if k < 32 { deriv[k] } else { -deriv[64 - k] });
        Self { deriv, deriv_signed, gray_dn, edgel_dir: Vec::new(), small_dir: Vec::new(), params: *params }
    }

    pub fn new(params: &[i16; 16]) -> Self {
        let mut t = Self::new_light(params);
        let d = &t.deriv_signed;
        t.edgel_dir = (0..4096).map(|k| turns(d[k >> 6] as f32, d[k & 63] as f32)).collect();
        let small = |v: usize| ((v as i32) << 26 >> 26) as f32;
        t.small_dir = (0..4096).map(|k| turns(small(k >> 6), small(k & 63))).collect();
        t
    }

    /// New kernel parameters: rebuilds the direction table only if the companding changed (the
    /// gray stretch changes from frame to frame).
    pub fn update(&mut self, params: &[i16; 16]) {
        if params[..3] == self.params[..3] {
            let mut small = Tables::new_light(params);
            core::mem::swap(&mut small.edgel_dir, &mut self.edgel_dir);
            core::mem::swap(&mut small.small_dir, &mut self.small_dir);
            *self = small;
        } else if *params != self.params {
            *self = Tables::new(params);
        }
    }

    /// Direction (1/256 turns) of a sum of gradients.
    #[inline]
    fn dir(&self, gx: i32, gy: i32) -> u8 {
        let mut m = gx.unsigned_abs().max(gy.unsigned_abs());
        let mut s = 0;
        // Shifts that keep m >= 32, then single steps (at most 5): the smallest s with m >> s < 32.
        if m >= 1 << 15 {
            m >>= 10;
            s = 10;
        }
        if m >= 1 << 10 {
            m >>= 5;
            s += 5;
        }
        while m >= 32 {
            m >>= 1;
            s += 1;
        }
        let (x, y) = (gx >> s, gy >> s);
        unsafe { *self.small_dir.get_unchecked(((x & 63) | (y & 63) << 6) as usize) }
    }
}

/// Angular distance of two directions (1/256 turns).
#[inline(always)]
fn dir_diff(a: u8, b: u8) -> u8 {
    (a.wrapping_sub(b) as i8).unsigned_abs()
}

/// Index of the lowest set bit of `b` != 0 (de Bruijn: the core has no ctz instruction).
#[inline(always)]
fn ctz(b: u32) -> u32 {
    const T: [u8; 32] = [
        0, 1, 28, 2, 29, 14, 24, 3, 30, 22, 20, 15, 25, 17, 4, 8, 31, 27, 13, 23, 21, 19, 16, 7, 26, 12, 18, 6, 11, 5, 10, 9,
    ];
    T[((b & b.wrapping_neg()).wrapping_mul(0x077C_B531) >> 27) as usize] as u32
}

/// Counts of one rectangle's detection.
#[derive(Clone, Copy, Debug, Default)]
pub struct RectStats {
    pub edgels: u16,
    pub chains: u16,
    /// Edgels dropped because the chain table was full.
    pub dropped: u16,
    /// Chains fitted (enough edgels) and segments kept, before the top-`MAX_PER_RECT` cut.
    pub fitted: u16,
    pub kept: u16,
    /// Edgels in the fitted chains.
    pub fitted_edgels: u16,
    pub found: u8,
    /// The edgel budget ran out: the rows after it were not chained.
    pub truncated: bool,
}

// ---------------------------------------------------------------------------------------------
// Steps 1 and 2: candidate map and thinning (PIE kernels and their scalar reference).
// ---------------------------------------------------------------------------------------------

/// The candidate map of a w x h rectangle: row j at `start(j)`, `stride` bytes apart, 16 zero
/// bytes before each row, zero rows -1 and h.
#[derive(Clone, Copy, Debug)]
pub struct MapLayout {
    pub w: usize,
    pub h: usize,
    /// 16-pixel groups per row.
    pub n16: usize,
    pub stride: usize,
}

impl MapLayout {
    pub fn new(w: usize, h: usize) -> Self {
        let n16 = w.div_ceil(16);
        Self { w, h, n16, stride: 16 * n16 + 16 }
    }

    pub fn start(&self, j: isize) -> usize {
        (16 + (j + 1) * self.stride as isize) as usize
    }

    pub fn bytes(&self) -> usize {
        16 + (self.h + 2) * self.stride
    }
}

/// M of one encoded pixel (step 1) for threshold `t`.
pub fn candidate(p: u16, t: u8) -> u8 {
    let ax = ((((p as u8) & 0xFC) as i8) >> 1).unsigned_abs(); // 2 |q(dx)|
    let ay = (((((p >> 8) as u8) & 0xFC) as i8) >> 1).unsigned_abs();
    let s = ax + ay;
    if s as u32 >= 2 * t as u32 { s + (ay > ax) as u8 } else { 0 }
}

/// Spread the bits of a byte to the even bits of a u16.
const fn spread(b: u8) -> u16 {
    let mut x = b as u16;
    x = (x | (x << 4)) & 0x0F0F;
    x = (x | (x << 2)) & 0x3333;
    x = (x | (x << 1)) & 0x5555;
    x
}

const SPREAD: [u16; 256] = {
    let mut t = [0u16; 256];
    let mut i = 0;
    while i < 256 {
        t[i] = spread(i as u8);
        i += 1;
    }
    t
};

/// A mask word as the PIE writes it -> bit i = pixel i of the 16.
pub fn unpermute(m: u16) -> u16 {
    SPREAD[(m & 0xFF) as usize] | (SPREAD[(m >> 8) as usize] << 1)
}

/// Pixel i of the 16 -> its bit in a mask word as the PIE writes it.
pub fn permuted_bit(i: usize) -> u16 {
    1 << ((i >> 1) | ((i & 1) << 3))
}

/// Scalar reference of steps 1 + 2: the candidate map into `map` (`layout.bytes()`, zeroed by the
/// caller where nothing is written: the pads and the zero rows), the masks into `mask`
/// (`layout.n16 * h` words).
pub fn reference_masks(out: &[u16], layout: &MapLayout, t: u8, map: &mut [u8], mask: &mut [u16]) {
    let MapLayout { w, h, n16, .. } = *layout;
    for j in 0..h {
        let s = layout.start(j as isize);
        for i in 0..16 * n16 {
            map[s + i] = if i < w { candidate(out[j * w + i], t) } else { 0 };
        }
    }
    let at = |map: &[u8], i: isize, j: isize| -> u8 {
        if i < 0 || i >= w as isize || j < 0 || j >= h as isize { 0 } else { map[layout.start(j) + i as usize] }
    };
    for j in 0..h as isize {
        for k in 0..n16 {
            let mut word = 0u16;
            for l in 0..16 {
                let i = (16 * k + l) as isize;
                let c = at(map, i, j);
                let (a, b) = if c & 1 == 0 { (at(map, i - 1, j), at(map, i + 1, j)) } else { (at(map, i, j - 1), at(map, i, j + 1)) };
                if c as u32 + 1 > a as u32 && c > b {
                    word |= permuted_bit(l);
                }
            }
            mask[j as usize * n16 + k] = word;
        }
    }
}

#[cfg(target_arch = "riscv32")]
unsafe extern "C" {
    fn edge_mag_rows(out: *const u16, n8: u32, rows: u32, map: *mut u8, stride: u32, params: *const u8);
    fn edge_nms_rows(map: *const u8, stride: u32, n16: u32, rows: u32, mask: *mut u16, params: *const u8);
}

/// Constants of the kernels (16-byte vectors): 0xFC, 1, 2 T - 1 broadcast; then the s16 bit
/// weights 1, 2, .. 128.
#[repr(C, align(16))]
struct KernelConsts([u8; 48]);

impl KernelConsts {
    fn new(t: u8) -> Self {
        let mut c = [0u8; 48];
        c[0] = 0xFC;
        c[1] = 1;
        c[2] = (2 * t as i32 - 1).clamp(-128, 127) as i8 as u8;
        for k in 0..8 {
            c[16 + 2 * k] = 1 << k;
        }
        Self(c)
    }
}

/// The two PIE kernels separately (`stage` 1 or 2), for timing.
#[cfg(target_arch = "riscv32")]
pub fn pie_stage(stage: u8, out: &[u16], layout: &MapLayout, t: u8, map: &mut [u8], mask: &mut [u16]) {
    let MapLayout { w, h, n16, stride } = *layout;
    let c = KernelConsts::new(t);
    unsafe {
        let m = map.as_mut_ptr();
        if stage == 1 {
            edge_mag_rows(out.as_ptr(), (w / 8) as u32, h as u32, m.add(layout.start(0)), stride as u32, c.0.as_ptr());
        } else {
            edge_nms_rows(m.add(layout.start(0)), stride as u32, n16 as u32, h as u32, mask.as_mut_ptr(), c.0.as_ptr());
        }
    }
}

/// Steps 1 + 2 with the PIE kernels (same result as `reference_masks`). `out` and `map` must be
/// 16-byte aligned.
#[cfg(target_arch = "riscv32")]
pub fn pie_masks(out: &[u16], layout: &MapLayout, t: u8, map: &mut [u8], mask: &mut [u16]) {
    let MapLayout { w, h, n16, stride } = *layout;
    debug_assert!(out.as_ptr() as usize % 16 == 0 && map.as_ptr() as usize % 16 == 0 && w % 8 == 0);
    let c = KernelConsts::new(t);
    unsafe {
        let m = map.as_mut_ptr();
        edge_mag_rows(out.as_ptr(), (w / 8) as u32, h as u32, m.add(layout.start(0)), stride as u32, c.0.as_ptr());
        edge_nms_rows(m.add(layout.start(0)), stride as u32, n16 as u32, h as u32, mask.as_mut_ptr(), c.0.as_ptr());
    }
}

// ---------------------------------------------------------------------------------------------
// Steps 3 and 4: chains and segments (scalar).
// ---------------------------------------------------------------------------------------------

const NONE: u16 = u16::MAX;

/// Board: cycles spent in steps 1-2, 3 and 4 (summed over calls; for profiling).
pub static PROFILE: [core::sync::atomic::AtomicU32; 6] = [const { core::sync::atomic::AtomicU32::new(0) }; 6];
pub static PROFILE_INSTRET: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

#[inline(always)]
fn instret() -> u32 {
    #[cfg(target_arch = "riscv32")]
    {
        let c: u32;
        unsafe { core::arch::asm!("csrr {0}, minstret", out(reg) c) };
        c
    }
    #[cfg(not(target_arch = "riscv32"))]
    0
}

#[inline(always)]
fn cycles() -> u32 {
    #[cfg(target_arch = "riscv32")]
    {
        let c: u32;
        unsafe { core::arch::asm!("csrr {0}, mcycle", out(reg) c) };
        c
    }
    #[cfg(not(target_arch = "riscv32"))]
    0
}

/// Count the cycles and instructions of the phases in `PROFILE` (the counters cost ~7 atomic
/// operations per rectangle).
pub const PROFILE_PHASES: bool = false;

fn profile(k: usize, since: u32) -> u32 {
    use core::sync::atomic::Ordering::Relaxed;
    if !PROFILE_PHASES {
        return since;
    }
    let now = cycles();
    let i = instret();
    PROFILE[k].fetch_add(now.wrapping_sub(since), Relaxed);
    PROFILE[k + 3].fetch_add(i.wrapping_sub(PROFILE_INSTRET.swap(i, Relaxed)), Relaxed);
    now
}

/// Host tool: print the rejected chains.
#[cfg(not(target_arch = "riscv32"))]
pub static DEBUG: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
/// Largest rectangle (output px) the chain sums support: u32 second moments need
/// (w - 1)^2 * w * h < 2^32.
pub const MAX_W: usize = 512;
pub const MAX_PIXELS: usize = 8192;

// The same (correctly rounded) results on the board and on the host.
#[cfg(not(target_arch = "riscv32"))]
fn sqrt(x: f32) -> f32 {
    libm::sqrtf(x)
}

/// The FPU's `fsqrt.s` (IEEE, correctly rounded: the same results as libm's on the host).
#[cfg(target_arch = "riscv32")]
fn sqrt(x: f32) -> f32 {
    let r: f32;
    unsafe { core::arch::asm!("fsqrt.s {0}, {1}", out(freg) r, in(freg) x, options(pure, nomem, nostack)) };
    r
}

/// Round half away from zero, exact (= `roundf`), without libm's bit fiddling.
fn round(x: f32) -> f32 {
    if !(x.abs() < 8_388_608.0) {
        return x;
    }
    let t = x as i32 as f32;
    let d = x - t; // exact
    if d >= 0.5 {
        t + 1.0
    } else if d <= -0.5 {
        t - 1.0
    } else {
        t
    }
}

/// What is accumulated per edgel (kept small: this is the per-edgel cost). Coordinates in output
/// px of the rectangle.
#[derive(Clone, Copy, Default)]
struct Chain {
    n: u32,
    sx: u32,
    sy: u32,
    sxx: u32,
    syy: u32,
    sxy: u32,
    /// Sum of the decoded gradients.
    gx: i32,
    gy: i32,
    mag: u32,
    x0: u16,
    x1: u16,
    y0: u16,
    y1: u16,
    /// Direction of (gx, gy): the first edgel's, refreshed at n = 2, 4, 8, then every 16 edgels,
    /// and at merges.
    dir: u8,
}

impl Chain {
    fn merge(&mut self, o: &Chain) {
        self.n += o.n;
        self.sx += o.sx;
        self.sy += o.sy;
        self.sxx += o.sxx;
        self.syy += o.syy;
        self.sxy += o.sxy;
        self.gx += o.gx;
        self.gy += o.gy;
        self.mag += o.mag;
        self.x0 = self.x0.min(o.x0);
        self.x1 = self.x1.max(o.x1);
        self.y0 = self.y0.min(o.y0);
        self.y1 = self.y1.max(o.y1);
    }
}


#[repr(C, align(16))]
#[derive(Clone, Copy)]
struct Align16([u8; 16]);

/// The edge detector's buffers, sized for the largest rectangle it will see.
pub struct EdgeDetector {
    /// Candidate map (16-byte aligned chunks).
    map: Vec<Align16>,
    mask: Vec<u16>,
    /// Chain label per column of the previous / current row (index = column + 2), tagged with
    /// its row: `(tag_base + row + 2) << 8 | chain` (anything else is not an edgel of that row).
    prev: Vec<u16>,
    cur: Vec<u16>,
    /// The chains (`MAX_CHAINS`, fixed: no reallocation in the loop) and their union-find parents.
    chains: Vec<Chain>,
    parent: Vec<u16>,
    n_chains: usize,
    /// Tags of the next rectangle's rows start after this one.
    tag_base: u16,
    /// `EdgeParams::link_cos` (bits) and its angle.
    link: (u32, u8),
    /// The segments kept for the current rectangle, best first.
    best: Vec<(f32, Edge)>,
    pub use_pie: bool,
}

impl EdgeDetector {
    /// For rectangles of at most `max_w` x `max_h` output pixels.
    pub fn new(max_w: usize, max_h: usize) -> Self {
        let layout = MapLayout::new(max_w, max_h);
        Self {
            map: vec![Align16([0; 16]); layout.bytes().div_ceil(16)],
            mask: vec![0; layout.n16 * max_h],
            prev: vec![NONE; max_w + 4],
            cur: vec![NONE; max_w + 4],
            chains: vec![Chain::default(); MAX_CHAINS],
            parent: vec![0; MAX_CHAINS],
            n_chains: 0,
            tag_base: 0,
            link: (u32::MAX, 0),
            best: Vec::with_capacity(MAX_PER_RECT + 1),
            use_pie: cfg!(target_arch = "riscv32"),
        }
    }

    pub fn memory(&self) -> usize {
        self.map.len() * 16
            + self.mask.len() * 2
            + (self.prev.len() + self.cur.len()) * 2
            + MAX_CHAINS * (core::mem::size_of::<Chain>() + 2)
            + (MAX_PER_RECT + 1) * core::mem::size_of::<(f32, Edge)>()
    }

    fn map_bytes(&mut self) -> &mut [u8] {
        unsafe { core::slice::from_raw_parts_mut(self.map.as_mut_ptr().cast::<u8>(), self.map.len() * 16) }
    }

    /// Steps 1 + 2 only: the masks of rectangle `g`'s output `out`.
    pub fn masks(&mut self, g: &RectGeom, out: &[u16], t: u8, pie: bool) -> &[u16] {
        let layout = MapLayout::new(g.w as usize, g.h as usize);
        // (The PIE kernel zeroes the border rows itself: no memset, which runs from ROM here.)
        if !pie || !cfg!(target_arch = "riscv32") {
            self.prepare_map(&layout);
        }
        let n = layout.n16 * layout.h;
        let mut mask = core::mem::take(&mut self.mask);
        compute_masks(out, &layout, t, self.map_bytes(), &mut mask[..n], pie);
        self.mask = mask;
        &self.mask[..n]
    }

    /// The map and the mask buffer (for timing the kernels alone).
    pub fn buffers(&mut self) -> (&mut [u8], &mut [u16]) {
        let map = unsafe { core::slice::from_raw_parts_mut(self.map.as_mut_ptr().cast::<u8>(), self.map.len() * 16) };
        (map, &mut self.mask)
    }

    /// Zero what the kernels do not write: rows -1 and h (and the pad bytes around them).
    fn prepare_map(&mut self, layout: &MapLayout) {
        let (top, bottom) = (layout.start(0), layout.start(layout.h as isize) - 16);
        let end = layout.bytes();
        let map = self.map_bytes();
        assert!(end <= map.len(), "rectangle larger than the edge detector's buffers");
        map[..top].fill(0);
        map[bottom..end].fill(0);
    }

    /// Detect the segments of rectangle `g` (index `rect` in the set) from its encoded output
    /// `out` (16-byte aligned), into `found` (best first), chaining at most `max_edgels` edgels.
    /// Returns the counts.
    pub fn detect(
        &mut self,
        g: &RectGeom,
        rect: u8,
        out: &[u16],
        tables: &Tables,
        p: &EdgeParams,
        max_edgels: u32,
        found: &mut [Edge; MAX_PER_RECT],
    ) -> RectStats {
        let (w, h, bin) = (g.w as usize, g.h as usize, g.bin as usize);
        assert!(w <= MAX_W && w * h <= MAX_PIXELS && h < 254, "rectangle too large for the chain sums");
        let t = p.threshold[(bin - 1).min(1)];
        let layout = MapLayout::new(w, h);
        let use_pie = self.use_pie;
        let t0 = cycles();
        if PROFILE_PHASES {
            PROFILE_INSTRET.store(instret(), core::sync::atomic::Ordering::Relaxed);
        }
        self.masks(g, out, t, use_pie);
        let t0 = profile(0, t0);
        let mut stats = RectStats::default();

        // ---- Step 3: chains ----
        // Locals, not `self.` fields, fixed-size tables and unchecked indexing: this loop runs
        // per edgel. Indices are in range by construction: columns i < w (labels at i .. i + 4 of
        // w + 4), labels < n_chains <= MAX_CHAINS.
        // Labels are tagged with their row: (base + j + 2) << 8 | chain (chains < 256; tags 0 and
        // 255 never match), so a label row never needs clearing: an entry is a neighbour only if
        // its tag is the row's.
        // The link angle in 1/256 turns (libm: computed once per `link_cos`, not per rectangle).
        if self.link.0 != p.link_cos.to_bits() {
            self.link = (p.link_cos.to_bits(), turns(libm::sqrtf(1.0 - p.link_cos * p.link_cos), p.link_cos));
        }
        let link = self.link.1;
        let n16 = layout.n16;
        let Self { chains, parent, prev, cur, mask, tag_base, .. } = self;
        let mask = mask[..n16 * h].as_ptr();
        // Tags run on from rectangle to rectangle (labels of earlier ones never match); the label
        // rows are cleared only when the tags would pass 254.
        if *tag_base as usize + h + 2 > 254 {
            prev.fill(0);
            cur.fill(0);
            *tag_base = 0;
        }
        let base = *tag_base;
        *tag_base = base + h as u16 + 1;
        let (pp, cp) = (prev.as_mut_ptr(), cur.as_mut_ptr());
        let outp = out[..w * h].as_ptr();
        let mut n_chains = 0usize;
        let deriv = &tables.deriv_signed;
        let edgel_dir = tables.edgel_dir.as_ptr();
        let mut left = max_edgels;
        let chains = chains.as_mut_ptr();
        let parent = parent.as_mut_ptr();
        // The mask words in order, skipping zeros (most of them: empty rows cost nothing else).
        // Row j's labels go to `prev` (j even) or `cur` (j odd), its neighbours above are in the
        // other one: rows skipped leave only labels with older tags behind.
        let total = n16 * h;
        let (mut idx, mut j, mut row_start) = (0usize, 0usize, 0usize);
        'rows: loop {
            while idx < total && unsafe { *mask.add(idx) } == 0 {
                idx += 1;
            }
            if idx == total {
                break;
            }
            while idx >= row_start + n16 {
                row_start += n16;
                j += 1;
            }
            let kk = idx - row_start;
            let word = unsafe { *mask.add(idx) };
            idx += 1;
            let (pp, cp) = if j & 1 == 0 { (cp, pp) } else { (pp, cp) };
            let (tp, tc) = ((base + j as u16 + 1) << 8, (base + j as u16 + 2) << 8);
            let row = unsafe { outp.add(j * w) };
            {
                let mut bits = unpermute(word) as u32;
                while bits != 0 {
                    let i = 16 * kk + ctz(bits) as usize;
                    bits &= bits - 1;
                    if left == 0 {
                        stats.truncated = true;
                        break 'rows;
                    }
                    left -= 1;
                    let px = unsafe { *row.add(i) };
                    let (kx, ky) = (((px & 0xFF) >> 2) as usize, (px >> 10) as usize);
                    let (gx, gy) = unsafe { (*deriv.get_unchecked(kx), *deriv.get_unchecked(ky)) };
                    let (ax, ay) = (gx.unsigned_abs(), gy.unsigned_abs());
                    let mag = ax.max(ay) + (3 * ax.min(ay) >> 3);
                    let d = unsafe { *edgel_dir.add(kx | ky << 6) };

                    // Neighbours already labelled, 1-px gaps bridged (the NMS axis flips along
                    // diagonal edges, which shifts edgels by 2 columns), nearest first: left,
                    // up, up-left, up-right, left 2, up-left 2, up-right 2.
                    // Unrolled: most labels are NONE (one load, compare and branch each).
                    let mut joined = NONE;
                    let mut last = NONE;
                    // `last`: the chain label seen last (the same chain is often several
                    // neighbours, also across the two rows).
                    macro_rules! visit {
                        ($c:expr, $tag:expr) => {
                            let c = $c;
                            if c & 0xFF00 == $tag && c & 0xFF != last {
                                last = c & 0xFF;
                                let r = find(parent, last);
                                if r != joined {
                                    joined = join(chains, parent, r, joined, d, link, tables);
                                }
                            }
                        };
                    }
                    unsafe {
                        visit!(*cp.add(i + 1), tc);
                        visit!(*pp.add(i + 2), tp);
                        visit!(*pp.add(i + 1), tp);
                        visit!(*pp.add(i + 3), tp);
                        visit!(*cp.add(i), tc);
                        visit!(*pp.add(i), tp);
                        visit!(*pp.add(i + 4), tp);
                    }
                    let _ = last;
                    let (x, y) = (i as u16, j as u16);
                    let (xu, yu) = (i as u32, j as u32);
                    let fresh = joined == NONE;
                    if fresh {
                        if n_chains >= MAX_CHAINS {
                            stats.dropped += 1;
                            continue;
                        }
                        joined = n_chains as u16;
                        // From the edgel's own values: a literal with zero fields became a memset
                        // (from ROM, slow).
                        let chain = Chain {
                            n: 1,
                            sx: xu,
                            sy: yu,
                            sxx: xu * xu,
                            syy: yu * yu,
                            sxy: xu * yu,
                            gx,
                            gy,
                            mag,
                            x0: x,
                            x1: x,
                            y0: y,
                            y1: y,
                            dir: d,
                        };
                        unsafe {
                            chains.add(n_chains).write(chain);
                            *parent.add(n_chains) = joined;
                        }
                        n_chains += 1;
                    }
                    unsafe { *cp.add(i + 2) = tc | joined };
                    if !fresh {
                        let c = unsafe { &mut *chains.add(joined as usize) };
                        c.n += 1;
                        c.sx += xu;
                        c.sy += yu;
                        c.sxx += xu * xu;
                        c.syy += yu * yu;
                        c.sxy += xu * yu;
                        c.gx += gx;
                        c.gy += gy;
                        c.mag += mag;
                        if c.n & 15 == 0 || c.n & (c.n - 1) == 0 {
                            c.dir = tables.dir(c.gx, c.gy);
                        }
                        // Rows come in order: y0 is set at creation (merges take the minimum).
                        c.x0 = c.x0.min(x);
                        c.x1 = c.x1.max(x);
                        c.y1 = y;
                    }
                }
            }
        }
        self.n_chains = n_chains;
        stats.edgels = (max_edgels - left).min(u16::MAX as u32) as u16;
        stats.chains = n_chains as u16;
        let t0 = profile(1, t0);

        // ---- Step 4: segments ----
        self.best.clear();
        let b = bin as f32;
        let half = (b - 1.0) / 2.0;
        let k = (p.side_px / b).max(1.0);
        let gray_at = |x: f32, y: f32| -> Option<u8> {
            let (i, j) = (round(x), round(y));
            if i < 0.0 || j < 0.0 || i >= w as f32 || j >= h as f32 {
                return None;
            }
            let q = out[j as usize * w + i as usize];
            Some(tables.gray_dn[((((q & 3) << 2) | ((q >> 8) & 3)) & 15) as usize])
        };
        for ci in 0..self.n_chains {
            if self.parent[ci] as usize != ci {
                continue;
            }
            let c = self.chains[ci];
            if c.n < p.min_edgels as u32 {
                continue;
            }
            stats.fitted += 1;
            stats.fitted_edgels += c.n.min(u16::MAX as u32) as u16;
            let n = c.n as f32;
            let (mx, my) = (c.sx as f32 / n, c.sy as f32 / n);
            let cxx = c.sxx as f32 / n - mx * mx;
            let cyy = c.syy as f32 / n - my * my;
            let cxy = c.sxy as f32 / n - mx * my;
            let (gxf, gyf) = (c.gx as f32, c.gy as f32);
            let gl = sqrt(gxf * gxf + gyf * gyf);
            if gl == 0.0 {
                continue;
            }
            let (nx, ny) = (gxf / gl, gyf / gl);
            let var_n = nx * nx * cxx + 2.0 * nx * ny * cxy + ny * ny * cyy;
            let rms = b * sqrt(var_n.max(0.0));
            let coherence = gl / c.mag as f32;
            // Tangent: the bright side (along the normal) on the right, with y downwards. The
            // ends: where the line crosses the chain's extreme columns (a mostly horizontal line)
            // or rows (a mostly vertical one).
            let (tx, ty) = (ny, -nx);
            let (sa, sb) = if tx.abs() >= ty.abs() {
                ((c.x0 as f32 - mx) / tx, (c.x1 as f32 - mx) / tx)
            } else {
                ((c.y0 as f32 - my) / ty, (c.y1 as f32 - my) / ty)
            };
            let (s0, s1) = (sa.min(sb), sa.max(sb));
            let length = b * (s1 - s0 + 1.0);
            let touch = (c.y0 == 0) as u8 * TOUCH_TOP
                | (c.y1 as usize + 1 == h) as u8 * TOUCH_BOTTOM
                | (c.x0 == 0) as u8 * TOUCH_LEFT
                | (c.x1 as usize + 1 == w) as u8 * TOUCH_RIGHT;
            let spans = touch & (TOUCH_TOP | TOUCH_BOTTOM) == TOUCH_TOP | TOUCH_BOTTOM;
            let long = length >= p.min_length;
            let spanning = spans && length >= p.span_fraction * b * h as f32;
            if rms > p.max_rms * b || coherence < p.min_coherence || !(long || spanning) {
                #[cfg(not(target_arch = "riscv32"))]
                if DEBUG.load(core::sync::atomic::Ordering::Relaxed) {
                    std::eprintln!(
                        "rect {rect} chain n {} x {}..{} y {}..{}: len {length:.1} rms {rms:.2} coh {coherence:.3} touch {touch:x} -> rejected",
                        c.n, c.x0, c.x1, c.y0, c.y1
                    );
                }
                continue;
            }
            stats.kept += 1;
            // Gray on both sides: 5 points along the segment, `k` px off it along the normal.
            let (mut dark, mut bright, mut n_dark, mut n_bright) = (0u32, 0u32, 0u32, 0u32);
            for f in [0.1f32, 0.3, 0.5, 0.7, 0.9] {
                let s = s0 + f * (s1 - s0);
                let (px, py) = (mx + s * tx, my + s * ty);
                if let Some(v) = gray_at(px + k * nx, py + k * ny) {
                    bright += v as u32;
                    n_bright += 1;
                }
                if let Some(v) = gray_at(px - k * nx, py - k * ny) {
                    dark += v as u32;
                    n_dark += 1;
                }
            }
            let contrast = c.mag as f32 / n / DN_GAIN;
            let dark = if n_dark > 0 { (dark / n_dark) as u8 } else { 0 };
            let bright = if n_bright > 0 { (bright / n_bright) as u8 } else { 0 };
            let is_dark = n_dark > 0 && dark <= p.dark_dn;
            let score = length * contrast * if is_dark { p.dark_bonus } else { 1.0 };
            // Output px -> window px (x `SUBPX`).
            let win = |a: f32, o: u16| -> i16 { round((o as f32 + b * a + half) * SUBPX) as i16 };
            let e = Edge {
                x0: win(mx + s0 * tx, g.x),
                y0: win(my + s0 * ty, g.y),
                x1: win(mx + s1 * tx, g.x),
                y1: win(my + s1 * ty, g.y),
                nx: round(nx * UNIT) as i16,
                ny: round(ny * UNIT) as i16,
                edgels: c.n.min(u16::MAX as u32) as u16,
                dark,
                bright,
                contrast: round(contrast).min(255.0) as u8,
                rms: round(rms * SUBPX).min(255.0) as u8,
                rect,
                flags: touch | if is_dark { DARK } else { 0 } | if spanning && !long { SPAN } else { 0 },
            };
            // Insert into the best list (sorted by score, best first).
            let pos = self.best.iter().position(|(s, _)| score > *s).unwrap_or(self.best.len());
            if pos < MAX_PER_RECT {
                self.best.insert(pos, (score, e));
                self.best.truncate(MAX_PER_RECT);
            }
        }
        for (slot, (_, e)) in found.iter_mut().zip(self.best.iter()) {
            *slot = *e;
        }
        stats.found = self.best.len() as u8;
        profile(2, t0);
        stats
    }
}

#[cfg(target_arch = "riscv32")]
fn compute_masks(out: &[u16], layout: &MapLayout, t: u8, map: &mut [u8], mask: &mut [u16], pie: bool) {
    if pie {
        pie_masks(out, layout, t, map, mask)
    } else {
        reference_masks(out, layout, t, map, mask)
    }
}

#[cfg(not(target_arch = "riscv32"))]
fn compute_masks(out: &[u16], layout: &MapLayout, t: u8, map: &mut [u8], mask: &mut [u16], _pie: bool) {
    reference_masks(out, layout, t, map, mask)
}

/// An edgel (direction `d`) meets a neighbour of chain `r` (a root, not `joined`): returns the
/// chain it joins so far (`joined`, NONE if none yet), merging `r` into it if both are compatible.
#[inline(never)]
unsafe fn join(chains: *mut Chain, parent: *mut u16, r: u16, joined: u16, d: u8, link: u8, tables: &Tables) -> u16 {
    unsafe {
        let cd = (*chains.add(r as usize)).dir;
        if dir_diff(d, cd) > link {
            return joined;
        }
        if joined == NONE {
            return r;
        }
        let a = &mut *chains.add(joined as usize);
        if dir_diff(a.dir, cd) <= link {
            let o = *chains.add(r as usize);
            a.merge(&o);
            a.dir = tables.dir(a.gx, a.gy);
            *parent.add(r as usize) = joined;
        }
        joined
    }
}

/// Root of chain `c` (path halving). `parent` holds at least `c + 1` labels, all smaller than its
/// length.
#[inline(always)]
unsafe fn find(parent: *mut u16, mut c: u16) -> u16 {
    unsafe {
        loop {
            let pc = *parent.add(c as usize);
            if pc == c {
                return c;
            }
            let gp = *parent.add(pc as usize);
            *parent.add(c as usize) = gp;
            c = gp;
        }
    }
}
