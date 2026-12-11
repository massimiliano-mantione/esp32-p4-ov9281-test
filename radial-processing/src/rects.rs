//! Rectangle encoder: the processed output of a frame is a set of rectangles, each its own
//! contiguous image (stride = its width) of "dx, dy, gray" pixels, encoded while the frame is
//! being received.
//!
//! # Pixel format (one `u16` per output pixel)
//! ```text
//!   low byte  (first in memory): dx in the 6 most significant bits, gray >> 2 in the other 2
//!   high byte:                   dy in the 6 most significant bits, gray & 3 in the other 2
//! ```
//! so that `(byte as i8) >> 2` is the signed derivative (-31..31, companded, see `Companding`),
//! and `(byte as i8)` alone is 4x that plus less than one step: usable as is in most arithmetic.
//! The gray level is quantized to 16 levels by an adaptive stretch (`GrayStretch`) after a flat
//! gain (`set_gain`). See `decode`.
//!
//! # Rectangles
//! A `Rect` has a position in window pixels (x, y), an output size (w, h) and a bin factor (1 or
//! 2): it covers window pixels x .. x + bin * w, y .. y + bin * h. Constraints (checked):
//! - x a multiple of 8 * bin, w of 8 (SIMD blocks), y of bin;
//! - the 5x5 filters' reach, plus the 8 lanes the kernels read on each side, inside the window:
//!   x / bin >= 8, x / bin + w + 8 <= width / bin, y / bin >= 2, y / bin + h + 2 <= height / bin.
//! Rectangles may overlap (the overlap is encoded once per rectangle). Their positions can change
//! (`set_position`) and take effect at the next frame start; sizes and bins are fixed.
//!
//! # Arithmetic (exactly what the PIE kernels in `asm/ring_pie.S` compute)
//! - "layer" of bin b: the window binned b x b (b = 2: g = 2x2 sum / 2, 0..510; b = 1: g = 2 *
//!   pixel: the same range);
//! - 5x5 smoothed derivatives (the 3x3 smoothing [1 2 1]^2 combined with the 3x3 Sobel), separable:
//!   dx = [1 4 6 4 1]^T x [-1 -2 0 2 1] g,   dy = [-1 -2 0 2 1]^T x [1 4 6 4 1] g   (|d| <= 24480)
//!   with x to the right and y downwards (dy > 0: brighter below);
//! - gray: s = [1 2 1]^T x [1 2 1] g (0..8160), level = (s - OFF) * SC >> 12, where OFF and SC
//!   map the stretch range [lo, hi] of x = s * gain to the 16 levels (the flat gain folded in).
//!
//! # Data flow (internal RAM; per layer)
//! Each layer row v, as soon as its window rows are pushed: `ring_bin_row` (binning) and
//! `ring_hpass_row` (the horizontal filters, into a rolling buffer of 5 rows over the layer's
//! whole width), both only over the union of the columns of the rectangles within 2 rows. Then
//! row v - 2 of every rectangle containing it: `ring_encode_span` (vertical filters, companding,
//! gray, packing) into the rectangle's output. A rectangle is complete once its last row is
//! encoded (`completed`), while the rest of the frame is still arriving.
//!
//! # Output buffers
//! Each rectangle has two output buffers: the frame being encoded writes one, the last complete
//! frame stays readable in the other (`last`). The buffers swap at each complete frame
//! (`finish_frame`); an incomplete frame is overwritten by the next one.

// Accessors not used yet are the interface for the next processing stages.
#![allow(dead_code)]

use alloc::{boxed::Box, format, string::String, vec, vec::Vec};
use core::alloc::Layout;
use core::ptr::NonNull;

#[allow(unused_imports)]
use crate::fmath::F32Ext;
use crate::ring::RingGeometry;

/// Output pixels per SIMD vector.
pub const BLOCK: usize = 8;
/// Rows in the rolling H buffer (the 5 rows of the vertical filters).
const H_SLOTS: usize = 5;
/// i16 of one 8-lane block of the H buffer: 2 copies of 5 slots of (hd, hs, hg) vectors (480 B).
const H_BLOCK: usize = 2 * H_SLOTS * 3 * BLOCK;
/// i16 of one slot (48 B).
const H_SLOT: usize = 3 * BLOCK;
/// Lanes of padding before lane 0 in the binned-row buffer.
const G_PAD: usize = 16;

unsafe extern "C" {
    fn ring_bin_row(raw: *const u8, stride: u32, g: *mut i16, n16: u32, bin: u32, k2048: *const i16);
    fn ring_hpass_row(g: *const i16, h: *mut i16, n8: u32);
    fn ring_encode_span(h: *const i16, out: *mut u16, params: *const i16, n8: u32);
}

// ---------------------------------------------------------------------------------------------
// Encoding parameters.
// ---------------------------------------------------------------------------------------------

/// Companding of the derivatives into 6 bits: a fine linear segment up to `knee`, then a coarse
/// one, saturated at 31: q = min(31, min(|d|, knee) * fine / 4096 + max(|d| - knee, 0) * coarse / 4096)
/// with the sign of d. Both products must stay below 2^23.
#[derive(Clone, Copy, Debug)]
pub struct Companding {
    pub knee: i16,
    pub fine: i16,
    pub coarse: i16,
}

impl Default for Companding {
    /// Steps of 64 up to 1024 (16 levels), then of ~1365: 31 is reached at 21504. A clean
    /// white/black step gives |d| ~ 48 x the difference of the levels (~ 14000 for 150 levels),
    /// a faint edge of 10 levels ~ 960. Measured temporal noise of the filters (step 7, 2.6 DN of
    /// pixel noise): ~120 at bin 1 (q ~ 2 per sigma), ~55 at bin 2 (q ~ 1).
    fn default() -> Self {
        Self { knee: 1024, fine: 64, coarse: 3 }
    }
}

impl Companding {
    pub fn encode(&self, d: i32) -> i32 {
        let a = d.abs();
        let lo = a.min(self.knee as i32);
        let q = ((lo * self.fine as i32) >> 12) + (((a - lo) * self.coarse as i32) >> 12);
        q.min(31) * d.signum()
    }

    /// A derivative that encodes to `q` (the middle of its interval).
    pub fn decode(&self, q: i32) -> i32 {
        let a = q.abs();
        let q_knee = (self.knee as i32 * self.fine as i32) >> 12;
        let v = if a <= q_knee {
            ((2 * a + 1) * 4096) / (2 * self.fine as i32)
        } else {
            self.knee as i32 + ((2 * (a - q_knee) + 1) * 4096) / (2 * self.coarse as i32)
        };
        v * q.signum()
    }
}

/// Adaptive stretch of the gray levels: after each frame, the `lo_fraction` and `hi_fraction`
/// percentiles of the levels (in x = s * gain / 64 units, 0..8160 for gain 1) are estimated from
/// the histogram of the output, and the range [lo, hi] mapped to the 16 levels moves towards them,
/// widened by `margin` of their distance on each side (so that they fall inside levels 0..15, where
/// they can be measured). Saturated percentiles (in level 0 or 15) widen the range by `expand`.
#[derive(Clone, Copy, Debug)]
pub struct GrayStretch {
    pub lo: f32,
    pub hi: f32,
    pub lo_fraction: f32,
    pub hi_fraction: f32,
    /// Fraction of the distance to the target covered after each frame.
    pub rate: f32,
    pub margin: f32,
    pub expand: f32,
}

impl Default for GrayStretch {
    fn default() -> Self {
        Self { lo: 0.0, hi: 8160.0, lo_fraction: 0.02, hi_fraction: 0.98, rate: 0.2, margin: 0.05, expand: 0.25 }
    }
}

/// Smallest range: SC is at most 256 (16 levels * 4096 / 256), which keeps the products in range.
const MIN_RANGE: f32 = 256.0;

impl GrayStretch {
    /// Offset and scale of the levels on x (the gained s).
    fn off_sc(&self) -> (i16, i16) {
        let off = self.lo.round().clamp(0.0, 32000.0) as i16;
        let sc = (16.0 * 4096.0 / (self.hi - self.lo).max(MIN_RANGE)).round().clamp(1.0, 256.0);
        (off, sc as i16)
    }

    /// The same on s for a flat gain (64 = 1.0): x - lo = (s - lo / gain) * gain. SC stays at most
    /// 256, which keeps (s - OFF) * SC below 2^23.
    fn off_sc_on_s(&self, gain: u8) -> (i16, i16) {
        let (off, sc) = self.off_sc();
        let g = gain.max(1) as f32 / 64.0;
        ((off as f32 / g).round().clamp(0.0, 32000.0) as i16, (sc as f32 * g).round().clamp(1.0, 256.0) as i16)
    }

    fn update(&mut self, histogram: &[u32; 16]) {
        let n: u32 = histogram.iter().sum();
        if n == 0 {
            return;
        }
        let (off, sc) = self.off_sc();
        let width = 4096.0 / sc as f32;
        let range = 16.0 * width;
        let percentile = |fraction: f32| -> f32 {
            let target = fraction * n as f32;
            let mut below = 0.0;
            for (level, &count) in histogram.iter().enumerate() {
                let count = count as f32;
                if below + count >= target && count > 0.0 {
                    let within = (target - below) / count;
                    return off as f32 + (level as f32 + within) * width;
                }
                below += count;
            }
            off as f32 + range
        };
        let (p_lo, p_hi) = (percentile(self.lo_fraction), percentile(self.hi_fraction));
        let mut lo = p_lo - self.margin * (p_hi - p_lo);
        let mut hi = p_hi + self.margin * (p_hi - p_lo);
        if histogram[0] as f32 >= self.lo_fraction * n as f32 {
            lo = off as f32 - self.expand * range; // the percentile is below the range
        }
        if (n - histogram[15]) as f32 <= self.hi_fraction * n as f32 {
            hi = off as f32 + range * (1.0 + self.expand); // ... above it
        }
        self.lo += self.rate * (lo - self.lo);
        self.hi += self.rate * (hi - self.hi);
        self.lo = self.lo.clamp(0.0, 32000.0);
        if self.hi - self.lo < MIN_RANGE {
            self.hi = self.lo + MIN_RANGE;
        }
    }
}

/// Kernel parameters, in the order `ring_encode_span` reads them (plus 2048 for `ring_bin_row`).
#[repr(C, align(16))]
#[derive(Clone, Copy)]
struct KernelParams([i16; 16]);

impl KernelParams {
    /// `off`, `sc`: on s (the gain already folded in).
    fn new(c: &Companding, off: i16, sc: i16) -> Self {
        let mut p = [0; 16];
        p[..10].copy_from_slice(&[c.knee, c.fine, c.coarse, c.knee, c.fine, c.coarse, off, sc, 1024, 2048]);
        Self(p)
    }
}

/// A zeroed, 16-byte aligned buffer in internal RAM (the heap is all internal RAM).
pub struct InternalBuf<T: Copy> {
    ptr: NonNull<T>,
    len: usize,
}

unsafe impl<T: Copy + Send> Send for InternalBuf<T> {}

impl<T: Copy> InternalBuf<T> {
    pub fn zeroed(len: usize) -> Option<Self> {
        let p = unsafe { alloc::alloc::alloc_zeroed(Self::layout(len)) };
        NonNull::new(p as *mut T).map(|ptr| Self { ptr, len })
    }

    fn layout(len: usize) -> Layout {
        let size = len.max(1) * core::mem::size_of::<T>();
        Layout::from_size_align(size, 16.max(core::mem::align_of::<T>())).unwrap()
    }
}

impl<T: Copy> core::ops::Deref for InternalBuf<T> {
    type Target = [T];
    fn deref(&self) -> &[T] {
        unsafe { core::slice::from_raw_parts(self.ptr.as_ptr(), self.len) }
    }
}

impl<T: Copy> core::ops::DerefMut for InternalBuf<T> {
    fn deref_mut(&mut self) -> &mut [T] {
        unsafe { core::slice::from_raw_parts_mut(self.ptr.as_ptr(), self.len) }
    }
}

impl<T: Copy> Drop for InternalBuf<T> {
    fn drop(&mut self) {
        unsafe { alloc::alloc::dealloc(self.ptr.as_ptr().cast(), Self::layout(self.len)) };
    }
}

/// Decoded output pixel: companded derivatives (-31..31) and gray level (0..15).
pub fn decode(p: u16) -> (i8, i8, u8) {
    let (lo, hi) = (p as u8, (p >> 8) as u8);
    ((lo as i8) >> 2, (hi as i8) >> 2, ((lo & 3) << 2) | (hi & 3))
}

/// Gray level (0..15) of an output pixel.
pub fn gray(p: u16) -> u8 {
    (((p & 3) << 2) | ((p >> 8) & 3)) as u8
}

// ---------------------------------------------------------------------------------------------
// Rectangles.
// ---------------------------------------------------------------------------------------------

/// An output rectangle: window pixels x .. x + bin * w, y .. y + bin * h, encoded into w x h
/// pixels (see the module documentation for the constraints).
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct Rect {
    pub x: u16,
    pub y: u16,
    pub w: u16,
    pub h: u16,
    pub bin: u8,
}

impl Rect {
    pub const fn new(x: u16, y: u16, w: u16, h: u16, bin: u8) -> Self {
        Self { x, y, w, h, bin }
    }

    pub fn pixels(&self) -> usize {
        self.w as usize * self.h as usize
    }

    /// End (exclusive) of the window columns and rows covered.
    pub fn x_end(&self) -> usize {
        self.x as usize + self.bin as usize * self.w as usize
    }

    pub fn y_end(&self) -> usize {
        self.y as usize + self.bin as usize * self.h as usize
    }

    /// Position in its layer (window binned by `bin`).
    fn layer_xy(&self) -> (usize, usize) {
        (self.x as usize / self.bin as usize, self.y as usize / self.bin as usize)
    }

    /// Index in the output of the pixel covering window pixel (x, y), if any.
    pub fn index_of(&self, x: usize, y: usize) -> Option<usize> {
        if x < self.x as usize || x >= self.x_end() || y < self.y as usize || y >= self.y_end() {
            return None;
        }
        let b = self.bin as usize;
        Some((y - self.y as usize) / b * self.w as usize + (x - self.x as usize) / b)
    }

    /// Window coordinates of the centre of output pixel (i, j).
    pub fn centre(&self, i: usize, j: usize) -> (f32, f32) {
        let b = self.bin as f32;
        let half = (b - 1.0) / 2.0;
        (self.x as f32 + b * i as f32 + half, self.y as f32 + b * j as f32 + half)
    }

    /// The constraints for a `width` x `height` window.
    pub fn check(&self, width: usize, height: usize) -> Result<(), String> {
        let b = self.bin as usize;
        let (x, y, w, h) = (self.x as usize, self.y as usize, self.w as usize, self.h as usize);
        if !(b == 1 || b == 2) {
            return Err(format!("{self:?}: bin must be 1 or 2"));
        }
        if w == 0 || h == 0 || w % BLOCK != 0 || x % (BLOCK * b) != 0 || y % b != 0 {
            return Err(format!("{self:?}: x must be a multiple of {}, w of {BLOCK}, y of {b}", BLOCK * b));
        }
        let (xl, yl) = (x / b, y / b);
        if xl < 8 || xl + w + 8 > width / b || yl < 2 || yl + h + 2 > height / b {
            return Err(format!("{self:?}: outside the {width}x{height} window minus the filter margins"));
        }
        Ok(())
    }
}

/// Columns `u0 .. u0 + len` of a layer row.
#[derive(Clone, Copy, Debug, Default)]
struct Span {
    u0: u16,
    len: u16,
}

/// The work for one layer row: spans `start ..` of the layer's span list (`n_bin` to bin, then
/// `n_hpass` to filter horizontally), and the rectangles whose row v - 2 to encode next: entries
/// `enc_start .. enc_start + n_enc` of the layer's encode list.
#[derive(Clone, Copy, Default)]
struct RowWork {
    start: u32,
    enc_start: u32,
    n_bin: u8,
    n_hpass: u8,
    n_enc: u8,
}

/// The window binned by `bin`, its rolling filter buffers and its per-row work.
struct Layer {
    bin: usize,
    /// Layer pixels.
    width: usize,
    height: usize,
    rows: Vec<RowWork>,
    spans: Vec<Span>,
    /// Rectangle indices, per row (`RowWork::enc_start`).
    encode: Vec<u8>,
    /// One binned row, lanes -G_PAD .. width + G_PAD.
    g: InternalBuf<i16>,
    /// The rolling buffer of horizontally filtered rows (see `ring_hpass_row`).
    h: InternalBuf<i16>,
    /// Next layer row to produce in this frame.
    next_v: usize,
    /// Scratch space of `plan` (kept: no allocations once their capacity is reached).
    mine: Vec<LayerRect>,
    cuts: Vec<usize>,
    intervals: Vec<(usize, usize)>,
}

/// A rectangle in its layer's coordinates.
#[derive(Clone, Copy)]
struct LayerRect {
    xl: usize,
    yl: usize,
    w: usize,
    h: usize,
    index: u8,
}

impl Layer {
    fn new(bin: usize, width: usize, height: usize) -> Option<Self> {
        let (width, height) = (width / bin, height / bin);
        Some(Self {
            bin,
            width,
            height,
            rows: vec![RowWork::default(); height],
            spans: Vec::new(),
            encode: Vec::new(),
            g: InternalBuf::zeroed(width + 2 * G_PAD)?,
            h: InternalBuf::zeroed(width / BLOCK * H_BLOCK)?,
            next_v: 0,
            mine: Vec::new(),
            cuts: Vec::new(),
            intervals: Vec::new(),
        })
    }

    /// The per-row work for the rectangles of this layer's bin among `rects`.
    fn plan(&mut self, rects: &[Rect]) {
        self.spans.clear();
        self.encode.clear();
        // This layer's rectangles in layer coordinates (bin 1 or 2: shifts, no divisions).
        let shift = self.bin.trailing_zeros();
        self.mine.clear();
        for (i, r) in rects.iter().enumerate() {
            if r.bin as usize == self.bin {
                let (xl, yl) = ((r.x as usize) >> shift, (r.y as usize) >> shift);
                self.mine.push(LayerRect { xl, yl, w: r.w as usize, h: r.h as usize, index: i as u8 });
            }
        }
        // The work only changes where a rectangle's reach starts or ends (filtering rows yl - 2 ..
        // yl + h + 2, encoding when rows yl + 2 .. yl + h + 2 are filtered): plan one row per
        // segment between those cuts, and share its work with the segment's other rows.
        self.cuts.clear();
        self.cuts.extend_from_slice(&[0, self.height]);
        for r in &self.mine {
            self.cuts.extend_from_slice(&[r.yl - 2, r.yl + 2, r.yl + r.h + 2]);
        }
        self.cuts.sort_unstable();
        self.cuts.dedup();
        for k in 0..self.cuts.len() - 1 {
            let (v, v_end) = (self.cuts[k], self.cuts[k + 1].min(self.height));
            if v >= v_end {
                continue;
            }
            self.intervals.clear();
            let enc_start = self.encode.len();
            for r in &self.mine {
                if v + 2 >= r.yl && v < r.yl + r.h + 2 {
                    self.intervals.push((r.xl, r.xl + r.w));
                }
                // Filtering row v completes the 5 rows that row v - 2 needs.
                if v >= r.yl + 2 && v < r.yl + r.h + 2 {
                    self.encode.push(r.index);
                }
            }
            merge(&mut self.intervals, BLOCK); // a gap of one block costs less than another call
            let start = self.spans.len();
            let mut last_bin: Option<(usize, usize)> = None;
            let mut n_bin = 0;
            for &(a, b) in &self.intervals {
                // Binned lanes the horizontal filter reads: a - 8 .. b + 8, in 16-lane groups.
                let (ba, bb) = ((a - 8) & !15, (b + 8 + 15) & !15);
                match &mut last_bin {
                    Some(l) if ba <= l.1 => l.1 = l.1.max(bb),
                    _ => {
                        if let Some((la, lb)) = last_bin {
                            self.spans.push(Span { u0: la as u16, len: (lb - la) as u16 });
                            n_bin += 1;
                        }
                        last_bin = Some((ba, bb));
                    }
                }
            }
            if let Some((la, lb)) = last_bin {
                self.spans.push(Span { u0: la as u16, len: (lb - la) as u16 });
                n_bin += 1;
            }
            for &(a, b) in &self.intervals {
                self.spans.push(Span { u0: a as u16, len: (b - a) as u16 });
            }
            let work = RowWork {
                start: start as u32,
                enc_start: enc_start as u32,
                n_bin,
                n_hpass: self.intervals.len() as u8,
                n_enc: (self.encode.len() - enc_start) as u8,
            };
            self.rows[v..v_end].fill(work);
        }
    }

    /// Bin and filter horizontally layer row `v`, whose first window row starts at `raw`.
    fn filter_row(&mut self, raw: *const u8, stride: usize, v: usize, k2048: *const i16) {
        let w = self.rows[v];
        let spans = &self.spans[w.start as usize..];
        let g = self.g.as_mut_ptr();
        for s in &spans[..w.n_bin as usize] {
            let u = s.u0 as usize;
            unsafe {
                ring_bin_row(raw.add(self.bin * u), stride as u32, g.add(u + G_PAD), s.len as u32 / 16, self.bin as u32, k2048)
            };
        }
        for s in &spans[w.n_bin as usize..(w.n_bin + w.n_hpass) as usize] {
            let u = s.u0 as usize;
            unsafe {
                let h = self.h.as_mut_ptr().add(u / BLOCK * H_BLOCK + v % H_SLOTS * H_SLOT);
                ring_hpass_row(g.add(u + G_PAD - BLOCK), h, s.len as u32 / BLOCK as u32);
            }
        }
    }

    /// Encode row v - 2 of the rectangles containing it (filtered row `v` just completed it).
    /// Returns the rectangles completed.
    fn encode_rows(&self, v: usize, rects: &[Rect], out: &mut [[InternalBuf<u16>; 2]], cur: usize, params: *const i16, done: &mut [u32]) {
        let w = self.rows[v];
        if w.n_enc == 0 {
            return;
        }
        let slot = (v - 4) % H_SLOTS; // rows v - 4 ..= v (the encode list is empty below v = 4)
        for &i in &self.encode[w.enc_start as usize..(w.enc_start + w.n_enc as u32) as usize] {
            let i = i as usize;
            let r = &rects[i];
            let (xl, yl) = r.layer_xy();
            let (rw, row) = (r.w as usize, v - 2 - yl);
            unsafe {
                let h = self.h.as_ptr().add(xl / BLOCK * H_BLOCK + slot * H_SLOT);
                ring_encode_span(h, out[i][cur].as_mut_ptr().add(row * rw), params, (rw / BLOCK) as u32);
            }
            if row + 1 == r.h as usize {
                done[i / 32] |= 1 << (i % 32);
            }
        }
    }

    fn memory(&self) -> usize {
        self.g.len() * 2 + self.h.len() * 2 + self.rows.len() * core::mem::size_of::<RowWork>()
            + self.spans.capacity() * core::mem::size_of::<Span>() + self.encode.capacity()
    }
}

/// Sort intervals and merge those overlapping or less than `gap` apart.
fn merge(intervals: &mut Vec<(usize, usize)>, gap: usize) {
    intervals.sort_unstable();
    let mut n = 0;
    for k in 0..intervals.len() {
        let (a, b) = intervals[k];
        if n > 0 && a <= intervals[n - 1].1 + gap {
            intervals[n - 1].1 = intervals[n - 1].1.max(b);
        } else {
            intervals[n] = (a, b);
            n += 1;
        }
    }
    intervals.truncate(n);
}

/// Most rectangles in a set (indices are stored in a byte).
pub const MAX_RECTS: usize = 255;

pub struct RectEncoder {
    /// Window size (bytes per row = width).
    width: usize,
    height: usize,
    pub companding: Companding,
    pub stretch: GrayStretch,
    params: Box<KernelParams>,
    /// Flat gain (64 = 1.0).
    gain: u8,
    /// The layout of the frame being encoded.
    rects: Vec<Rect>,
    /// Position changes for the next frame.
    pending: Vec<Option<(u16, u16)>>,
    replan: bool,
    /// The layout of the frame in each output buffer.
    layout: [Vec<Rect>; 2],
    out: Vec<[InternalBuf<u16>; 2]>,
    /// Output buffer of the frame being encoded; the other one holds the last complete frame.
    cur: usize,
    has_last: bool,
    layers: Vec<Layer>,
    /// Rectangles complete in the frame being encoded (bit set).
    done: Vec<u32>,
    histogram: [u32; 16],
}

impl RectEncoder {
    /// Encoder of `rects` for a `width` x `height` window (width a multiple of 32, height even).
    pub fn new(width: usize, height: usize, rects: &[Rect]) -> Result<Self, String> {
        if width % 32 != 0 || height % 2 != 0 || rects.is_empty() || rects.len() > MAX_RECTS {
            return Err(format!("unsupported window {width}x{height} or {} rectangles", rects.len()));
        }
        for r in rects {
            r.check(width, height)?;
        }
        let alloc = |what: &str| format!("cannot allocate the rectangle encoder's {what}: {}", esp_alloc::HEAP.stats());
        let mut layers = Vec::new();
        for bin in [1, 2] {
            if rects.iter().any(|r| r.bin as usize == bin) {
                layers.push(Layer::new(bin, width, height).ok_or_else(|| alloc("filter buffers"))?);
            }
        }
        let mut out = Vec::with_capacity(rects.len());
        for r in rects {
            let buf = || InternalBuf::zeroed(r.pixels()).ok_or_else(|| alloc("output"));
            out.push([buf()?, buf()?]);
        }
        let mut encoder = Self {
            width,
            height,
            companding: Companding::default(),
            stretch: GrayStretch::default(),
            params: Box::new(KernelParams([0; 16])),
            gain: 64,
            rects: rects.to_vec(),
            pending: vec![None; rects.len()],
            replan: true,
            layout: [rects.to_vec(), rects.to_vec()],
            out,
            cur: 0,
            has_last: false,
            layers,
            done: vec![0; rects.len().div_ceil(32)],
            histogram: [0; 16],
        };
        encoder.set_gain(1.0);
        encoder.update_params();
        Ok(encoder)
    }

    pub fn width(&self) -> usize {
        self.width
    }

    pub fn height(&self) -> usize {
        self.height
    }

    /// The layout of the frame being encoded.
    pub fn rects(&self) -> &[Rect] {
        &self.rects
    }

    /// Output pixels per frame.
    pub fn pixels(&self) -> usize {
        self.rects.iter().map(Rect::pixels).sum()
    }

    /// Bytes of internal RAM used by the buffers (both output buffers included).
    pub fn memory(&self) -> usize {
        4 * self.pixels() + self.layers.iter().map(Layer::memory).sum::<usize>()
    }

    /// Move rectangle `i` (same size and bin) from the next frame on.
    pub fn set_position(&mut self, i: usize, x: u16, y: u16) -> Result<(), String> {
        let r = Rect { x, y, ..self.rects[i] };
        r.check(self.width, self.height)?;
        self.pending[i] = Some((x, y));
        Ok(())
    }

    /// Gray gain (1.0 = unchanged, at most 255 / 64 ~ 3.98, in steps of 1/64), from the next
    /// `update_params` (each frame end).
    pub fn set_gain(&mut self, gain: f32) {
        self.gain = (gain * 64.0).round().clamp(1.0, 255.0) as u8;
    }

    /// Write the companding, stretch and gain settings where the kernels read them.
    pub fn update_params(&mut self) {
        let (off, sc) = self.stretch.off_sc_on_s(self.gain);
        *self.params = KernelParams::new(&self.companding, off, sc);
    }

    /// Start a frame: applies the position changes. Returns true if the work was re-planned.
    pub fn start_frame(&mut self) -> bool {
        for (r, p) in self.rects.iter_mut().zip(self.pending.iter_mut()) {
            if let Some((x, y)) = p.take() {
                if (r.x, r.y) != (x, y) {
                    (r.x, r.y) = (x, y);
                    self.replan = true;
                }
            }
        }
        let replanned = self.replan;
        if self.replan {
            for layer in &mut self.layers {
                layer.plan(&self.rects);
            }
            self.replan = false;
        }
        self.layout[self.cur].copy_from_slice(&self.rects);
        for layer in &mut self.layers {
            layer.next_v = 0;
        }
        self.done.fill(0);
        self.histogram = [0; 16];
        replanned
    }

    /// Window rows `first_row ..` of the frame (`data`: whole rows, 16-byte aligned; `first_row`
    /// and the number of rows even). Rows must come in order; a gap leaves the frame incomplete.
    pub fn push_rows(&mut self, first_row: usize, data: &[u8]) {
        let rows = data.len() / self.width;
        debug_assert!(first_row % 2 == 0 && rows % 2 == 0 && data.len() % self.width == 0);
        debug_assert_eq!(data.as_ptr() as usize % 16, 0);
        let Self { layers, rects, out, cur, params, done, width, .. } = self;
        let (params, k2048) = (params.0.as_ptr(), &params.0[9] as *const i16);
        for layer in layers.iter_mut() {
            let b = layer.bin;
            let last_v = ((first_row + rows) / b).min(layer.height);
            for v in (first_row / b).max(layer.next_v)..last_v {
                if v != layer.next_v {
                    break; // a gap: the frame is incomplete (see `finish_frame`)
                }
                let raw = unsafe { data.as_ptr().add((b * v - first_row) * *width) };
                layer.filter_row(raw, *width, v, k2048);
                layer.next_v = v + 1;
                if v >= 2 {
                    layer.encode_rows(v, rects, out, *cur, params, done);
                }
            }
        }
    }

    /// True if rectangle `i` is complete in the frame being encoded.
    pub fn is_done(&self, i: usize) -> bool {
        self.done[i / 32] & (1 << (i % 32)) != 0
    }

    /// The rectangles complete in the frame being encoded, as a bit set (bit i % 32 of word i / 32).
    pub fn done(&self) -> &[u32] {
        &self.done
    }

    /// The output buffer (0 or 1) of the frame being encoded.
    pub fn buffer(&self) -> usize {
        self.cur
    }

    /// Output of rectangle `i` in the frame being encoded (rows complete so far; all once done).
    pub fn output(&self, i: usize) -> &[u16] {
        &self.out[i][self.cur]
    }

    /// Rectangle `i` of the last complete frame and its output.
    pub fn last(&self, i: usize) -> Option<(&Rect, &[u16])> {
        let k = self.cur ^ 1;
        self.has_last.then(|| (&self.layout[k][i], &self.out[i][k][..]))
    }

    /// Add every `step`-th pixel of rectangle `i` (of the frame being encoded) to the gray-level
    /// histogram that `finish_frame` uses for the stretch.
    pub fn sample(&mut self, i: usize, step: usize) {
        let mut histogram = self.histogram;
        for &p in self.out[i][self.cur].iter().step_by(step) {
            histogram[gray(p) as usize] += 1;
        }
        self.histogram = histogram;
    }

    /// End of a frame: true if all its rows were pushed. Then updates the gray stretch for the
    /// next frame from the sampled histogram, and makes this frame the last complete one.
    pub fn finish_frame(&mut self) -> bool {
        if self.layers.iter().any(|l| l.next_v != l.height) {
            return false;
        }
        let histogram = core::mem::take(&mut self.histogram);
        self.stretch.update(&histogram);
        self.update_params();
        self.has_last = true;
        self.cur ^= 1;
        true
    }

    /// The kernel parameters of the frame being encoded (fixed from `start_frame` to
    /// `finish_frame`), as `reference_pixel` takes them.
    pub fn params(&self) -> [i16; 16] {
        self.params.0
    }

    /// The pixel the kernels must produce at output pixel (i, j) of rectangle `r` from the window
    /// frame `raw` (scalar reference), with the current parameters.
    pub fn reference_pixel(&self, raw: &[u8], r: &Rect, i: usize, j: usize) -> u16 {
        reference_pixel(raw, self.width, r, i, j, &self.params.0)
    }

    /// Compare `out` (the output of rectangle `r`) with `reference_pixel` on `raw`. Returns the
    /// number of mismatching pixels, logging the first few.
    pub fn check_against_reference(&self, raw: &[u8], r: &Rect, out: &[u16]) -> usize {
        let mut mismatches = 0;
        for j in 0..r.h as usize {
            for i in 0..r.w as usize {
                let (got, expected) = (out[j * r.w as usize + i], self.reference_pixel(raw, r, i, j));
                if got != expected {
                    if mismatches < 4 {
                        log::error!("rect {r:?} mismatch at ({i}, {j}): {:?} instead of {:?}", decode(got), decode(expected));
                    }
                    mismatches += 1;
                }
            }
        }
        mismatches
    }
}

/// The pixel the kernels produce at output pixel (i, j) of rectangle `r` from the window frame
/// `raw` (`width` bytes per row), with kernel parameters `p` (`RectEncoder::params`, also in each
/// slot header): the scalar reference.
pub fn reference_pixel(raw: &[u8], width: usize, r: &Rect, i: usize, j: usize, p: &[i16; 16]) -> u16 {
    let b = r.bin as usize;
    let (xl, yl) = r.layer_xy();
    let (u, v) = (xl + i, yl + j);
    let g = |u: usize, v: usize| -> i32 {
        let mut sum = 0;
        for y in b * v..b * v + b {
            for x in b * u..b * u + b {
                sum += raw[y * width + x] as i32;
            }
        }
        if b == 2 { (sum * 2048) >> 12 } else { 2 * sum }
    };
    let h = |u: usize, v: usize| -> (i32, i32, i32) {
        let n = |k: isize| g((u as isize + k) as usize, v);
        let (m2, m1, c, p1, p2) = (n(-2), n(-1), n(0), n(1), n(2));
        (-m2 - 2 * m1 + 2 * p1 + p2, m2 + 4 * m1 + 6 * c + 4 * p1 + p2, m1 + 2 * c + p1)
    };
    let hr: [_; 5] = core::array::from_fn(|k| h(u, v + k - 2));
    let dx = hr[0].0 + 4 * hr[1].0 + 6 * hr[2].0 + 4 * hr[3].0 + hr[4].0;
    let dy = -hr[0].1 - 2 * hr[1].1 + 2 * hr[3].1 + hr[4].1;
    let s = hr[1].2 + 2 * hr[2].2 + hr[3].2;
    let companding = Companding { knee: p[0], fine: p[1], coarse: p[2] };
    let level = (((s - p[6] as i32) * p[7] as i32) >> 12).clamp(0, 15);
    let lo = 4 * companding.encode(dx) + (level >> 2);
    let hi = 4 * companding.encode(dy) + (level & 3);
    (lo as u8 as u16) | ((hi as u8 as u16) << 8)
}

// ---------------------------------------------------------------------------------------------
// Rectangle sets.
// ---------------------------------------------------------------------------------------------

/// Rectangles covering the `geometry` area of a `width` x `height` window in bands of `band` rows
/// (even): in each band, the runs of 8-column blocks holding area pixels. With `bin2_radius`, the
/// blocks whose area pixels are all closer than it to the centre are encoded at bin 2 (in pairs of
/// blocks, starting at an even block; the odd ones left over stay at bin 1).
pub fn band_cover(width: usize, height: usize, geometry: &RingGeometry, band: usize, bin2_radius: Option<f32>) -> Result<Vec<Rect>, String> {
    let blocks = width / BLOCK;
    let mut rects = Vec::new();
    let mut inside = vec![false; width];
    let (mut needed, mut inner, mut class) = (vec![false; blocks], vec![true; blocks], vec![0u8; blocks]);
    for band_start in (0..height).step_by(band) {
        let (y0, y1) = (band_start.max(2), (band_start + band).min(height - 2));
        if y0 >= y1 {
            continue;
        }
        needed.fill(false);
        inner.fill(true);
        for y in y0..y1 {
            inside[BLOCK..width - BLOCK].fill(false);
            geometry.scan_row(y as f32, BLOCK..width - BLOCK, &mut inside);
            for u in BLOCK..width - BLOCK {
                if inside[u] {
                    needed[u / BLOCK] = true;
                    if bin2_radius.is_none_or(|r2| geometry.radius(u as f32, y as f32) >= r2) {
                        inner[u / BLOCK] = false;
                    }
                }
            }
        }
        // Bin 2 needs y0 / 2 >= 2, y1 / 2 + 2 <= height / 2 and blocks 2 .. blocks - 2.
        let bin2_rows = y0 >= 4 && y1 + 4 <= height && (y1 - y0) % 2 == 0 && y0 % 2 == 0;
        for c in 0..blocks {
            class[c] = match (needed[c], bin2_rows && inner[c] && (2..blocks - 2).contains(&c)) {
                (false, _) => 0,
                (true, true) => 2,
                (true, false) => 1,
            };
        }
        // Bin-2 runs: even start, even length.
        let mut c = 0;
        while c < blocks {
            if class[c] != 2 {
                c += 1;
                continue;
            }
            let mut e = c;
            while e < blocks && class[e] == 2 {
                e += 1;
            }
            let (a, b) = (c.next_multiple_of(2), e / 2 * 2);
            for k in c..e {
                if k < a || k >= b.max(a) {
                    class[k] = 1;
                }
            }
            c = e;
        }
        let mut c = 0;
        while c < blocks {
            if class[c] == 0 {
                c += 1;
                continue;
            }
            let mut e = c;
            while e < blocks && class[e] == class[c] {
                e += 1;
            }
            let (x, n) = ((BLOCK * c) as u16, (BLOCK * (e - c)) as u16);
            rects.push(if class[c] == 1 {
                Rect::new(x, y0 as u16, n, (y1 - y0) as u16, 1)
            } else {
                Rect::new(x, y0 as u16, n / 2, ((y1 - y0) / 2) as u16, 2)
            });
            c = e;
        }
    }
    if rects.len() > MAX_RECTS {
        return Err(format!("{} rectangles: more than {MAX_RECTS}", rects.len()));
    }
    Ok(rects)
}

/// `n` bands of `w` x (`height` - 4) / n window pixels at bin `bin`, centred horizontally: the
/// line follower's view (moved with `set_position`).
pub fn column_bands(width: usize, height: usize, w: usize, n: usize, bin: usize) -> Vec<Rect> {
    let rows = (height - 4 * bin) / n / bin * bin; // window rows per band
    let x = ((width - w) / 2) / (BLOCK * bin) * (BLOCK * bin);
    (0..n)
        .map(|k| Rect::new(x as u16, (2 * bin + k * rows) as u16, (w / bin) as u16, (rows / bin) as u16, bin as u8))
        .collect()
}

/// Cycles per 8-lane block of each kernel on cache-hot buffers (`reps` passes over a 448-lane
/// row; `now` in microseconds, `mhz` the CPU clock): [bin 1, bin 2, horizontal pass, encode].
pub fn kernel_cycles(reps: u32, now: impl Fn() -> u32, mhz: u32) -> Option<[f32; 4]> {
    const LANES: usize = 448;
    let raw = InternalBuf::<u8>::zeroed(2 * 2 * LANES)?;
    let mut g = InternalBuf::<i16>::zeroed(LANES + 2 * G_PAD)?;
    let mut h = InternalBuf::<i16>::zeroed(LANES / BLOCK * H_BLOCK)?;
    let mut out = InternalBuf::<u16>::zeroed(LANES)?;
    let params = Box::new(KernelParams::new(&Companding::default(), 0, 16));
    let k2048 = &params.0[9] as *const i16;
    let blocks = (reps as usize * LANES / BLOCK) as f32;
    let time = |f: &mut dyn FnMut()| {
        f(); // warm the cache
        let t = now();
        for _ in 0..reps {
            f();
        }
        now().wrapping_sub(t) as f32 * mhz as f32 / blocks
    };
    let bin1 = time(&mut || unsafe { ring_bin_row(raw.as_ptr(), (2 * LANES) as u32, g.as_mut_ptr().add(G_PAD), (LANES / 16) as u32, 1, k2048) });
    let bin2 = time(&mut || unsafe { ring_bin_row(raw.as_ptr(), (2 * LANES) as u32, g.as_mut_ptr().add(G_PAD), (LANES / 16) as u32, 2, k2048) });
    let hpass = time(&mut || unsafe { ring_hpass_row(g.as_ptr().add(G_PAD - BLOCK), h.as_mut_ptr(), (LANES / BLOCK) as u32) });
    let encode = time(&mut || unsafe { ring_encode_span(h.as_ptr(), out.as_mut_ptr(), params.0.as_ptr(), (LANES / BLOCK) as u32) });
    Some([bin1, bin2, hpass, encode])
}
