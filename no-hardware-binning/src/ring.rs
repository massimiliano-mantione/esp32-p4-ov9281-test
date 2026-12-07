//! Encoder of the ring-shaped useful area of a fisheye image into compact "dx, dy, gray" pixels.
//!
//! The image circle of a downward fisheye is an annulus of interest: the corners are outside the
//! circle, the centre shows the robot itself. This module covers the annulus with row spans and
//! encodes it, while the frame is being received, into one `u16` per output pixel:
//!
//! ```text
//!   low byte  (first in memory): dx in the 6 most significant bits, gray >> 2 in the other 2
//!   high byte:                   dy in the 6 most significant bits, gray & 3 in the other 2
//! ```
//! so that `(byte as i8) >> 2` is the signed derivative (-31..31, companded, see `Companding`),
//! and `(byte as i8)` alone is 4x that plus less than one step: usable as is in most arithmetic.
//! The gray level is quantized to 16 levels by an adaptive stretch (`GrayStretch`) after a per-pixel
//! gain (`set_radial_gain`, for the vignetting of the lens). See `decode`.
//!
//! # Arithmetic (exactly what the PIE kernels in `components/ring_pie/ring_pie.S` compute)
//! - bin (`bin` = 2): each output pixel is a 2x2 block of raw pixels, g = sum / 2 (0..510);
//!   bin 1: g = 2 * raw. The same range in both cases.
//! - 5x5 smoothed derivatives (the 3x3 smoothing [1 2 1]^2 combined with the 3x3 Sobel), separable:
//!   dx = [1 4 6 4 1]^T x [-1 -2 0 2 1] g,   dy = [-1 -2 0 2 1]^T x [1 4 6 4 1] g   (|d| <= 24480)
//!   with x to the right and y downwards (dy > 0: brighter below).
//! - gray: s = [1 2 1]^T x [1 2 1] g (0..8160), x = s * gain >> 6, level = (x - OFF) * SC >> 12.
//!
//! # Data flow (all in internal RAM, the H buffer stays in cache)
//! For each binned row, as soon as its raw rows are in the frame buffer: `ring_bin_row` (binning)
//! and `ring_hpass_row` (the horizontal filters, stored in a rolling buffer of 5 rows), both only
//! over what the output rows within 2 need (`RowWork`). For each output row, once the 2 binned rows below it are done:
//! `ring_encode_span` (vertical filters, companding, gray, packing) over its spans only.
//! Rows of the frame must be pushed in order (`push_rows`); a frame needs no other memory of the
//! raw image, so the frame buffer can be overwritten right after its rows have been pushed.
//!
//! # Area and output layout (this version)
//! - The area is the annulus of `RingGeometry` minus what its `Occluder` hides (the robot's own
//!   shadow on the floor, from a lens and robot model, and everything at or beyond the horizon).
//!   Spans are found by testing pixels (coarse to fine, ~0.55 s for 832x800 at start-up).
//! - `out_slice_rows` = 0: the whole frame's output in one buffer, with a per-pixel gain map (as
//!   before; used by the self-test). Otherwise the output rows are grouped in output slices of
//!   that many rows, written alternately into two buffers (ping-pong): output slice j is complete
//!   once its last row's 2 rows below have been pushed (`out_slices_done`), and stays readable
//!   (`out_slice`) until slice j + 2 is written. The gain is then flat (one value), and the gray
//!   stretch uses a sampled histogram (`sample_out_slice`).

// Accessors and decoders not used yet are the interface for the next processing stages.
#![allow(dead_code)]

use alloc::{boxed::Box, format, string::String, vec::Vec};
use core::alloc::Layout;
use core::ptr::NonNull;

#[allow(unused_imports)]
use crate::fmath::F32Ext;

/// Output pixels per SIMD vector: spans start and end on multiples of this.
pub const BLOCK: usize = 8;
/// Rows in the rolling H buffer (the 5 rows of the vertical filters).
const SLOTS: usize = 5;
/// Bytes of one 8-lane block of the H buffer: 2 copies of 5 slots of (hd, hs, hg) vectors.
const H_BLOCK_BYTES: usize = 2 * SLOTS * 3 * 16;
/// Spans stay this many output pixels away from the left and right edges of the binned image, so
/// that the bounding box plus the 16 lanes read on each side by the kernels stays inside it.
const MARGIN: usize = 24;

extern "C" {
    fn ring_bin_row(raw: *const u8, stride: u32, g: *mut i16, n16: u32, bin: u32, k2048: *const i16);
    fn ring_hpass_row(g: *const i16, h: *mut i16, n8: u32);
    fn ring_encode_span(h: *const i16, out: *mut u16, gain: *const u8, params: *const i16, n8: u32);
}

/// The area to encode, in raw pixels: the annulus `r_in ..= r_out` around the centre of the image
/// circle, minus what `occluder` hides (if any).
#[derive(Clone, Copy, Debug)]
pub struct RingGeometry {
    pub cx: f32,
    pub cy: f32,
    pub r_in: f32,
    pub r_out: f32,
    pub occluder: Option<Occluder>,
}

/// The robot's own shadow on the floor, for a downward fisheye with an equidistant projection
/// (r = `px_per_rad` * angle from the vertical) at `height` mm above the floor: a pixel is hidden
/// if the floor point it sees lies inside the convex polygon `shadow` (floor mm, x to the right,
/// y forwards; the robot's front is image up). Pixels at or beyond the horizon are always hidden.
#[derive(Clone, Copy, Debug)]
pub struct Occluder {
    pub px_per_rad: f32,
    pub height: f32,
    pub shadow: [(f32, f32); 8],
    pub n: usize,
}

impl Occluder {
    /// Shadow of a `half`-mm half-size square robot `top` mm high, under a camera at its centre
    /// `height` mm above the floor, whose front slopes down from the top at y = `slope_from` to
    /// the floor at the blade tip (y = `half`). Each corner of the robot's outline projects from
    /// the camera onto the floor; lines project to lines, so the shadow is their polygon.
    pub fn sloped_box(px_per_rad: f32, height: f32, half: f32, top: f32, slope_from: f32) -> Self {
        let k = height / (height - top); // projection of the top's outline onto the floor
        let mut shadow = [(0.0, 0.0); 8];
        let pts = [
            (-half * k, -half * k),
            (half * k, -half * k),
            (half * k, slope_from * k),
            (half, half),
            (-half, half),
            (-half * k, slope_from * k),
        ];
        shadow[..pts.len()].copy_from_slice(&pts);
        Self { px_per_rad, height, shadow, n: pts.len() }
    }

    /// True if the floor point seen by the pixel at offset (dx, dy) from the centre is visible.
    pub fn visible(&self, dx: f32, dy: f32) -> bool {
        let r = (dx * dx + dy * dy).sqrt();
        let theta = r / self.px_per_rad;
        if theta >= core::f32::consts::FRAC_PI_2 {
            return false;
        }
        if r < 0.5 {
            return false; // straight down: the robot itself
        }
        let d = self.height * theta.tan() / r;
        let (x, y) = (d * dx, -d * dy);
        // Inside a convex polygon: on the same side of every edge.
        let pts = &self.shadow[..self.n];
        let mut sign = 0.0f32;
        for i in 0..pts.len() {
            let (x1, y1) = pts[i];
            let (x2, y2) = pts[(i + 1) % pts.len()];
            let c = (x2 - x1) * (y - y1) - (y2 - y1) * (x - x1);
            if c == 0.0 {
                continue;
            }
            if sign == 0.0 {
                sign = c.signum();
            } else if c.signum() != sign {
                return true; // outside the shadow
            }
        }
        false
    }
}

impl RingGeometry {
    fn contains(&self, x: f32, y: f32) -> bool {
        let (dx, dy) = (x - self.cx, y - self.cy);
        let r2 = dx * dx + dy * dy;
        if r2 < self.r_in * self.r_in || r2 > self.r_out * self.r_out {
            return false;
        }
        self.occluder.is_none_or(|o| o.visible(dx, dy))
    }
}

/// Output pixels `u0 .. u0 + len` of a row (binned coordinates; multiples of `BLOCK`).
#[derive(Clone, Copy, Debug, Default)]
pub struct Span {
    pub u0: u16,
    pub len: u16,
}

/// The spans of one output row and where its pixels start in the output buffer.
#[derive(Clone, Copy, Debug, Default)]
pub struct OutRow {
    pub spans: [Span; 2],
    pub n_spans: u8,
    /// Index of the row's first pixel in the output (and gain) buffer.
    pub offset: u32,
}

impl OutRow {
    pub fn spans(&self) -> &[Span] {
        &self.spans[..self.n_spans as usize]
    }
}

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
    /// white/black step gives |d| ~ 48 x the difference of the raw levels (~ 14000 for 150 levels),
    /// a faint edge of 10 raw levels ~ 960; noise of the 5x5 filter on binned pixels ~ 40.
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
    fn off_sc(&self) -> (i16, i16) {
        let off = self.lo.round().clamp(0.0, 32000.0) as i16;
        let sc = (16.0 * 4096.0 / (self.hi - self.lo).max(MIN_RANGE)).round().clamp(1.0, 256.0);
        (off, sc as i16)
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

/// The intervals of one binned row to bin (in 16-lane groups) and to filter horizontally (in
/// blocks): the union of the spans of the output rows within 2, plus the filters' reach.
#[derive(Clone, Copy, Default)]
struct RowWork {
    hpass: [Span; 4],
    bin: [Span; 4],
    n_hpass: u8,
    n_bin: u8,
}

impl RowWork {
    fn new(rows: &[OutRow], v0: usize, w: usize) -> Self {
        let mut hpass = Vec::new();
        for r in w.saturating_sub(2).max(v0)..(w + 3).min(v0 + rows.len()) {
            hpass.extend(rows[r - v0].spans().iter().map(|s| (s.u0 as usize, (s.u0 + s.len) as usize)));
        }
        merge(&mut hpass, BLOCK); // a gap of one block costs less than another call
        let mut bin: Vec<_> = hpass.iter().map(|&(a, b)| ((a - 8) / 16 * 16, (b + 8).next_multiple_of(16))).collect();
        merge(&mut bin, 0);
        assert!(hpass.len() <= 4 && bin.len() <= 4, "ring spans too fragmented");
        let mut work = Self { n_hpass: hpass.len() as u8, n_bin: bin.len() as u8, ..Default::default() };
        for (i, &(a, b)) in hpass.iter().enumerate() {
            work.hpass[i] = Span { u0: a as u16, len: (b - a) as u16 };
        }
        for (i, &(a, b)) in bin.iter().enumerate() {
            work.bin[i] = Span { u0: a as u16, len: (b - a) as u16 };
        }
        work
    }

    fn hpass(&self) -> &[Span] {
        &self.hpass[..self.n_hpass as usize]
    }

    fn bin(&self) -> &[Span] {
        &self.bin[..self.n_bin as usize]
    }
}

/// Sort intervals and merge those overlapping or less than `gap` apart.
fn merge(intervals: &mut Vec<(usize, usize)>, gap: usize) {
    intervals.sort_unstable();
    let mut merged: Vec<(usize, usize)> = Vec::with_capacity(intervals.len());
    for &(a, b) in intervals.iter() {
        match merged.last_mut() {
            Some(last) if a <= last.1 + gap => last.1 = last.1.max(b),
            _ => merged.push((a, b)),
        }
    }
    *intervals = merged;
}

pub struct RingEncoder {
    /// Raw frame size (bytes per row = width).
    width: usize,
    height: usize,
    bin: usize,
    geometry: RingGeometry,
    pub companding: Companding,
    pub stretch: GrayStretch,
    /// Output rows `v0 .. v0 + rows.len()` (binned row numbers).
    v0: usize,
    rows: Vec<OutRow>,
    /// Bounding box of the spans plus 2 lanes, in binned columns (multiples of 16).
    bu0: usize,
    bu1: usize,
    params: Box<KernelParams>,
    /// The output (sliced mode: of the even output slices; `out2`: of the odd ones).
    out: InternalBuf<u16>,
    out2: InternalBuf<u16>,
    /// Binned rows per output slice, or 0 (one output buffer for the frame).
    out_slice_rows: usize,
    gain: InternalBuf<u8>,
    /// One binned row, lanes bu0 - 16 .. bu1 + 16.
    g: InternalBuf<i16>,
    /// The rolling buffer of horizontally filtered rows (see `ring_hpass_row`).
    h: InternalBuf<i16>,
    /// What to bin and filter of binned rows `v0 - 2 ..`: only what the output rows within 2 read.
    work: Vec<RowWork>,
    /// Next binned row to produce in this frame.
    next_v: usize,
    /// Sliced mode: gray-level histogram of the samples taken from the completed output slices.
    histogram: [u32; 16],
}

impl RingEncoder {
    /// `width` x `height` raw frames (width a multiple of 16 * bin, height of bin), `bin` 1 or 2.
    /// `out_slice_rows` = 0: one output buffer for the whole frame (and a per-pixel gain map);
    /// otherwise the output rows are grouped in slices of that many (binned) rows, written
    /// alternately into two buffers (ping-pong), with a flat gain.
    pub fn new(width: usize, height: usize, bin: usize, geometry: RingGeometry, out_slice_rows: usize) -> Result<Self, String> {
        if !(bin == 1 || bin == 2) || width % (16 * bin) != 0 || height % bin != 0 || width / bin >= 2048 {
            return Err(format!("unsupported frame {width}x{height} / bin {bin}"));
        }
        let (wb, hb) = (width / bin, height / bin);
        let mut capacity = 0usize;
        // Spans of each row: the pixels inside the geometry, clipped to the margins, rounded
        // outwards to blocks (overlapping blocks merged).
        let half = (bin as f32 - 1.0) / 2.0;
        let mut rows = Vec::new();
        let mut v0 = None;
        let mut slice_pixels = 0usize;
        let mut total = 0usize;
        let mut slice = usize::MAX;
        let (mut umin, mut umax) = (usize::MAX, 0);
        for v in 2..hb - 2 {
            let y = bin as f32 * v as f32 + half;
            let mut spans = [Span::default(); 2];
            let mut n = 0;
            let mut run: Option<usize> = None;
            // Coarse to fine: the test is expensive (~1800 cycles), so it is evaluated every
            // `STEP` pixels, and pixel by pixel only between two samples that differ (features
            // narrower than STEP can be missed: the shapes here are an annulus minus a convex
            // shadow).
            const STEP: usize = 8;
            let test = |u: usize| u < wb - MARGIN && geometry.contains(bin as f32 * u as f32 + half, y);
            let mut inside_at = [false; 2048];
            let end = wb - MARGIN;
            let mut u = MARGIN;
            let mut prev = test(u);
            inside_at[u] = prev;
            while u < end {
                let next = (u + STEP).min(end);
                let at = test(next);
                if at != prev {
                    for w in u + 1..next {
                        inside_at[w] = test(w);
                    }
                } else {
                    inside_at[u + 1..next].fill(at);
                }
                inside_at[next] = at;
                (u, prev) = (next, at);
            }
            for u in MARGIN..=wb - MARGIN {
                let inside = inside_at[u];
                match (inside, run) {
                    (true, None) => run = Some(u),
                    (false, Some(u_lo)) => {
                        run = None;
                        let (a, b) = (u_lo / BLOCK * BLOCK, u.next_multiple_of(BLOCK));
                        if n > 0 && a <= (spans[n - 1].u0 + spans[n - 1].len) as usize {
                            spans[n - 1].len = (b - spans[n - 1].u0 as usize) as u16; // overlapping: merge
                        } else if n < spans.len() {
                            spans[n] = Span { u0: a as u16, len: (b - a) as u16 };
                            n += 1;
                        } else {
                            return Err(format!("row {v}: more than {} spans", spans.len()));
                        }
                    }
                    _ => {}
                }
            }
            if n == 0 && v0.is_none() {
                continue;
            }
            v0.get_or_insert(v);
            // Sliced output: offsets count from the start of the row's output slice.
            if out_slice_rows > 0 && v / out_slice_rows != slice {
                slice = v / out_slice_rows;
                slice_pixels = 0;
            }
            let row = OutRow { spans, n_spans: n as u8, offset: if out_slice_rows > 0 { slice_pixels } else { total } as u32 };
            for s in row.spans() {
                total += s.len as usize;
                slice_pixels += s.len as usize;
                umin = umin.min(s.u0 as usize);
                umax = umax.max((s.u0 + s.len) as usize);
            }
            capacity = capacity.max(if out_slice_rows > 0 { slice_pixels } else { total });
            rows.push(row);
        }
        while rows.last().is_some_and(|r| r.n_spans == 0) {
            rows.pop();
        }
        let v0 = v0.ok_or("empty ring")?;
        let _ = total;
        let (bu0, bu1) = ((umin - 2) / 16 * 16, (umax + 2).next_multiple_of(16));
        debug_assert!(bu0 >= 16 && bu1 + 16 <= wb);
        let work = (v0 - 2..v0 + rows.len() + 2).map(|w| RowWork::new(&rows, v0, w)).collect();
        let n_rows = rows.len();
        let alloc = |what: &str| {
            format!(
                "cannot allocate the ring encoder's {what} (capacity {capacity} pixels, box {bu0}..{bu1}, {n_rows} rows): {}",
                esp_alloc::HEAP.stats()
            )
        };
        let mut encoder = Self {
            width,
            height,
            bin,
            geometry,
            companding: Companding::default(),
            stretch: GrayStretch::default(),
            v0,
            rows,
            bu0,
            bu1,
            params: Box::new(KernelParams([0; 16])),
            out: InternalBuf::zeroed(capacity).ok_or_else(|| alloc("output"))?,
            out2: InternalBuf::zeroed(if out_slice_rows > 0 { capacity } else { 0 }).ok_or_else(|| alloc("output"))?,
            out_slice_rows,
            gain: InternalBuf::zeroed(capacity).ok_or_else(|| alloc("gain map"))?,
            g: InternalBuf::zeroed(bu1 - bu0 + 32).ok_or_else(|| alloc("row buffer"))?,
            h: InternalBuf::zeroed((bu1 - bu0) / 8 * H_BLOCK_BYTES / 2).ok_or_else(|| alloc("filter buffer"))?,
            work,
            next_v: 0,
            histogram: [0; 16],
        };
        encoder.set_radial_gain(|_| 1.0);
        encoder.update_params();
        Ok(encoder)
    }

    pub fn bin(&self) -> usize {
        self.bin
    }

    pub fn geometry(&self) -> &RingGeometry {
        &self.geometry
    }

    /// Output pixels per frame.
    pub fn pixels(&self) -> usize {
        self.rows.iter().map(|r| r.spans().iter().map(|s| s.len as usize).sum::<usize>()).sum()
    }

    /// Bytes of internal RAM used by the buffers.
    pub fn memory(&self) -> usize {
        (self.out.len() + self.out2.len()) * 2 + self.gain.len() + self.g.len() * 2 + self.h.len() * 2
            + self.rows.len() * core::mem::size_of::<OutRow>()
            + self.work.len() * core::mem::size_of::<RowWork>()
    }

    /// Binned rows per output slice (0: not sliced).
    pub fn out_slice_rows(&self) -> usize {
        self.out_slice_rows
    }

    /// Capacity of one output buffer, in pixels.
    pub fn out_capacity(&self) -> usize {
        self.out.len()
    }

    /// Sliced output: number of output slices complete in the frame being pushed (slice j holds
    /// binned rows j * out_slice_rows ..; all of them once the frame is complete).
    pub fn out_slices_done(&self) -> usize {
        let end = self.v0 + self.rows.len();
        if self.next_v >= end + 2 {
            end.div_ceil(self.out_slice_rows)
        } else {
            self.next_v.saturating_sub(2) / self.out_slice_rows
        }
    }

    /// Sliced output: the pixels of output slice `j` (valid until slice j + 2 is written).
    pub fn out_slice(&self, j: usize) -> &[u16] {
        let r = self.out_slice_rows;
        let (lo, hi) = ((j * r).max(self.v0), ((j + 1) * r).min(self.v0 + self.rows.len()));
        if lo >= hi {
            return &[];
        }
        let n: usize = self.rows[lo - self.v0..hi - self.v0]
            .iter()
            .map(|row| row.spans().iter().map(|s| s.len as usize).sum::<usize>())
            .sum();
        let start = self.rows[lo - self.v0].offset as usize;
        &(if j % 2 == 1 { &self.out2 } else { &self.out })[start..start + n]
    }

    /// Output rows: row `v0() + i` is `rows()[i]`.
    pub fn v0(&self) -> usize {
        self.v0
    }

    pub fn rows(&self) -> &[OutRow] {
        &self.rows
    }

    /// The encoded pixels, row by row and span by span (see `OutRow::offset`); sliced mode: the
    /// even output slices' buffer.
    pub fn output(&self) -> &[u16] {
        &self.out
    }

    /// Encoded pixel at binned coordinates (u, v), if it is in the ring (sliced mode: from the
    /// buffer of v's output slice, valid only while that slice has not been overwritten).
    pub fn pixel(&self, u: usize, v: usize) -> Option<u16> {
        let row = self.rows.get(v.checked_sub(self.v0)?)?;
        let out = if self.out_slice_rows > 0 && (v / self.out_slice_rows) % 2 == 1 { &self.out2 } else { &self.out };
        let mut offset = row.offset as usize;
        for s in row.spans() {
            if (s.u0 as usize..(s.u0 + s.len) as usize).contains(&u) {
                return Some(out[offset + u - s.u0 as usize]);
            }
            offset += s.len as usize;
        }
        None
    }

    fn for_each_pixel(&self, mut f: impl FnMut(usize, usize, usize)) {
        for (i, row) in self.rows.iter().enumerate() {
            let mut offset = row.offset as usize;
            for s in row.spans() {
                for u in s.u0 as usize..(s.u0 + s.len) as usize {
                    f(u, self.v0 + i, offset);
                    offset += 1;
                }
            }
        }
    }

    /// Raw-pixel distance of output pixel (u, v) from the centre of the image circle.
    pub fn radius(&self, u: usize, v: usize) -> f32 {
        let half = (self.bin as f32 - 1.0) / 2.0;
        let dx = self.bin as f32 * u as f32 + half - self.geometry.cx;
        let dy = self.bin as f32 * v as f32 + half - self.geometry.cy;
        (dx * dx + dy * dy).sqrt()
    }

    /// Gray gain of each pixel from its distance from the centre (raw pixels): 1.0 = unchanged,
    /// at most 255 / 64 ~ 3.98, in steps of 1/64.
    pub fn set_radial_gain(&mut self, gain: impl Fn(f32) -> f32) {
        if self.out_slice_rows > 0 {
            // Sliced: one flat gain shared by all slices (a per-pixel map of the whole ring would
            // not fit next to the slice buffers).
            let flat = (gain(self.geometry.r_out) * 64.0).round().clamp(0.0, 255.0) as u8;
            self.gain.fill(flat);
            return;
        }
        let mut g = core::mem::replace(&mut self.gain, InternalBuf::zeroed(0).unwrap());
        self.for_each_pixel(|u, v, i| g[i] = (gain(self.radius(u, v)) * 64.0).round().clamp(0.0, 255.0) as u8);
        self.gain = g;
    }

    /// Write the companding and stretch settings where the kernels read them.
    pub fn update_params(&mut self) {
        let (off, sc) = self.stretch.off_sc();
        *self.params = KernelParams::new(&self.companding, off, sc);
    }

    pub fn start_frame(&mut self) {
        self.next_v = self.v0 - 2;
        self.histogram = [0; 16];
    }

    /// Sliced mode: add every `step`-th pixel of output slice `j` to the gray-level histogram that
    /// `finish_frame` uses for the stretch.
    pub fn sample_out_slice(&mut self, j: usize, step: usize) {
        let mut histogram = self.histogram;
        for &p in self.out_slice(j).iter().step_by(step) {
            histogram[(((p & 3) << 2) | ((p >> 8) & 3)) as usize] += 1;
        }
        self.histogram = histogram;
    }

    /// Raw rows `first_row ..` of the frame (`data`: whole rows, 16-byte aligned; `first_row` and
    /// the number of rows multiples of `bin`). Rows must come in order; rows outside the ring's
    /// rows are ignored.
    pub fn push_rows(&mut self, first_row: usize, data: &[u8]) {
        let rows = data.len() / self.width;
        debug_assert!(first_row % self.bin == 0 && rows % self.bin == 0 && data.len() % self.width == 0);
        debug_assert_eq!(data.as_ptr() as usize % 16, 0);
        let v_end = self.v0 + self.rows.len() + 2; // binned rows needed: v0 - 2 .. v_end
        let first_v = (first_row / self.bin).max(self.next_v);
        let last_v = ((first_row + rows) / self.bin).min(v_end);
        for v in first_v..last_v {
            if v != self.next_v {
                return; // a gap: the frame is incomplete (see `finish_frame`)
            }
            let raw = unsafe { data.as_ptr().add((self.bin * v - first_row) * self.width) };
            self.filter_row(raw, v);
            self.next_v = v + 1;
            if v >= self.v0 + 2 {
                self.encode_row(v - 2);
            }
        }
    }

    /// Bin and filter horizontally binned row `v`, whose first raw row starts at `raw`.
    fn filter_row(&mut self, raw: *const u8, v: usize) {
        let work = &self.work[v + 2 - self.v0];
        let g0 = self.bu0 - 16; // lane of g[0]
        for s in work.bin() {
            let (u, n16) = (s.u0 as usize, s.len as u32 / 16);
            unsafe {
                let r = raw.add(self.bin * u);
                ring_bin_row(r, self.width as u32, self.g.as_mut_ptr().add(u - g0), n16, self.bin as u32, &self.params.0[9]);
            }
        }
        for s in work.hpass() {
            let u = s.u0 as usize;
            unsafe {
                let h = self.h.as_mut_ptr().add((u - self.bu0) / BLOCK * H_BLOCK_BYTES / 2 + v % SLOTS * 24);
                ring_hpass_row(self.g.as_ptr().add(u - 8 - g0), h, (s.len as usize / BLOCK) as u32);
            }
        }
    }

    /// Time each kernel on its own over a whole frame `frame` (microseconds, via `now`):
    /// [binning, horizontal pass, encoding, binning repeated on one row pair (cache hot)].
    /// `raw(v)`: the first raw row of binned row v (16-byte aligned, rows `width` apart).
    pub fn profile(&mut self, raw: impl Fn(usize) -> *const u8, now: impl Fn() -> u32) -> [u32; 4] {
        let v_range = self.v0 - 2..self.v0 + self.rows.len() + 2;
        let g0 = self.bu0 - 16;
        let (bin, width) = (self.bin, self.width);
        let mut t = [0; 4];
        let t0 = now();
        for v in v_range.clone() {
            for s in self.work[v + 2 - self.v0].bin() {
                let (u, n16) = (s.u0 as usize, s.len as u32 / 16);
                unsafe { ring_bin_row(raw(v).add(bin * u), width as u32, self.g.as_mut_ptr().add(u - g0), n16, bin as u32, &self.params.0[9]) };
            }
        }
        t[0] = now().wrapping_sub(t0);
        let t0 = now();
        for v in v_range.clone() {
            for s in self.work[v + 2 - self.v0].hpass() {
                let u = s.u0 as usize;
                unsafe {
                    let h = self.h.as_mut_ptr().add((u - self.bu0) / BLOCK * H_BLOCK_BYTES / 2 + v % SLOTS * 24);
                    ring_hpass_row(self.g.as_ptr().add(u - 8 - g0), h, (s.len as usize / BLOCK) as u32);
                }
            }
        }
        t[1] = now().wrapping_sub(t0);
        let t0 = now();
        for v in self.v0..self.v0 + self.rows.len() {
            self.encode_row(v);
        }
        t[2] = now().wrapping_sub(t0);
        let hot = raw(self.v0);
        let t0 = now();
        for v in v_range {
            for s in self.work[v + 2 - self.v0].bin() {
                let (u, n16) = (s.u0 as usize, s.len as u32 / 16);
                unsafe { ring_bin_row(hot.add(bin * u), width as u32, self.g.as_mut_ptr().add(u - g0), n16, bin as u32, &self.params.0[9]) };
            }
        }
        t[3] = now().wrapping_sub(t0);
        t
    }

    fn encode_row(&mut self, v: usize) {
        let row = self.rows[v - self.v0];
        let mut offset = row.offset as usize;
        let slot = (v - 2) % SLOTS;
        let out = if self.out_slice_rows > 0 && (v / self.out_slice_rows) % 2 == 1 {
            self.out2.as_mut_ptr()
        } else {
            self.out.as_mut_ptr()
        };
        for s in row.spans() {
            let block = (s.u0 as usize - self.bu0) / BLOCK;
            unsafe {
                let h = self.h.as_ptr().add(block * H_BLOCK_BYTES / 2 + slot * 24);
                ring_encode_span(
                    h,
                    out.add(offset),
                    self.gain.as_ptr().add(offset),
                    self.params.0.as_ptr(),
                    (s.len as usize / BLOCK) as u32,
                );
            }
            offset += s.len as usize;
        }
    }

    /// End of a frame: true if all its rows were pushed. Then updates the gray stretch from the
    /// histogram of the output, for the next frame.
    pub fn finish_frame(&mut self) -> bool {
        if self.next_v != self.v0 + self.rows.len() + 2 {
            return false;
        }
        let mut histogram = [0u32; 16];
        if self.out_slice_rows > 0 {
            histogram = core::mem::take(&mut self.histogram);
        } else {
            for &p in self.out.iter() {
                histogram[(((p & 3) << 2) | ((p >> 8) & 3)) as usize] += 1;
            }
        }
        self.stretch.update(&histogram);
        self.update_params();
        true
    }

    /// The pixel the kernels must produce at (u, v) from the raw frame `raw` (scalar reference).
    pub fn reference_pixel(&self, raw: &[u8], u: usize, v: usize, gain: u8) -> u16 {
        let b = self.bin;
        let g = |u: usize, v: usize| -> i32 {
            let mut sum = 0;
            for y in b * v..b * v + b {
                for x in b * u..b * u + b {
                    sum += raw[y * self.width + x] as i32;
                }
            }
            if b == 2 { (sum * 2048) >> 12 } else { 2 * sum }
        };
        let h = |u: usize, v: usize| -> (i32, i32, i32) {
            let n = |k: isize| g((u as isize + k) as usize, v);
            let (m2, m1, c, p1, p2) = (n(-2), n(-1), n(0), n(1), n(2));
            (-m2 - 2 * m1 + 2 * p1 + p2, m2 + 4 * m1 + 6 * c + 4 * p1 + p2, m1 + 2 * c + p1)
        };
        let hr: Vec<_> = (0..5).map(|k| h(u, v + k - 2)).collect();
        let dx = hr[0].0 + 4 * hr[1].0 + 6 * hr[2].0 + 4 * hr[3].0 + hr[4].0;
        let dy = -hr[0].1 - 2 * hr[1].1 + 2 * hr[3].1 + hr[4].1;
        let s = hr[1].2 + 2 * hr[2].2 + hr[3].2;
        let p = &self.params.0;
        let x = (s * gain as i32) >> 6;
        let level = (((x - p[6] as i32) * p[7] as i32) >> 12).clamp(0, 15);
        let lo = 4 * self.companding.encode(dx) + (level >> 2);
        let hi = 4 * self.companding.encode(dy) + (level & 3);
        (lo as u8 as u16) | ((hi as u8 as u16) << 8)
    }

    /// Compare the whole output with `reference_pixel` on the raw frame it was encoded from.
    /// Returns the number of mismatching pixels, logging the first few.
    pub fn check_against_reference(&self, raw: &[u8]) -> usize {
        let mut mismatches = 0;
        self.for_each_pixel(|u, v, i| {
            let expected = self.reference_pixel(raw, u, v, self.gain[i]);
            if self.out[i] != expected {
                if mismatches < 6 {
                    log::error!(
                        "ring encoder mismatch at ({u}, {v}): {:?} instead of {:?}",
                        decode(self.out[i]),
                        decode(expected)
                    );
                }
                mismatches += 1;
            }
        });
        mismatches
    }

    /// Sliced mode: compare output slice `j` (just completed) with `reference_pixel` on the raw
    /// frame. Returns the number of mismatching pixels, logging the first few.
    pub fn check_out_slice_against_reference(&self, raw: &[u8], j: usize) -> usize {
        let r = self.out_slice_rows;
        let out = self.out_slice(j);
        let mut i = 0;
        let mut mismatches = 0;
        for v in (j * r).max(self.v0)..((j + 1) * r).min(self.v0 + self.rows.len()) {
            for s in self.rows[v - self.v0].spans() {
                for u in s.u0 as usize..(s.u0 + s.len) as usize {
                    let expected = self.reference_pixel(raw, u, v, self.gain[0]);
                    if out[i] != expected {
                        if mismatches < 6 {
                            log::error!("ring encoder mismatch at ({u}, {v}), slice {j}: {:?} instead of {:?}", decode(out[i]), decode(expected));
                        }
                        mismatches += 1;
                    }
                    i += 1;
                }
            }
        }
        mismatches
    }

    /// Height of the raw frames.
    pub fn height(&self) -> usize {
        self.height
    }
}
