//! Cell rays, core-0 part: radial search over the cell pass output (edgel map + block black
//! counts), floor points, dohyo circle (known radius) by RANSAC + weighted Gauss-Newton (or from
//! a prior centre, e.g. the last frame's) and obstacle spans.
//!
//! The spec is `tools/cellraysref.py` (its module doc describes the steps): the search decisions
//! (hit kind and cell of every ray) must match it exactly; radii, the fit and the spans are f32
//! here vs f64 there (close, not bit for bit). Tables are generated into `cellrays_tables.rs`
//! by `tools/cellraysref.py export`. The fit and spans mirror `../radial-processing`'s
//! `radial_fit.rs`.

#[path = "cellrays_tables.rs"]
pub mod tables;
pub use tables::*;

pub const NO_HIT: u8 = 0;
pub const HIT_EDGEL: u8 = 1;
pub const HIT_CELL: u8 = 2;
pub const CONTACT: u8 = 3;
pub const MAX_SPANS: usize = 32;

/// First event of a ray.
#[derive(Clone, Copy, Default)]
pub struct Hit {
    pub kind: u8,
    /// Cell: j * KSTRIDE + i.
    #[allow(dead_code)]
    pub k: u16,
    /// Image radius (px) where the floor ends.
    pub r: f32,
}

#[derive(Clone, Copy, Default)]
pub struct Point {
    pub x: f32,
    pub y: f32,
    pub sig: f32,
    pub tol: f32,
    /// Gauss-Newton weight 1 / sig^2.
    pub w: f32,
    /// |dist - R| < tol  <=>  lo2 < dist^2 < hi2.
    pub lo2: f32,
    pub hi2: f32,
    pub ray: u16,
    pub inlier: bool,
}

#[derive(Clone, Copy, Default, Debug)]
pub struct Span {
    pub a0: u16,
    pub a1: u16,
    #[allow(dead_code)]
    pub n: u16,
    pub nearest: f32,
}

/// Results (and scratch) of one frame; ~12 KB: keep it boxed or static.
pub struct Interp {
    pub hits: [Hit; N],
    pub pts: [Point; N],
    pub npts: usize,
    pub contact: [u16; N],
    pub ncontact: usize,
    pub centre: Option<(f32, f32)>,
    pub inliers: usize,
    /// RANSAC ran (no prior, or the prior failed).
    pub ransac: bool,
    pub spans: [Span; MAX_SPANS],
    pub nspans: usize,
    near: [f32; N],
}

impl Interp {
    #[allow(dead_code)]
    pub const fn new() -> Self {
        Self {
            hits: [Hit { kind: 0, k: 0, r: 0.0 }; N],
            pts: [Point { x: 0.0, y: 0.0, sig: 0.0, tol: 0.0, w: 0.0, lo2: 0.0, hi2: 0.0, ray: 0, inlier: false }; N],
            npts: 0,
            contact: [0; N],
            ncontact: 0,
            centre: None,
            inliers: 0,
            ransac: false,
            spans: [Span { a0: 0, a1: 0, n: 0, nearest: 0.0 }; MAX_SPANS],
            nspans: 0,
            near: [-1.0; N],
        }
    }
}

/// The F extension's square root (libm's is software).
#[inline(always)]
fn sqrt(x: f32) -> f32 {
    let r: f32;
    unsafe { core::arch::asm!("fsqrt.s {0}, {1}", out(freg) r, in(freg) x, options(pure, nomem, nostack)) };
    r
}

#[inline]
fn xorshift(mut x: u32) -> u32 {
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    x
}

#[inline(always)]
fn radius(a: usize, k: usize, ang: usize, d: f32) -> f32 {
    let (i, j) = ((k % KSTRIDE) as i32, (k / KSTRIDE) as i32);
    let (nx, ny) = (NX[ang], NY[ang]);
    (((4 * i - 220) as f32) * nx + ((4 * j - 196) as f32) * ny + d) / (nx * UX[a] + ny * UY[a])
}

/// Step 1-2 of the spec: the first event of every ray. `em`: edgel map (stride ES, BH - 1 rows),
/// `cm`: block black counts (stride CS, BH rows).
pub fn search(em: &[u8], cm: &[u8], hits: &mut [Hit; N]) {
    assert!(em.len() >= ES * EM_ROWS && cm.len() >= CS * (EM_ROWS + 1));
    for a in 0..N {
        let (o0, o1) = (OFF[a] as usize, OFF[a + 1] as usize);
        let inward = INWARD[a] as u32;
        let mut hit = Hit::default();
        let (mut prev_k, mut prev_n) = (0usize, 0u32);
        for idx in o0..o1 {
            // SAFETY: the LUT holds cells (i, j) with i < ES - 1, j < EM_ROWS (checked by the
            // export), inside both maps (asserted above).
            let (k, e, n) = unsafe {
                let k = *LUT.get_unchecked(idx) as usize;
                let (i, j) = (k % KSTRIDE, k / KSTRIDE);
                let e = *em.get_unchecked(j * ES + i) as u32;
                let c = cm.as_ptr().add(j * CS + i);
                let n = *c as u32 + *c.add(1) as u32 + *c.add(CS) as u32 + *c.add(CS + 1) as u32;
                (k, e, n)
            };
            if e != 0 && (inward >> (e & 15)) & 1 != 0 {
                let ang = (e & 15) as usize;
                let d = FINE[ang][n as usize] as f32 * (1.0 / 16.0) - BIAS;
                hit = Hit { kind: HIT_EDGEL, k: k as u16, r: radius(a, k, ang, d) };
                break;
            }
            if n < FLOOR_MIN {
                if idx == o0 {
                    hit = Hit { kind: CONTACT, k: k as u16, r: 0.0 };
                } else {
                    let (k, n) = if prev_n.abs_diff(32) < n.abs_diff(32) { (prev_k, prev_n) } else { (k, n) };
                    let ang = RAY_ANG[a] as usize;
                    let d = FINE[ang][n as usize] as f32 * (1.0 / 16.0);
                    hit = Hit { kind: HIT_CELL, k: k as u16, r: radius(a, k, ang, d) };
                }
                break;
            }
            (prev_k, prev_n) = (k, n);
        }
        hits[a] = hit;
    }
}

/// The whole core-0 pass of one frame.
#[allow(dead_code)]
pub fn interpret(em: &[u8], cm: &[u8], prior: Option<(f32, f32)>, it: &mut Interp) {
    search(em, cm, &mut it.hits);
    fit(prior, it);
}

/// Floor points, circle, spans from `it.hits`.
pub fn fit(prior: Option<(f32, f32)>, it: &mut Interp) {
    floor_points(it);
    let mut c = prior.and_then(|p| refine(it, p));
    it.ransac = c.is_none();
    if c.is_none() {
        c = ransac(it).and_then(|p| refine(it, p));
    }
    it.centre = c;
    spans(it);
}

fn floor_points(it: &mut Interp) {
    it.npts = 0;
    it.ncontact = 0;
    let last = (DIST.len() - 2) as f32;
    for a in 0..N {
        let h = it.hits[a];
        if h.kind == CONTACT {
            it.contact[it.ncontact] = a as u16;
            it.ncontact += 1;
            continue;
        }
        if h.kind == NO_HIT || h.r >= R_MAX {
            continue;
        }
        let q = (h.r * DSUB as f32).clamp(0.0, last);
        let kk = q as usize;
        let (d0, d1) = (DIST[kk], DIST[kk + 1]);
        let d = d0 + (d1 - d0) * (q - kk as f32);
        let sig = SIGPX[(h.kind - 1) as usize] * (d1 - d0) * DSUB as f32;
        let tol = (3.0 * sig).max(6.0);
        let lo = (DOHYO_IN - tol).max(0.0);
        let hi = DOHYO_IN + tol;
        it.pts[it.npts] = Point {
            x: d * UX[a],
            y: -d * UY[a],
            sig,
            tol,
            w: 1.0 / (sig * sig),
            lo2: lo * lo,
            hi2: hi * hi,
            ray: a as u16,
            inlier: false,
        };
        it.npts += 1;
    }
}

fn ransac(it: &Interp) -> Option<(f32, f32)> {
    let n = it.npts;
    if n < MIN_INLIERS {
        return None;
    }
    let pts = &it.pts[..n];
    let r = DOHYO_IN;
    let mut x = SEED;
    let mut best = None;
    let mut best_score = -1i32;
    for _ in 0..RANSAC_ITERS {
        x = xorshift(x);
        let i = x as usize % n;
        x = xorshift(x);
        let j = x as usize % n;
        let (dx, dy) = (pts[j].x - pts[i].x, pts[j].y - pts[i].y);
        let l2 = dx * dx + dy * dy;
        if l2 < 400.0 || l2 >= 4.0 * r * r {
            continue;
        }
        let l = sqrt(l2);
        let h = sqrt(r * r - l2 / 4.0);
        let (mx, my) = ((pts[i].x + pts[j].x) / 2.0, (pts[i].y + pts[j].y) / 2.0);
        let (px, py) = (-dy / l, dx / l);
        for sgn in [1.0f32, -1.0] {
            let (cx, cy) = (mx + sgn * h * px, my + sgn * h * py);
            let mut score = 0i32;
            for p in pts.iter().step_by(SCORE_STRIDE) {
                let (vx, vy) = (p.x - cx, p.y - cy);
                let q = vx * vx + vy * vy;
                score += (q > p.lo2 && q < p.hi2) as i32;
            }
            if score > best_score {
                best_score = score;
                best = Some((cx, cy));
            }
        }
    }
    best
}

/// Gauss-Newton from `c`; marks the inliers; None if too few.
fn refine(it: &mut Interp, c: (f32, f32)) -> Option<(f32, f32)> {
    let n = it.npts;
    if n < MIN_INLIERS {
        return None;
    }
    let r = DOHYO_IN;
    let (mut cx, mut cy) = c;
    for _ in 0..GN_ITERS {
        let (mut a11, mut a12, mut a22, mut b1, mut b2) = (0.0f32, 0.0f32, 0.0f32, 0.0f32, 0.0f32);
        for p in &it.pts[..n] {
            let (vx, vy) = (p.x - cx, p.y - cy);
            let nn = sqrt(vx * vx + vy * vy);
            let e = nn - r;
            if e.abs() >= p.tol || nn == 0.0 {
                continue;
            }
            let w = p.w;
            let inv = 1.0 / nn;
            let (jx, jy) = (-vx * inv, -vy * inv);
            a11 += w * jx * jx;
            a12 += w * jx * jy;
            a22 += w * jy * jy;
            b1 += w * jx * e;
            b2 += w * jy * e;
        }
        let det = a11 * a22 - a12 * a12;
        if det <= 0.0 {
            break;
        }
        let (sx, sy) = ((a22 * b1 - a12 * b2) / det, (a11 * b2 - a12 * b1) / det);
        cx -= sx;
        cy -= sy;
        if sx * sx + sy * sy < GN_EPS * GN_EPS {
            break;
        }
    }
    let mut k = 0;
    for p in &mut it.pts[..n] {
        let (vx, vy) = (p.x - cx, p.y - cy);
        let q = vx * vx + vy * vy;
        p.inlier = q > p.lo2 && q < p.hi2;
        k += p.inlier as usize;
    }
    it.inliers = k;
    (k >= MIN_INLIERS).then_some((cx, cy))
}

fn spans(it: &mut Interp) {
    it.nspans = 0;
    let Some((cx, cy)) = it.centre else { return };
    let r = DOHYO_IN;
    for v in it.near.iter_mut() {
        *v = -1.0;
    }
    let cc = cx * cx + cy * cy - r * r;
    for p in &it.pts[..it.npts] {
        if p.inlier {
            continue;
        }
        let a = p.ray as usize;
        let b = UX[a] * cx - UY[a] * cy;
        let disc = b * b - cc;
        let d = sqrt(p.x * p.x + p.y * p.y);
        if disc >= 0.0 && d < b + sqrt(disc) - (3.0 * p.sig).max(10.0) {
            it.near[a] = d;
        }
    }
    for &a in &it.contact[..it.ncontact] {
        let a = a as usize;
        let d0 = CONTACT_D[a];
        let (x0, y0) = (d0 * UX[a] - cx, -d0 * UY[a] - cy);
        if sqrt(x0 * x0 + y0 * y0) < r {
            it.near[a] = d0;
        }
    }
    let on = |a: usize| it.near[a] >= 0.0;
    let m = (0..N).filter(|&a| on(a)).count();
    if m == 0 {
        return;
    }
    // A ray after a gap of more than SPAN_GAP off rays (circular), if any.
    let mut start = None;
    let (mut prev, mut first) = (usize::MAX, usize::MAX);
    for a in 0..N {
        if on(a) {
            if first == usize::MAX {
                first = a;
            }
            if prev != usize::MAX && a - prev > SPAN_GAP + 1 && start.is_none() {
                start = Some(a);
            }
            prev = a;
        }
    }
    if start.is_none() && (first + N - prev) % N > SPAN_GAP + 1 {
        start = Some(first);
    }
    let Some(s) = start else {
        let nearest = (0..N).filter(|&a| on(a)).map(|a| it.near[a]).fold(f32::INFINITY, f32::min);
        it.spans[0] = Span { a0: first as u16, a1: prev as u16, n: m as u16, nearest };
        it.nspans = 1;
        return;
    };
    let (mut a0, mut last, mut cnt, mut nearest) = (s, s, 1u16, it.near[s]);
    for t in 1..N {
        let a = (s + t) % N;
        if !on(a) {
            continue;
        }
        if (a + N - last) % N <= SPAN_GAP + 1 {
            cnt += 1;
            nearest = nearest.min(it.near[a]);
        } else {
            if cnt as usize >= SPAN_MIN && it.nspans < MAX_SPANS {
                it.spans[it.nspans] = Span { a0: a0 as u16, a1: last as u16, n: cnt, nearest };
                it.nspans += 1;
            }
            (a0, cnt, nearest) = (a, 1, it.near[a]);
        }
        last = a;
    }
    if cnt as usize >= SPAN_MIN && it.nspans < MAX_SPANS {
        it.spans[it.nspans] = Span { a0: a0 as u16, a1: last as u16, n: cnt, nearest };
        it.nspans += 1;
    }
}
