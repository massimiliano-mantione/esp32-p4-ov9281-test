//! Radial processing, core-0 part (f32): the floor end of every ray -> floor points (robot frame
//! mm, x right, y forwards), the dohyo circle (known radius DOHYO_IN) by RANSAC + weighted
//! Gauss-Newton (or Gauss-Newton alone from a prior centre, e.g. the last frame's), and the
//! obstacle spans: rays whose floor ends well inside the circle, or that start on non-floor
//! inside it. Mirrors `interpret` in `tools/radialref.py` (close, not bit for bit: f32 vs f64).

use crate::radial::{RayRuns, BLACK, COS, DIST, DOHYO_IN, DSUB, GN_ITERS, MIN_INLIERS, N, RANSAC_ITERS, SCORE_STRIDE, SEED, SIG, SIN, SPAN_GAP, SPAN_MIN, START};

pub const MAX_SPANS: usize = 32;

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
    pub n: u16,
    pub nearest: f32,
}

/// Results (and scratch) of one frame; big: keep it boxed or static.
pub struct Interp {
    pub pts: [Point; N],
    pub npts: usize,
    pub contact: [u16; N],
    pub ncontact: usize,
    /// Not valid as all-zero bytes: write it before use when building an Interp in place.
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
fn interp(tab: &[f32], q: f32) -> f32 {
    let f = (q * DSUB as f32).clamp(0.0, (tab.len() - 2) as f32);
    let k = f as usize;
    tab[k] + (tab[k + 1] - tab[k]) * (f - k as f32)
}

#[inline]
fn xorshift(mut x: u32) -> u32 {
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    x
}

/// The whole interpretation of one frame's runs.
pub fn interpret(runs: &[RayRuns; N], prior: Option<(f32, f32)>, it: &mut Interp) {
    floor_points(runs, it);
    let mut c = prior.and_then(|p| refine(it, p));
    it.ransac = c.is_none();
    if c.is_none() {
        c = ransac(it).and_then(|p| refine(it, p));
    }
    it.centre = c;
    spans(it);
}

fn floor_points(runs: &[RayRuns; N], it: &mut Interp) {
    it.npts = 0;
    it.ncontact = 0;
    for (a, rr) in runs.iter().enumerate() {
        let n = rr.count();
        if n == 0 {
            continue;
        }
        if rr.kind[0] != BLACK {
            it.contact[it.ncontact] = a as u16;
            it.ncontact += 1;
            continue;
        }
        if n < 2 {
            continue;
        }
        let q = START[a] as f32 + rr.pos[1] as f32 * (1.0 / 256.0);
        let (d, sig) = (interp(&DIST, q), interp(&SIG, q));
        let tol = (3.0 * sig).max(6.0);
        let lo = (DOHYO_IN - tol).max(0.0);
        let hi = DOHYO_IN + tol;
        it.pts[it.npts] = Point {
            x: d * SIN[a],
            y: d * COS[a],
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
        cx -= (a22 * b1 - a12 * b2) / det;
        cy -= (a11 * b2 - a12 * b1) / det;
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
        let b = SIN[a] * cx + COS[a] * cy;
        let disc = b * b - cc;
        let d = sqrt(p.x * p.x + p.y * p.y);
        if disc >= 0.0 && d < b + sqrt(disc) - (3.0 * p.sig).max(10.0) {
            it.near[a] = d;
        }
    }
    for &a in &it.contact[..it.ncontact] {
        let a = a as usize;
        let d0 = DIST[START[a] as usize * DSUB];
        let (x0, y0) = (d0 * SIN[a] - cx, d0 * COS[a] - cy);
        if sqrt(x0 * x0 + y0 * y0) < r {
            it.near[a] = d0;
        }
    }
    // The rays that are on, as in the spec: one span if no gap is wider than SPAN_GAP.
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
    // Wrap-around gap from the last on ray to the first.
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
