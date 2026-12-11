#!/usr/bin/env python3
"""Radial processing: the integer spec for the board (bit-exact for the camera-core part).

Data flow (camera core, per frame, racing the beam):
  1. Area resampling. Every ring pixel belongs to one polar cell (radius index i, ray a: the
     geometry of radial.py). Samples are stored COMPACT and RAY-MAJOR: ray a occupies
     [OFF[a], OFF[a] + LEN[a]) and sample k of it is radius index START[a] + k. The LUT holds,
     per pixel of each row span (SPANS, raster order), its sample index; per pixel the board does
     SUMS[d] += px + ONE (ONE = 4096: the count rides in bits 12..15, the sum in bits 0..11).
     EXTRAS: the few cells no pixel centre falls in take their nearest pixel (also added).
     Each group of 16 rays starts at a multiple of 16 samples (GSTART; padding samples stay 0).
  2. When the last slice a 16-ray GROUP needs is in (READY[g]), its samples are normalised
     (`normalize`: v = ((2 t + c) Q[c]) >> 15 with t = s & 0xFFF, c = s >> 12), written to OUT
     (u8, same compact layout) and SUMS reset to 0. Then each ray of the group is split into
     runs (`ray_runs`) with the group's floor level F4 = lv[g-1] + 2 lv[g] + lv[g+1] (quarter
     DN, circular).
  3. The levels (`floor_stats` + `next_levels`: from the published samples, on core 0) feed a
     later frame.
Output per ray: up to MAX_RUNS runs, each (kind, pos): kind 0 floor, 1 not floor, 2 white;
pos = start in 1/256 sample, relative to the ray's first sample. NRUNS[a] = runs (capped);
a ray with more runs than MAX_RUNS sets bit 7 of NRUNS.

Core 0 (float, `interpret`): floor ends -> floor mm, dohyo circle by RANSAC (deterministic
xorshift32, subsampled scoring) + weighted Gauss-Newton, obstacle spans. The board's f32 version
is expected to agree closely, not bit for bit.

Usage:
  radialref.py run <png>...      levels from a first pass, then the spec; fit vs truth
  radialref.py export            src/radial_tables.rs, scratchpad/vectors/radial_lut.bin and
                                 the board vectors scratchpad/vectors/radial_<name>.{raw,exp}
  radialref.py compare <png>...  spec vs the float prototype (radial.py)
"""

import argparse
import math
import os
import struct
import sys

import numpy as np
from PIL import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import radial as R  # noqa: E402

ONE = 4096
SECTOR = 16
FLOOR_NEAR = 10
SH_BINS = 2 * FLOOR_NEAR + 1
MIN_SECTOR = 8
STATS_STEP = 4
ENTER, LEAVE, WHITE_LEAD = R.ENTER, R.LEAVE, R.WHITE_LEAD
MAX_RUNS = 8
INIT_PEAK = 20
BLACK, NOTBLACK, WHITE = 0, 1, 2

# Core 0
DOHYO_IN = R.DOHYO_IN
RANSAC_ITERS = 64
SCORE_STRIDE = 4
GN_ITERS = 6
MIN_INLIERS = 24
SPAN_GAP = 2
SPAN_MIN = 3
DSUB = 8  # distance table steps per sample
SEED = 0x2545F491

VEC_FRAMES = ["synth/centre_opp_f00", "synth/edge_opp_contact_f00", "synth/far_opp_f00", "dump11a_f00"]


class Tables:
    def __init__(self):
        g = R.Geo()
        self.g = g
        n, nr = g.n, g.nr
        self.n, self.nr, self.r0 = n, nr, g.r0
        self.start = g.start.astype(int)
        self.len = (nr - self.start).astype(int)
        self.ng = n // SECTOR
        # compact, ray-major; each group of SECTOR rays starts at a multiple of 16 samples (the
        # PIE normalisation works on 16 samples at a time; padding samples stay 0)
        self.off = np.zeros(n, int)
        o = 0
        for gg in range(self.ng):
            for aa in range(gg * SECTOR, gg * SECTOR + SECTOR):
                self.off[aa] = o
                o += self.len[aa]
            o = -(-o // 16) * 16
        self.total = o
        self.gstart = np.array([self.off[gg * SECTOR] for gg in range(self.ng)] + [o])
        self.valid = np.zeros(o, bool)
        for aa in range(n):
            self.valid[self.off[aa]:self.off[aa] + self.len[aa]] = True
        # area LUT: every ring pixel -> (radius index, ray)
        ys, xs = np.mgrid[0:R.H, 0:R.W]
        dx, dy = xs - g.cx, ys - g.cy
        r = np.hypot(dx, dy)
        phi = np.mod(np.arctan2(dx, -dy), 2 * math.pi)
        a = np.mod(np.round(phi / (2 * math.pi) * n).astype(int), n)
        i = np.round(r - g.r0).astype(int)
        ok = (i >= 0) & (i < nr)
        ok[ok] &= i[ok] >= self.start[a[ok]]
        comp = np.where(ok, self.off[a] + i - self.start[a], -1)
        src = np.nonzero(ok.ravel())[0]  # raster order
        self.lut = comp.ravel()[src].astype(np.uint16)
        sy, sx = src // R.W, src % R.W
        # spans: consecutive x on one row
        brk = np.nonzero((np.diff(sy) != 0) | (np.diff(sx) != 1))[0] + 1
        starts = np.concatenate([[0], brk])
        ends = np.concatenate([brk, [len(src)]])
        self.spans = [(int(sy[s]), int(sx[s]), int(e - s), int(s)) for s, e in zip(starts, ends)]
        cnt = np.bincount(self.lut, minlength=self.total)
        # extras: empty cells take the nearest pixel
        self.extras = []
        for aa in range(n):
            for k in range(self.len[aa]):
                d = self.off[aa] + k
                if cnt[d] == 0:
                    x, y = g.xy(g.r0 + self.start[aa] + k, aa)
                    self.extras.append((int(round(y)), int(round(x)), int(d)))
        self.extras.sort()
        # rows per sample -> ready slice per group
        last = np.full(self.total, -1)
        np.maximum.at(last, self.lut.astype(int), sy)
        for y, x, d in self.extras:
            last[d] = max(last[d], y)
        assert (last[self.valid] >= 0).all()
        self.ready = np.array([last[self.gstart[gg]:self.gstart[gg + 1]].max() // R.SLICE_ROWS
                               for gg in range(self.ng)])
        self.maxcount = int(np.bincount(self.lut, minlength=self.total).max())
        assert self.maxcount <= 4
        # core 0: floor distance and its sigma per 1/DSUB sample of radius index
        rr = g.r0 + np.arange(nr * DSUB + 1) / DSUB
        th = rr / g.ppr
        self.dist = R.HEIGHT * np.tan(th)
        self.sig = 0.3 * R.HEIGHT / np.cos(th) ** 2 / g.ppr
        self.sin = np.sin(g.phi)
        self.cos = np.cos(g.phi)


# --- camera core -----------------------------------------------------------------------------

class Levels:
    def __init__(self, peak=INIT_PEAK, ng=32):
        self.peak = peak
        self.lv = [peak] * ng


def resample(img, T):
    """Compact u8 samples (the normalised OUT) and the raw sums (for checks)."""
    flat = img.ravel().astype(np.int64)
    sums = np.zeros(T.total, np.int64)
    ys, xs = [], []
    src = []
    for y, x, ln, o in T.spans:
        src.append(np.arange(y * R.W + x, y * R.W + x + ln))
    src = np.concatenate(src)
    np.add.at(sums, T.lut.astype(np.int64), flat[src] + ONE)
    for y, x, d in T.extras:
        sums[d] += int(flat[y * R.W + x]) + ONE
    c = sums >> 12
    assert (c[T.valid] >= 1).all() and (c <= 4).all()
    v = normalize(sums)
    return v.astype(np.uint8), sums


Q = [16384, 16384, 8192, 5462, 4096]  # by count (0 = padding, as 1)


def normalize(s):
    """v = ((2 t + c) Q[c]) >> 15, t = s & 0xFFF, c = s >> 12 (0 counts as 1): about t / c
    rounded, in the form the PIE kernel computes it (masks s < 0x2000/0x3000/0x4000)."""
    c = np.maximum(s >> 12, 1)
    return ((2 * (s & 0xFFF) + c) * np.array(Q, np.int64)[c]) >> 15


def ray_runs(s, F4):
    """s: the ray's samples (ints), F4: floor level in quarter DN -> list of (kind, pos/256)."""
    m = len(s)
    enter4, leave4, mid4 = F4 + 4 * ENTER, F4 + 4 * LEAVE, F4 + 2 * (ENTER + LEAVE)
    state = BLACK if 4 * s[0] < mid4 else NOTBLACK
    first = state
    bounds = [0]
    for i in range(1, m):
        if state == BLACK and 4 * s[i] >= enter4:
            state = NOTBLACK
            bounds.append(i)
        elif state == NOTBLACK and 4 * s[i] < leave4:
            state = BLACK
            bounds.append(i)
    bounds.append(m)
    runs = []
    state = first
    for k in range(len(bounds) - 1):
        i0, i1 = bounds[k], bounds[k + 1]
        kind = state
        pk = max(s[i0:min(i0 + 3, i1)])
        if state == NOTBLACK and 4 * pk >= F4 + 4 * WHITE_LEAD:
            kind = WHITE
        pos = i0 * 256
        if i0 > 0:
            up = state != BLACK
            L4 = (F4 + 4 * pk) >> 1 if up else (F4 + 4 * s[i0 - 1]) >> 1
            j = i0
            while j > i0 - 3 and j > 0 and ((4 * s[j - 1] >= L4) if up else (4 * s[j - 1] < L4)):
                j -= 1
            if j > 0:
                a4, b4 = 4 * s[j - 1], 4 * s[j]
                frac = ((L4 - a4) * 256) // (b4 - a4) if b4 != a4 else 128
                # the search may stop (3 samples back) before the crossing: keep it in the gap
                pos = (j - 1) * 256 + min(max(frac, 0), 256)
        runs.append((kind, pos))
        state = NOTBLACK if state == BLACK else BLACK
    return runs


def frame(img, T, lev):
    """The camera core's whole frame -> (out, runs per ray, next Levels)."""
    out, _ = resample(img, T)
    runs = []
    for a in range(T.n):
        gg = a // SECTOR
        F4 = lev.lv[(gg - 1) % T.ng] + 2 * lev.lv[gg] + lev.lv[(gg + 1) % T.ng]
        s = [int(x) for x in out[T.off[a]:T.off[a] + T.len[a]]]
        runs.append(ray_runs(s, F4))
    return out, runs, next_levels(*floor_stats(out, T, lev), lev, T.ng)


def floor_stats(out, T, lev):
    """Histogram of every STATS_STEP-th sample of each ray and, per group, the histogram of those
    within FLOOR_NEAR of the levels' peak (core 0 computes them from the published samples)."""
    take = np.zeros(T.total, bool)
    for a in range(T.n):
        take[T.off[a]:T.off[a] + T.len[a]:STATS_STEP] = True
    hist = np.bincount(out[take], minlength=256)
    sh = np.zeros((T.ng, SH_BINS), int)
    for gg in range(T.ng):
        seg = out[T.gstart[gg]:T.gstart[gg + 1]][take[T.gstart[gg]:T.gstart[gg + 1]]]
        v = seg.astype(int) - lev.peak + FLOOR_NEAR
        v = v[(v >= 0) & (v < SH_BINS)]
        sh[gg] = np.bincount(v, minlength=SH_BINS)
    return hist, sh


def next_levels(hist, sh, lev, ng):
    h = [int(x) for x in hist]
    best, peak = -1, 0
    for k in range(128):
        s5 = sum(h[j] for j in range(k - 2, k + 3) if 0 <= j < 256)
        if s5 > best:
            best, peak = s5, k
    nl = Levels(peak, ng)
    for gg in range(ng):
        cnt = int(sh[gg].sum())
        if cnt >= MIN_SECTOR:
            rank = (cnt - 1) // 2
            acc = 0
            for b in range(SH_BINS):
                acc += int(sh[gg][b])
                if acc > rank:
                    nl.lv[gg] = lev.peak - FLOOR_NEAR + b
                    break
        else:
            nl.lv[gg] = peak
    return nl


# --- core 0 ----------------------------------------------------------------------------------

def xorshift(x):
    x ^= (x << 13) & 0xFFFFFFFF
    x ^= x >> 17
    x ^= (x << 5) & 0xFFFFFFFF
    return x & 0xFFFFFFFF


def interp(tab, q):
    """tab at radius index q (float, in samples)."""
    f = q * DSUB
    k = int(f)
    return tab[k] + (tab[k + 1] - tab[k]) * (f - k)


def floor_points(runs, T):
    pts, contact = [], []
    for a, rr in enumerate(runs):
        if not rr:
            continue
        if rr[0][0] != BLACK:
            contact.append(a)
            continue
        if len(rr) < 2:
            continue
        q = T.start[a] + rr[1][1] / 256
        d, sg = interp(T.dist, q), interp(T.sig, q)
        pts.append((d * T.sin[a], d * T.cos[a], sg, a))
    return pts, contact


def fit_circle(pts, prior=None, R_=DOHYO_IN):
    """-> (centre or None, inlier flags)"""
    n = len(pts)
    if n < MIN_INLIERS:
        return None, [False] * n
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    tol = [max(3 * p[2], 6.0) for p in pts]

    # |dist - R| < tol  <=>  lo2 < dist^2 < hi2 (no square root while scoring)
    lo2 = [max(R_ - tl, 0.0) ** 2 for tl in tol]
    hi2 = [(R_ + tl) ** 2 for tl in tol]

    def score(cx, cy, stride):
        c = 0
        for k in range(0, n, stride):
            q = (xs[k] - cx) ** 2 + (ys[k] - cy) ** 2
            c += lo2[k] < q < hi2[k]
        return c

    if prior is None:
        x = SEED
        best, bs = None, -1
        for _ in range(RANSAC_ITERS):
            x = xorshift(x)
            i = x % n
            x = xorshift(x)
            j = x % n
            dx, dy = xs[j] - xs[i], ys[j] - ys[i]
            L2 = dx * dx + dy * dy
            if L2 < 400 or L2 >= 4 * R_ * R_:
                continue
            L = math.sqrt(L2)
            h = math.sqrt(R_ * R_ - L2 / 4)
            mx, my = (xs[i] + xs[j]) / 2, (ys[i] + ys[j]) / 2
            px, py = -dy / L, dx / L
            for sgn in (1, -1):
                cx, cy = mx + sgn * h * px, my + sgn * h * py
                s = score(cx, cy, SCORE_STRIDE)
                if s > bs:
                    best, bs = (cx, cy), s
        if best is None:
            return None, [False] * n
        cx, cy = best
    else:
        cx, cy = prior
    for _ in range(GN_ITERS):
        a11 = a12 = a22 = b1 = b2 = 0.0
        for k in range(n):
            vx, vy = xs[k] - cx, ys[k] - cy
            nn = math.hypot(vx, vy)
            e = nn - R_
            if abs(e) >= tol[k] or nn == 0:
                continue
            w = 1 / (pts[k][2] ** 2)
            jx, jy = -vx / nn, -vy / nn
            a11 += w * jx * jx
            a12 += w * jx * jy
            a22 += w * jy * jy
            b1 += w * jx * e
            b2 += w * jy * e
        det = a11 * a22 - a12 * a12
        if det <= 0:
            break
        cx -= (a22 * b1 - a12 * b2) / det
        cy -= (a11 * b2 - a12 * b1) / det
    inl = [abs(math.hypot(xs[k] - cx, ys[k] - cy) - R_) < tol[k] for k in range(n)]
    if sum(inl) < MIN_INLIERS:
        return None, inl
    return (cx, cy), inl


def spans(pts, inl, centre, contact, T, R_=DOHYO_IN):
    near = {}
    if centre is not None:
        cx, cy = centre
        cc = cx * cx + cy * cy - R_ * R_
        for (x, y, sg, a), ok in zip(pts, inl):
            if ok:
                continue
            b = T.sin[a] * cx + T.cos[a] * cy
            disc = b * b - cc
            d = math.hypot(x, y)
            if disc >= 0 and d < b + math.sqrt(disc) - max(3 * sg, 10.0):
                near[a] = d
        for a in contact:
            d0 = T.dist[T.start[a] * DSUB]
            x0, y0 = d0 * T.sin[a], d0 * T.cos[a]
            if math.hypot(x0 - cx, y0 - cy) < R_:
                near[a] = d0
    if not near:
        return []
    on = sorted(near)
    # start after a gap > SPAN_GAP (circular)
    m = len(on)
    gaps = [(on[(k + 1) % m] - on[k]) % T.n for k in range(m)]
    if m == T.n or max(gaps) <= SPAN_GAP + 1:
        return [(on[0], on[-1], m, min(near.values()))]
    k0 = (int(np.argmax([g > SPAN_GAP + 1 for g in gaps])) + 1) % m
    out, cur = [], [on[k0]]
    for t in range(1, m):
        a = on[(k0 + t) % m]
        if (a - cur[-1]) % T.n <= SPAN_GAP + 1:
            cur.append(a)
        else:
            out.append(cur)
            cur = [a]
    out.append(cur)
    return [(c[0], c[-1], len(c), min(near[a] for a in c)) for c in out if len(c) >= SPAN_MIN]


def interpret(runs, T, prior=None):
    pts, contact = floor_points(runs, T)
    centre, inl = fit_circle(pts, prior)
    return pts, centre, inl, spans(pts, inl, centre, contact, T)


# --- commands --------------------------------------------------------------------------------

def load(path):
    return np.array(Image.open(path).convert("L"))


def two_pass(img, T):
    _, _, lev = frame(img, T, Levels(ng=T.ng))
    out, runs, nxt = frame(img, T, lev)
    return lev, out, runs, nxt


def cmd_run(args):
    T = Tables()
    print(f"{T.n} rays, {T.total} samples, LUT {len(T.lut)} entries in {len(T.spans)} spans, "
          f"{len(T.extras)} extras, max count {T.maxcount}, groups ready at slices {list(T.ready)}")
    for p in args.png:
        img = load(p)
        lev, out, runs, nxt = two_pass(img, T)
        pts, centre, inl, sp = interpret(runs, T)
        nr = [len(r) for r in runs]
        line = (f"{os.path.basename(p)}: peak {lev.peak}, runs/ray {np.mean(nr):.2f} max {max(nr)}, "
                f"{len(pts)} floor ends")
        truth = R.truth_of(p)
        if centre is not None:
            line += f", dohyo centre {math.hypot(*centre):.0f} mm {math.degrees(math.atan2(*centre)):.1f} deg, {sum(inl)} inliers"
            if truth is not None:
                line += f", error {np.linalg.norm(np.array(centre) - truth['centre']):.1f} mm"
        else:
            line += ", no dohyo"
        for a0, a1, n, dmin in sp:
            mid = (a0 + ((a1 - a0) % T.n) / 2) % T.n
            line += f"\n  obstacle {R.deg(a0, T.n):.0f}..{R.deg(a1, T.n):.0f} (centre {R.deg(mid, T.n):.1f}) deg, {n} rays, nearest {dmin:.0f} mm"
        if truth is not None and "opp" in truth:
            o = truth["opp"]
            line += f"\n  truth opponent {math.degrees(math.atan2(o[0], o[1])):.1f} deg {math.hypot(*o):.0f} mm"
        print(line)


def cmd_compare(args):
    """Spec vs float prototype: samples (nearest integer) and floor ends."""
    T = Tables()
    g = T.g
    _, area = g.area_lut()[:2], None
    lut = g.area_lut()[:2]
    for p in args.png:
        img = load(p)
        P = g.resample(img, lut)
        out, _ = resample(img, T)
        ref = np.concatenate([P[T.start[a]:, a] for a in range(T.n)])
        d = out[T.valid].astype(float) - ref
        print(f"{os.path.basename(p)}: samples vs float: max |diff| {np.abs(d).max():.2f}, "
              f"mean {d.mean():+.3f}")


def fnv1a(b):
    h = 0x811C9DC5
    for x in b:
        h = ((h ^ x) * 0x01000193) & 0xFFFFFFFF
    return h


def rs_array(name, ty, vals, per=16):
    lines = [f"pub static {name}: [{ty}; {len(vals)}] = ["]
    for k in range(0, len(vals), per):
        lines.append("    " + ", ".join(str(v) for v in vals[k:k + per]) + ",")
    lines.append("];")
    return "\n".join(lines)


def rs_f32(name, vals, per=8):
    lines = [f"pub static {name}: [f32; {len(vals)}] = ["]
    for k in range(0, len(vals), per):
        lines.append("    " + ", ".join(f"{float(v):.7e}" for v in vals[k:k + per]) + ",")
    lines.append("];")
    return "\n".join(lines)


def cmd_export(args):
    T = Tables()
    here = os.path.dirname(os.path.abspath(__file__))
    root = os.path.dirname(here)
    vdir = os.path.join(root, "scratchpad", "vectors")
    os.makedirs(vdir, exist_ok=True)
    T.lut.astype("<u2").tofile(os.path.join(vdir, "radial_lut.bin"))
    src = [
        "// Generated by `tools/radialref.py export`: do not edit (the spec is tools/radialref.py).",
        "#![allow(dead_code)]",
        "",
        f"pub const W: usize = {R.W};",
        f"pub const H: usize = {R.H};",
        f"pub const N: usize = {T.n};",
        f"pub const NR: usize = {T.nr};",
        f"pub const R0: usize = {T.r0};",
        f"pub const NG: usize = {T.ng};",
        f"pub const SECTOR: usize = {SECTOR};",
        f"pub const TOTAL: usize = {T.total};",
        f"pub const LUT_LEN: usize = {len(T.lut)};",
        f"pub const SLICE_ROWS: usize = {R.SLICE_ROWS};",
        f"pub const ONE: u16 = {ONE};",
        f"pub const FLOOR_NEAR: i32 = {FLOOR_NEAR};",
        f"pub const SH_BINS: usize = {SH_BINS};",
        f"pub const MIN_SECTOR: u32 = {MIN_SECTOR};",
        f"pub const STATS_STEP: usize = {STATS_STEP};",
        f"pub const ENTER: i32 = {ENTER};",
        f"pub const LEAVE: i32 = {LEAVE};",
        f"pub const WHITE_LEAD: i32 = {WHITE_LEAD};",
        f"pub const MAX_RUNS: usize = {MAX_RUNS};",
        f"pub const INIT_PEAK: i32 = {INIT_PEAK};",
        f"pub const DSUB: usize = {DSUB};",
        f"pub const DOHYO_IN: f32 = {DOHYO_IN};",
        f"pub const RANSAC_ITERS: u32 = {RANSAC_ITERS};",
        f"pub const SCORE_STRIDE: usize = {SCORE_STRIDE};",
        f"pub const GN_ITERS: u32 = {GN_ITERS};",
        f"pub const MIN_INLIERS: usize = {MIN_INLIERS};",
        f"pub const SPAN_GAP: usize = {SPAN_GAP};",
        f"pub const SPAN_MIN: usize = {SPAN_MIN};",
        f"pub const SEED: u32 = 0x{SEED:08X};",
        "",
        "/// First radius index of each ray (relative to R0).",
        rs_array("START", "u8", list(T.start)),
        "/// Samples per ray.",
        rs_array("LEN", "u8", list(T.len)),
        "/// First sample of each ray in the compact layout.",
        rs_array("OFF", "u16", list(T.off)),
        "/// Slice after which each 16-ray group is complete.",
        rs_array("READY", "u8", list(T.ready)),
        "/// Normalisation factor by count (0 = padding, as 1).",
        rs_array("Q", "u32", Q),
        "/// First sample of each group (and the end): multiples of 16.",
        rs_array("GSTART", "u16", list(T.gstart)),
        "/// Row spans of ring pixels, raster order: (row, first column, length, first LUT entry).",
        f"pub static SPANS: [(u16, u16, u16, u32); {len(T.spans)}] = [",
    ]
    for y, x, ln, o in T.spans:
        src.append(f"    ({y}, {x}, {ln}, {o}),")
    src.append("];")
    # first span of each slice
    first = []
    k = 0
    for s in range(R.H // R.SLICE_ROWS + 1):
        while k < len(T.spans) and T.spans[k][0] < s * R.SLICE_ROWS:
            k += 1
        first.append(k)
    src.append("/// First span of each slice (and the end).")
    src.append(rs_array("SLICE_SPANS", "u16", first))
    src.append("/// Cells no pixel centre falls in: (row, column, sample) of their nearest pixel, by row.")
    src.append(f"pub static EXTRAS: [(u16, u16, u16); {len(T.extras)}] = [")
    for y, x, d in T.extras:
        src.append(f"    ({y}, {x}, {d}),")
    src.append("];")
    src.append("/// Floor distance (mm) and its 0.3-sample sigma (mm) per 1/DSUB radius index.")
    src.append(rs_f32("DIST", T.dist))
    src.append(rs_f32("SIG", T.sig))
    src.append("/// Ray directions: floor x (right) = d SIN, y (forwards) = d COS.")
    src.append(rs_f32("SIN", T.sin))
    src.append(rs_f32("COS", T.cos))
    with open(os.path.join(root, "src", "radial_tables.rs"), "w") as f:
        f.write("\n".join(src) + "\n")
    # vectors
    for name in VEC_FRAMES:
        img = load(os.path.join(root, "testdata", name + ".png"))
        lev, out, runs, nxt = two_pass(img, T)
        base = os.path.basename(name)
        img.astype(np.uint8).tofile(os.path.join(vdir, f"radial_{base}.raw"))
        pts, centre, inl, sp = interpret(runs, T)
        b = bytearray()
        b += struct.pack("<4I", 0x31444152, T.n, T.total, len(sp))  # "RAD1"
        b += struct.pack("<i", lev.peak) + bytes(np.array(lev.lv, np.int8).tobytes())
        b += struct.pack("<i", nxt.peak) + bytes(np.array(nxt.lv, np.int8).tobytes())
        b += out.tobytes()
        for rr in runs:
            nrun = min(len(rr), MAX_RUNS) | (0x80 if len(rr) > MAX_RUNS else 0)
            kinds = [k for k, _ in rr[:MAX_RUNS]] + [0] * (MAX_RUNS - min(len(rr), MAX_RUNS))
            poss = [p for _, p in rr[:MAX_RUNS]] + [0] * (MAX_RUNS - min(len(rr), MAX_RUNS))
            b += bytes([nrun]) + bytes(kinds) + struct.pack(f"<{MAX_RUNS}H", *poss)
        cx, cy = centre if centre is not None else (float("nan"), float("nan"))
        b += struct.pack("<2fII", cx, cy, sum(inl), len(pts))
        for a0, a1, n, dmin in sp:
            b += struct.pack("<3If", a0, a1, n, dmin)
        with open(os.path.join(vdir, f"radial_{base}.exp"), "wb") as f:
            f.write(b)
        print(f"{base}: peak {lev.peak} -> {nxt.peak}, centre {cx:.1f},{cy:.1f}, {len(sp)} spans")
    print(f"wrote src/radial_tables.rs, {len(T.lut) * 2} B of LUT, {len(VEC_FRAMES)} vectors")


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("png", nargs="+")
    r.set_defaults(fn=cmd_run)
    c = sub.add_parser("compare")
    c.add_argument("png", nargs="+")
    c.set_defaults(fn=cmd_compare)
    e = sub.add_parser("export")
    e.set_defaults(fn=cmd_export)
    args = ap.parse_args()
    args.fn(args)


if __name__ == "__main__":
    sys.exit(main())
