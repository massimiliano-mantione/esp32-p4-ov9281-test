#!/usr/bin/env python3
"""Radial processing, host prototype (numpy): resample the fisheye image into rays from the
image centre, then detect along the rays.

Geometry (same model as `ring_geometry()` in src/main.rs): downward equidistant fisheye,
PX_PER_DEG px per degree from the vertical (90 deg = horizon at r = 193 px), centred on the
448x400 binned window, camera HEIGHT mm above the floor; the robot's own shadow is the sloped-box
polygon of `Occluder::sloped_box`. The test frames were NOT taken with the fisheye: we pretend
they were (the pipeline and its costs do not depend on it, the floor distances do).

Polar buffer: P[i, a], radius-major (row i = radius R0 + i px, column a = ray), so that 16
neighbouring rays at one radius are one PIE load. Ray a points at angle 2 pi a / N clockwise from
the robot's front (image up): image offset (r sin phi, -r cos phi), floor direction (sin phi,
cos phi) (x right, y forwards). Ray a starts at index start[a] (the robot's shadow) and ends at
NR - 1 (floor distance D_MAX).

Sampling modes:
  nearest: P[i, a] = the pixel nearest to the ray point (a gather: 1 load + 1 store / sample);
  area:    every pixel of the ring goes to the polar cell it falls into (round radius, round
           angle); P = mean of the cell's pixels, nearest pixel if the cell is empty. Uses every
           pixel once: no information is dropped, noise averages where rays are > 1 px apart.

Detection (float), per ray, walking outwards (see README section 1):
  - floor level F per sector of SECTOR rays (median of samples near the frame's dark peak);
  - floor / not-floor with hysteresis (not-floor at >= F + ENTER, floor again at < F + LEAVE)
    -> runs; a not-floor run reaching F + WHITE_LEAD in its first 3 samples is WHITE;
  - run starts at sub-sample precision (50% level between F and the run's peak).
  Also, for comparison, derivative edges: radial (along rays) and tangential (across rays), 2+2
  sample differences with non-maximum suppression along their own direction.

Interpretation (core 0's job, here to judge the output): floor ends -> floor mm, dohyo circle
(known radius) by RANSAC + weighted Gauss-Newton, obstacle spans = rays ending well inside it.

Usage:
  radial.py geometry                 sampling table: radius, angle, floor distance, mm per sample
  radial.py run <png>... [--mode nearest|area] [--out DIR]
      polar PNG (gray | runs | derivative edges), overlay on the frame, floor top view, stats;
      noise measured against the other frame of the pair (f00 <-> f08); for testdata/synth
      frames the fit and obstacles are compared with <scene>.json
"""

import argparse
import math
import os
import sys
import time

import numpy as np
from PIL import Image, ImageDraw

W, H = 448, 400
PX_PER_DEG = 2.14
HEIGHT = 50.0  # camera above the floor (mm)
ROBOT_HALF, ROBOT_TOP, SLOPE_FROM = 50.0, 30.0, 0.0
N_RAYS = 512
D_MAX = 1000.0  # last sample: floor distance (mm); the dohyo is 770 mm across
SLICE_ROWS = 16

# Floor detection (DN above the floor level; noise sigma ~2.2 raw, ~1.7 area-sampled).
SECTOR = 16  # rays per floor-level sector
FLOOR_NEAR = 10  # samples within +-this of the frame's dark peak count for the sector level
ENTER, LEAVE = 14, 8  # hysteresis: not-floor at >= F + ENTER, floor again at < F + LEAVE
EDGE_LEVEL = "half"  # sub-sample edge level: "half" (floor..peak) or "mid" (F + (ENTER + LEAVE) / 2)
WHITE_LEAD = 45  # a not-floor run peaking this far above F in its first 3 samples: border line
# Interpretation (core 0's job): dohyo floor radius (inside the white line), mm.
DOHYO_IN = 360.0

BLACK, NOTBLACK, WHITE = 0, 1, 2
KIND_NAMES = {BLACK: "black", NOTBLACK: "not-black", WHITE: "white"}


def sloped_box(height, half, top, slope_from):
    """Shadow polygon (floor mm, x right, y forwards): `Occluder::sloped_box` in src/ring.rs."""
    k = height / (height - top)
    return np.array([(-half * k, -half * k), (half * k, -half * k), (half * k, slope_from * k),
                     (half, half), (-half, half), (-half * k, slope_from * k)])


def exit_distance(poly, ux, uy):
    """Distance from the origin (inside the convex polygon) to its boundary along (ux, uy)."""
    best = np.inf
    for j in range(len(poly)):
        p1, p2 = poly[j], poly[(j + 1) % len(poly)]
        ex, ey = p2 - p1
        den = ux * ey - uy * ex
        if abs(den) < 1e-12:
            continue
        # t u = p1 + s e  ->  t = (p1 x e) / (u x e), s = (p1 x u) / (u x e)
        t = (p1[0] * ey - p1[1] * ex) / den
        s = (p1[0] * uy - p1[1] * ux) / den
        if t > 0 and -1e-9 <= s <= 1 + 1e-9:
            best = min(best, t)
    return best


class Geo:
    def __init__(self, n_rays=N_RAYS, d_max=D_MAX):
        self.n = n_rays
        self.ppr = PX_PER_DEG * 180 / math.pi
        self.cx, self.cy = (W - 1) / 2, (H - 1) / 2
        self.poly = sloped_box(HEIGHT, ROBOT_HALF, ROBOT_TOP, SLOPE_FROM)
        self.phi = 2 * math.pi * np.arange(n_rays) / n_rays
        d_sh = np.array([exit_distance(self.poly, math.sin(p), math.cos(p)) for p in self.phi])
        self.r_shadow = self.ppr * np.arctan(d_sh / HEIGHT)
        self.r0 = int(math.floor(self.r_shadow.min()))
        r_end = self.ppr * math.atan(d_max / HEIGHT)
        self.nr = int(math.floor(r_end)) - self.r0 + 1
        # 1 px margin: the pixels on the shadow's edge mix floor and robot body
        self.start = np.ceil(self.r_shadow + 1 - self.r0).astype(int)
        self.radius = self.r0 + np.arange(self.nr, dtype=float)
        self.theta = self.radius / self.ppr
        self.dist = HEIGHT * np.tan(self.theta)
        self.valid = np.arange(self.nr)[:, None] >= self.start[None, :]

    def xy(self, r, a):
        """Image coordinates of radius r on ray a (broadcasting)."""
        p = self.phi[a]
        return self.cx + r * np.sin(p), self.cy - r * np.cos(p)

    def nearest_lut(self):
        """(dest flat index, source flat index) per valid sample."""
        ii, aa = np.nonzero(self.valid)
        x, y = self.xy(self.radius[ii], aa)
        xs, ys = np.round(x).astype(int), np.round(y).astype(int)
        assert xs.min() >= 0 and xs.max() < W and ys.min() >= 0 and ys.max() < H
        return ii * self.n + aa, ys * W + xs

    def area_lut(self):
        """(dest flat index, source flat index) for every ring pixel, plus empty-cell fallback."""
        ys, xs = np.mgrid[0:H, 0:W]
        dx, dy = xs - self.cx, ys - self.cy
        r = np.hypot(dx, dy)
        phi = np.mod(np.arctan2(dx, -dy), 2 * math.pi)
        a = np.mod(np.round(phi / (2 * math.pi) * self.n).astype(int), self.n)
        i = np.round(r - self.r0).astype(int)
        ok = (i >= 0) & (i < self.nr)
        ok[ok] &= i[ok] >= self.start[a[ok]]
        dest = (i * self.n + a)[ok]
        src = (ys * W + xs)[ok]
        cnt = np.bincount(dest, minlength=self.nr * self.n)
        nd, ns = self.nearest_lut()
        empty = cnt[nd] == 0
        return np.concatenate([dest, nd[empty]]), np.concatenate([src, ns[empty]]), cnt

    def resample(self, img, lut):
        dest, src = lut[0], lut[1]
        s = np.bincount(dest, weights=img.ravel()[src].astype(float), minlength=self.nr * self.n)
        c = np.bincount(dest, minlength=self.nr * self.n)
        p = np.full(self.nr * self.n, np.nan)
        p[c > 0] = s[c > 0] / c[c > 0]
        return p.reshape(self.nr, self.n)


# --- floor levels ----------------------------------------------------------------------------

def dark_peak(v):
    h = np.bincount(np.clip(np.round(v), 0, 255).astype(int), minlength=256).astype(float)
    hs = np.convolve(h, np.ones(5) / 5, mode="same")
    return int(np.argmax(hs[:128]))


def floor_levels(geo, P):
    """Floor (black) level per ray: per SECTOR of rays, the median of its samples that are
    within +-FLOOR_NEAR of the frame's dark peak (the frame's peak if there are too few), then
    smoothed [1 2 1] across sectors. Returns F[a] (float, per ray) and the peak."""
    peak = dark_peak(P[geo.valid])
    ns = geo.n // SECTOR
    lv = np.full(ns, float(peak))
    for k in range(ns):
        v = P[:, k * SECTOR:(k + 1) * SECTOR][geo.valid[:, k * SECTOR:(k + 1) * SECTOR]]
        v = v[np.abs(v - peak) <= FLOOR_NEAR]
        if len(v) >= 32:
            lv[k] = np.median(v)
    lv = (np.roll(lv, 1) + 2 * lv + np.roll(lv, -1)) / 4
    return np.repeat(lv, SECTOR), peak


# --- detection -------------------------------------------------------------------------------

def ray_runs(s, F):
    """Runs along one ray: list of (kind, i0, i1 exclusive, pos0 sub-sample start, mean).

    Floor (BLACK) / not floor with hysteresis: enter not-floor at >= F + ENTER, back to floor at
    < F + LEAVE. A not-floor run is WHITE (border-line candidate) if one of its first 3 samples
    is >= F + WHITE_LEAD. Run starts get a sub-sample position: where the profile crosses the
    middle level F + (ENTER + LEAVE) / 2.
    """
    m = len(s)
    if m == 0:
        return []
    enter, leave, mid = F + ENTER, F + LEAVE, F + (ENTER + LEAVE) / 2
    state = BLACK if s[0] < mid else NOTBLACK
    first = state
    bounds = [0]
    for i in range(1, m):
        if state == BLACK and s[i] >= enter:
            state = NOTBLACK
            bounds.append(i)
        elif state == NOTBLACK and s[i] < leave:
            state = BLACK
            bounds.append(i)
    bounds.append(m)
    runs = []
    state = first
    for k in range(len(bounds) - 1):
        i0, i1 = bounds[k], bounds[k + 1]
        seg = s[i0:i1]
        kind = state
        if state == NOTBLACK and seg[:3].max() >= F + WHITE_LEAD:
            kind = WHITE
        pos = float(i0)
        if i0 > 0:
            up = state != BLACK
            # 50% level between the floor and the run's peak (floor -> object) or the previous
            # run's last sample (object -> floor): unbiased for any contrast
            if EDGE_LEVEL == "half":
                L = (F + seg[:3].max()) / 2 if up else (F + s[i0 - 1]) / 2
            else:
                L = mid
            j = i0
            while j > i0 - 3 and j > 0 and ((s[j - 1] >= L) if up else (s[j - 1] < L)):
                j -= 1
            if j > 0:
                a, b = s[j - 1], s[j]
                pos = j - 1 + ((L - a) / (b - a) if b != a else 0.5)
        runs.append((kind, i0, i1, pos, float(seg.mean())))
        state = NOTBLACK if state == BLACK else BLACK
    return runs


def detect_runs(geo, P, F):
    out = []
    for a in range(geo.n):
        st = geo.start[a]
        rr = ray_runs(P[st:, a], F[a])
        out.append([(k, i0 + st, i1 + st, pos + st, mean) for k, i0, i1, pos, mean in rr])
    return out


def deriv_edges(P, valid, g_min=24.0):
    """Radial and tangential edge maps (bool): |2+2 difference| >= g_min, NMS along direction."""
    Q = np.where(valid, P, np.nan)
    gr = np.full_like(Q, np.nan)
    gr[2:-2] = Q[3:-1] + Q[4:] - Q[1:-3] - Q[:-4]
    gt = np.roll(Q, -1, 1) + np.roll(Q, -2, 1) - np.roll(Q, 1, 1) - np.roll(Q, 2, 1)
    with np.errstate(invalid="ignore"):
        ar, at = np.abs(gr), np.abs(gt)
        er = (ar >= g_min)
        er[1:-1] &= (ar[1:-1] >= np.nan_to_num(ar[:-2])) & (ar[1:-1] > np.nan_to_num(ar[2:]))
        et = (at >= g_min) & (at >= np.nan_to_num(np.roll(at, 1, 1))) & (at > np.nan_to_num(np.roll(at, -1, 1)))
    return er & valid, et & valid & ~er


# --- views -----------------------------------------------------------------------------------

KIND_RGB = {BLACK: (20, 20, 90), NOTBLACK: (230, 140, 0), WHITE: (0, 230, 0)}


def col_order(n):
    """Display column c shows ray (c - n/2) mod n: the robot's front in the middle."""
    return np.mod(np.arange(n) - n // 2, n)


def polar_view(geo, P, runs, er, et, scale=2):
    order = col_order(geo.n)
    g = np.nan_to_num(P, nan=0).clip(0, 255).astype(np.uint8)
    gray = np.stack([g] * 3, -1)
    gray[~geo.valid] = (60, 0, 60)
    cls = np.zeros_like(gray)
    cls[~geo.valid] = (60, 0, 60)
    for a, rr in enumerate(runs):
        for k, i0, i1, pos, mean in rr:
            cls[i0:i1, a] = KIND_RGB[k]
    ed = (gray // 3).copy()
    ed[er] = (255, 60, 60)
    ed[et] = (0, 220, 255)
    sep = np.full((3, geo.n, 3), 255, np.uint8)
    im = np.concatenate([gray[:, order], sep, cls[:, order], sep, ed[:, order]], 0)
    return Image.fromarray(im).resize((im.shape[1] * scale, im.shape[0] * scale), Image.NEAREST)


def overlay_view(geo, img, runs, scale=2):
    rgb = Image.fromarray(img).convert("RGB").resize((W * scale, H * scale), Image.NEAREST)
    d = ImageDraw.Draw(rgb)
    S = lambda x, y: ((x + 0.5) * scale, (y + 0.5) * scale)
    # ring limits
    inner = [S(*geo.xy(geo.r0 + geo.start[a], a)) for a in range(geo.n)]
    outer = [S(*geo.xy(geo.r0 + geo.nr - 1, a)) for a in range(geo.n)]
    d.line(inner + inner[:1], fill=(160, 0, 160), width=1)
    d.line(outer + outer[:1], fill=(160, 0, 160), width=1)
    for a in range(0, geo.n, 32):
        d.line([S(*geo.xy(geo.r0 + geo.start[a], a)), S(*geo.xy(geo.r0 + geo.nr - 1, a))],
               fill=(255, 0, 255) if a == 0 else (90, 0, 90), width=1)
    for a, rr in enumerate(runs):
        for idx, (k, i0, i1, pos, mean) in enumerate(rr):
            if idx == 0:
                continue
            x, y = S(*geo.xy(geo.r0 + pos, a))
            c = (60, 120, 255) if k == BLACK else KIND_RGB[k]
            d.rectangle([x - 1, y - 1, x + 1, y + 1], fill=c)
    return rgb


# --- interpretation (core 0) -----------------------------------------------------------------

def floor_points(geo, runs):
    """Per ray whose first run is floor and that has a next run: the floor end in robot-frame
    floor mm (x right, y forwards), its radial uncertainty (mm per 0.3 px) and the ray.
    Also the rays that start on something that is not floor (contact)."""
    pts, contact = [], []
    for a, rr in enumerate(runs):
        if not rr:
            continue
        if rr[0][0] != BLACK:
            contact.append(a)
            continue
        if len(rr) < 2:
            continue
        r = geo.r0 + rr[1][3]
        th = r / geo.ppr
        if th >= math.pi / 2 - 0.01:
            continue
        d = HEIGHT * math.tan(th)
        sig = 0.3 * HEIGHT / math.cos(th) ** 2 / geo.ppr
        pts.append((d * math.sin(geo.phi[a]), d * math.cos(geo.phi[a]), sig, a, rr[1][0]))
    return np.array(pts).reshape(-1, 5), contact


def fit_circle(pts, R=DOHYO_IN, iters=400, seed=0):
    """RANSAC (2 points + the known radius -> 2 centres) then weighted Gauss-Newton on the
    inliers. Returns centre (robot frame mm), inlier mask, rms residual (mm)."""
    if len(pts) < 3:
        return None, np.zeros(len(pts), bool), None
    xy, sig = pts[:, :2], pts[:, 2]
    tol = np.maximum(3 * sig, 6.0)
    rng = np.random.default_rng(seed)
    best, best_score = None, -1
    for _ in range(iters):
        i, j = rng.choice(len(xy), 2, replace=False)
        p, q = xy[i], xy[j]
        L = np.linalg.norm(q - p)
        if L < 20 or L >= 2 * R:
            continue
        mid = (p + q) / 2
        h = math.sqrt(R * R - (L / 2) ** 2)
        perp = np.array([-(q - p)[1], (q - p)[0]]) / L
        for c in (mid + h * perp, mid - h * perp):
            res = np.abs(np.linalg.norm(xy - c, axis=1) - R)
            score = np.sum(res < tol)
            if score > best_score:
                best, best_score = c, score
    c = best
    for _ in range(10):
        v = xy - c
        n = np.linalg.norm(v, axis=1)
        e = n - R
        inl = np.abs(e) < tol
        w = 1 / sig[inl] ** 2
        J = -v[inl] / n[inl, None]
        A = (J * w[:, None]).T @ J
        b = (J * w[:, None]).T @ e[inl]
        c = c - np.linalg.solve(A, b)
    n = np.linalg.norm(xy - c, axis=1)
    inl = np.abs(n - R) < tol
    return c, inl, float(np.sqrt(np.mean((n[inl] - R) ** 2)))


def obstacle_spans(geo, pts, inl, centre, contact, R=DOHYO_IN, min_rays=3, gap=2):
    """Rays whose floor ends well inside the fitted circle (or that start on non-floor):
    grouped into circular spans. Returns [(a0, a1, n rays, nearest mm)]."""
    near = {}
    for (x, y, sig, a, k), ok in zip(pts, inl):
        a = int(a)
        if ok or centre is None:
            continue
        u = np.array([math.sin(geo.phi[a]), math.cos(geo.phi[a])])
        # distance along the ray to the circle
        b = u @ centre
        disc = b * b - (centre @ centre - R * R)
        dc = b + math.sqrt(disc) if disc >= 0 else np.inf
        d = math.hypot(x, y)
        if d < dc - max(3 * sig, 10):
            near[a] = d
    for a in contact:
        # a ray that starts on non-floor inside the dohyo touches something; outside, it is
        # just the edge (the robot is near or over it)
        st = geo.r0 + geo.start[a]
        d0 = HEIGHT * math.tan(st / geo.ppr)
        p0 = d0 * np.array([math.sin(geo.phi[a]), math.cos(geo.phi[a])])
        if centre is None or np.linalg.norm(p0 - centre) < R:
            near[a] = d0
    if not near:
        return []
    on = np.zeros(geo.n, bool)
    on[list(near)] = True
    # close gaps of up to `gap` rays
    for g in range(1, gap + 1):
        on |= np.roll(on, g) & np.roll(on, -1) & ~on & np.any([np.roll(on, -k) for k in range(1, gap + 1)], axis=0)
    spans = []
    if on.all():
        return [(0, geo.n - 1, geo.n, min(near.values()))]
    s = int(np.argmin(on))  # start scanning at an off ray
    a, cur = s, None
    for _ in range(geo.n):
        a = (a + 1) % geo.n
        if on[a] and cur is None:
            cur = a
        if (not on[a] or a == s) and cur is not None:
            end = (a - 1) % geo.n
            rays = [(cur + k) % geo.n for k in range((end - cur) % geo.n + 1)]
            if len(rays) >= min_rays:
                spans.append((cur, end, len(rays), min(near.get(r, np.inf) for r in rays)))
            cur = None
    return spans


def deg(a, n):
    return ((a * 360.0 / n + 180) % 360) - 180


def truth_of(path):
    base = os.path.basename(path)
    scene = base.rsplit("_f", 1)[0]
    j = os.path.join(os.path.dirname(path), scene + ".json")
    if not os.path.exists(j):
        return None
    import json
    t = json.load(open(j))
    rx, ry, rh = t["robot"]
    s, c = math.sin(math.radians(rh)), math.cos(math.radians(rh))
    to_robot = lambda wx, wy: (c * wx - s * wy, s * wx + c * wy)
    out = {"centre": np.array(to_robot(-rx, -ry))}
    if t["opponent"]:
        ox, oy, _ = t["opponent"]
        v = np.array(to_robot(ox - rx, oy - ry))
        out["opp"] = v
    return out


def floor_view(pts, inl, centre, spans, geo, truth=None, scale=0.5, half=850):
    S = int(2 * half * scale)
    im = Image.new("RGB", (S, S), (25, 25, 25))
    d = ImageDraw.Draw(im)
    P = lambda x, y: ((x + half) * scale, (half - y) * scale)
    d.polygon([P(*p) for p in geo.poly], outline=(120, 0, 120))
    for rr in (100, 200, 400, 800):
        d.ellipse([P(-rr, rr), P(rr, -rr)], outline=(50, 50, 50))
    if truth is not None:
        c = truth["centre"]
        d.ellipse([P(c[0] - DOHYO_IN, c[1] + DOHYO_IN), P(c[0] + DOHYO_IN, c[1] - DOHYO_IN)], outline=(0, 90, 0), width=3)
        if "opp" in truth:
            o = truth["opp"]
            d.rectangle([P(o[0] - 8, o[1] + 8), P(o[0] + 8, o[1] - 8)], outline=(0, 160, 0))
    if centre is not None:
        c = centre
        d.ellipse([P(c[0] - DOHYO_IN, c[1] + DOHYO_IN), P(c[0] + DOHYO_IN, c[1] - DOHYO_IN)], outline=(255, 255, 0))
    for (x, y, sig, a, k), ok in zip(pts, inl):
        X, Y = P(x, y)
        col = (0, 255, 0) if ok else (255, 60, 60)
        d.rectangle([X - 1, Y - 1, X + 1, Y + 1], fill=col)
    for a0, a1, n, dmin in spans:
        for a in (a0, a1):
            dd = max(dmin, 60)
            d.line([P(0, 0), P(dd * 1.6 * math.sin(geo.phi[a]), dd * 1.6 * math.cos(geo.phi[a]))], fill=(255, 140, 0))
    d.line([P(0, 0), P(0, 120)], fill=(255, 0, 255))
    return im


# --- commands --------------------------------------------------------------------------------

def cmd_geometry(args):
    g = Geo(args.rays)
    print(f"{g.n} rays, radii {g.r0}..{g.r0 + g.nr - 1} px ({g.nr} rows), "
          f"theta {math.degrees(g.theta[0]):.1f}..{math.degrees(g.theta[-1]):.1f} deg, "
          f"floor {g.dist[0]:.0f}..{g.dist[-1]:.0f} mm")
    print(f"buffer {g.nr} x {g.n} = {g.nr * g.n} B, valid samples {int(g.valid.sum())}")
    for name, a in [("front", 0), ("front corner", g.n // 8), ("side", g.n // 4),
                    ("back corner", 3 * g.n // 8), ("back", g.n // 2)]:
        print(f"  {name:12s} ray {a:3d}: starts at r {g.r0 + g.start[a]} "
              f"({math.degrees(g.theta[g.start[a]]):.1f} deg, {g.dist[g.start[a]]:.0f} mm), "
              f"{g.nr - g.start[a]} samples")
    print("\n  r px  theta   floor mm  mm/radial px  mm/ray (tangential)  px/ray  px per area cell")
    _, _, cnt = g.area_lut()
    cnt = cnt.reshape(g.nr, g.n)
    for i in list(range(0, g.nr, 8)) + [g.nr - 1]:
        r, th, dd = g.radius[i], g.theta[i], g.dist[i]
        mm_rad = HEIGHT / math.cos(th) ** 2 / g.ppr
        mm_tan = dd * 2 * math.pi / g.n
        v = g.valid[i]
        print(f"  {r:4.0f}  {math.degrees(th):5.1f}  {dd:8.0f}  {mm_rad:12.2f}  {mm_tan:19.2f}  "
              f"{r * 2 * math.pi / g.n:6.2f}  {cnt[i][v].mean() if v.any() else 0:6.2f}")
    # Uniform floor distance instead: what step would it take?
    print("\n  uniform floor spacing: step needed for 1 sample per radial px at the inner end "
          f"{HEIGHT / math.cos(g.theta[0]) ** 2 / g.ppr:.2f} mm -> "
          f"{(g.dist[-1] - g.dist[0]) / (HEIGHT / math.cos(g.theta[0]) ** 2 / g.ppr):.0f} samples per ray; "
          f"with {g.nr} samples per ray: {(g.dist[-1] - g.dist[0]) / g.nr:.1f} mm step = "
          f"{(g.dist[-1] - g.dist[0]) / g.nr / (HEIGHT / math.cos(g.theta[0]) ** 2 / g.ppr):.1f} px "
          "at the inner end (pixels skipped there), and more than one sample per pixel at the outer end")
    # Ray groups of 16: the slice that completes each.
    nd, ns = g.nearest_lut()
    rows = ns // W
    rays = nd % g.n
    last = np.zeros(g.n // 16, int)
    np.maximum.at(last, rays // 16, rows)
    ready = last // SLICE_ROWS
    order = np.argsort(ready, kind="stable")
    print(f"\n  16-ray groups by the slice that completes them ({H // SLICE_ROWS} slices per frame):")
    per_slice = np.bincount(ready, minlength=H // SLICE_ROWS)
    print("  groups ready per slice: " + " ".join(str(int(c)) for c in per_slice))
    sl = np.bincount(rows // SLICE_ROWS, minlength=H // SLICE_ROWS)
    print("  nearest samples gathered per slice: " + " ".join(str(int(c)) for c in sl))
    _ = order


def other_frame(path):
    o = path.replace("_f00", "_fXX").replace("_f08", "_f00").replace("_fXX", "_f08")
    return o if o != path and os.path.exists(o) else None


def noise(a, b, mask):
    d = (a - b)[mask]
    d = d - np.mean(d)
    d = d[np.abs(d) <= 15]  # drop motion/edge outliers (noise sigma ~3 DN)
    return float(np.std(d)) / math.sqrt(2)


def cmd_run(args):
    global EDGE_LEVEL
    EDGE_LEVEL = args.edge
    geo = Geo(args.rays)
    os.makedirs(args.out, exist_ok=True)
    luts = {"nearest": geo.nearest_lut()}
    luts["area"] = geo.area_lut()[:2]
    lut = luts[args.mode]
    print(f"{geo.n} rays x {geo.nr} radii ({geo.r0}..{geo.r0 + geo.nr - 1} px), "
          f"{int(geo.valid.sum())} valid samples, mode {args.mode} ({len(lut[0])} LUT entries)")
    for path in args.png:
        img = np.array(Image.open(path).convert("L"))
        name = os.path.splitext(os.path.basename(path))[0]
        t0 = time.time()
        P = geo.resample(img, lut)
        F, peak = floor_levels(geo, P)
        runs = detect_runs(geo, P, F)
        er, et = deriv_edges(P, geo.valid)
        dt = time.time() - t0
        polar_view(geo, P, runs, er, et).save(os.path.join(args.out, name + "_polar.png"))
        overlay_view(geo, img, runs).save(os.path.join(args.out, name + "_overlay.png"))
        np.save(os.path.join(args.out, name + "_polar.npy"), np.nan_to_num(P).astype(np.float32))
        nruns = np.array([len(r) for r in runs])
        kinds = {KIND_NAMES[k]: sum(1 for rr in runs for r in rr if r[0] == k) for k in KIND_NAMES}
        first = [rr[1] for rr in runs if len(rr) > 1 and rr[0][0] == BLACK]
        fk = {KIND_NAMES[k]: sum(1 for r in first if r[0] == k) for k in (NOTBLACK, WHITE)}
        line = (f"{name}: runs/ray mean {nruns.mean():.2f} max {nruns.max()} "
                f"(transitions {int((nruns - 1).clip(0).sum())}), runs by kind {kinds}\n"
                f"  rays starting on black floor {sum(1 for rr in runs if rr and rr[0][0] == BLACK)}, "
                f"first thing after the floor {fk}; derivative edges radial {int(er.sum())} "
                f"tangential {int(et.sum())}; {dt * 1000:.0f} ms")
        pts, contact = floor_points(geo, runs)
        centre, inl, rms = fit_circle(pts)
        spans = obstacle_spans(geo, pts, inl, centre, contact)
        truth = truth_of(path)
        floor_view(pts, inl, centre, spans, geo, truth).save(os.path.join(args.out, name + "_floor.png"))
        if centre is not None:
            line += (f"\n  dohyo: centre at {math.hypot(*centre):.0f} mm, bearing "
                     f"{math.degrees(math.atan2(centre[0], centre[1])):.1f} deg, {int(inl.sum())}/{len(pts)} "
                     f"floor ends on the circle, rms {rms:.1f} mm")
            if truth is not None:
                tc = truth["centre"]
                line += (f" (truth {math.hypot(*tc):.0f} mm, {math.degrees(math.atan2(tc[0], tc[1])):.1f} deg;"
                         f" error {np.linalg.norm(centre - tc):.1f} mm)")
        for a0, a1, n, dmin in spans:
            mid = (a0 + ((a1 - a0) % geo.n) / 2) % geo.n
            line += (f"\n  obstacle: rays {a0}..{a1} ({n}), bearing {deg(a0, geo.n):.0f}..{deg(a1, geo.n):.0f} "
                     f"(centre {deg(mid, geo.n):.1f}) deg, nearest {dmin:.0f} mm")
        if truth is not None and "opp" in truth:
            o = truth["opp"]
            line += (f"\n  truth opponent centre: bearing {math.degrees(math.atan2(o[0], o[1])):.1f} deg, "
                     f"{math.hypot(*o):.0f} mm (box half {50} mm)")
        o = other_frame(path)
        if o:
            img2 = np.array(Image.open(o).convert("L"))
            dark = (img < 60) & (img2 < 60)
            nz = [f"raw {noise(img.astype(float), img2.astype(float), dark):.2f}"]
            for m, l in luts.items():
                A, Bp = geo.resample(img, l), geo.resample(img2, l)
                mk = geo.valid & (A < 60) & (Bp < 60)
                nz.append(f"{m} {noise(A, Bp, mk):.2f}")
                # outer half of the radii only (rays > 1.6 px apart there)
                mk2 = mk & (np.arange(geo.nr)[:, None] >= geo.nr // 2)
                nz.append(f"{m}-outer {noise(A, Bp, mk2):.2f}")
            line += "\n  noise sigma on dark samples (vs " + os.path.basename(o) + "): " + ", ".join(nz)
        print(line)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rays", type=int, default=N_RAYS)
    sub = ap.add_subparsers(dest="cmd", required=True)
    g = sub.add_parser("geometry")
    g.set_defaults(fn=cmd_geometry)
    r = sub.add_parser("run")
    r.add_argument("png", nargs="+")
    r.add_argument("--mode", choices=["nearest", "area"], default="area")
    r.add_argument("--out", default="scratchpad/radial")
    r.add_argument("--edge", choices=["half", "mid"], default="half")
    r.set_defaults(fn=cmd_run)
    args = ap.parse_args()
    args.fn(args)


if __name__ == "__main__":
    sys.exit(main())
