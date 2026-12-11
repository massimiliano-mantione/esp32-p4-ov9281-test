#!/usr/bin/env python3
"""Cell rays, host prototype: radial search over the cell-edgel map, dohyo circle fit (RANSAC)
and obstacle spans, to compare with ../radial-processing on the same synthetic fisheye frames.

The lens/robot model is the one of ../radial-processing/tools/radial.py (and `ring_geometry()` in
src/main.rs): equidistant fisheye, PX_PER_DEG px per degree from the vertical, centred on the
448x400 window, camera HEIGHT mm above the floor, robot shadow = sloped box.

Inputs per frame (what the board's cell pass already produces, `CellOut`): the edgel map
(one byte per cell, cellref.py) and the black count of every 4x4 block (cell count = the sum of
its 4 blocks).

Ray LUT: N_RAYS rays from the image centre (ray 0 = robot front = image up, clockwise). Each
ray is the sequence of cells whose centres are nearest to the ray points from just beyond the
robot's shadow (cell centre >= START_MARGIN px outside it) to the radius of floor distance D_MAX,
duplicates removed: ~25-30 cells per ray, one u16 cell index each (vs one u16 per ring pixel for
the radial area LUT).

Search, per ray, walking outwards through its cells (first event wins):
  - an edgel whose black side faces the robot (normal towards black within +-MAX_TILT of the
    inward ray direction): the floor ends here. Position: where the edgel's line crosses the
    ray (cell centre + offset along the normal), offset either the 2-bit one of the byte
    (`--offset byte`) or the continuous one from the cell's black count (`--offset fine`: the
    position whose ideal black area equals the count, a 16x65 table on the board);
  - a non-floor cell (black count < FLOOR_MIN) without such an edgel: the floor ended between the
    previous cell and this one (coarse point, half-way, larger uncertainty);
  - the first cell already not floor: contact (something touches the robot, or we are over
    the edge).
  Other edgels (black side facing away, e.g. the robot body's own edge) are skipped.

Interpretation: the same as radial.py (copied here): floor ends -> robot-frame floor mm,
RANSAC on point pairs with the known radius + weighted Gauss-Newton, obstacle spans = rays whose
floor ends > 3 sigma (>= 10 mm) inside the circle or that start on non-floor inside it.

Usage:
  cellrays.py geometry [--rays N]        LUT size, cells per ray
  cellrays.py run <png>... [--rays N] [--offset fine|byte] [--lag] [--out DIR]
      overlay (edgels, ray hits), floor top view, fit and spans vs the truth (testdata/synth)
"""

import argparse
import json
import math
import os
import sys
import time

import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cellref  # noqa: E402

W, H = 448, 400
PX_PER_DEG = 2.14
HEIGHT = 50.0
ROBOT_HALF, ROBOT_TOP, SLOPE_FROM = 50.0, 30.0, 0.0
D_MAX = 1000.0
DOHYO_IN = 360.0

N_RAYS = 256
START_MARGIN = 5.0  # first cell centre at least this far (px) beyond the robot's shadow
FLOOR_MIN = 40  # a cell with fewer black pixels (of 64) is not floor
MAX_TILT = 67.5  # deg: edgel normal (towards black) vs the inward ray direction
SIG_EDGEL = {"fine": 0.35, "byte": 0.5}  # radial uncertainty of an edgel hit (px)
# Fine offsets: the black threshold sits low, tb = B + 0.25 C (while 32 <= C <= 80), so a pixel
# on the edge counts as black only if more than 75% of it is floor: the floor ends 0.25 px early.
# Measured on the synthetic frames: 0.23-0.31 px.
FINE_BIAS = 0.25
SIG_COARSE = {"fine": 0.6, "mid": 1.5}  # ... of a non-floor cell hit (px)

C = (cellref.CELL - 1) / 2  # cell centre offset (3.5)

HIT_EDGEL, HIT_CELL = 0, 1


def sloped_box(height, half, top, slope_from):
    """Shadow polygon (floor mm, x right, y forwards): `Occluder::sloped_box` in src/ring.rs."""
    k = height / (height - top)
    return np.array([(-half * k, -half * k), (half * k, -half * k), (half * k, slope_from * k),
                     (half, half), (-half, half), (-half * k, slope_from * k)])


def exit_distance(poly, ux, uy):
    best = np.inf
    for j in range(len(poly)):
        p1, p2 = poly[j], poly[(j + 1) % len(poly)]
        ex, ey = p2 - p1
        den = ux * ey - uy * ex
        if abs(den) < 1e-12:
            continue
        t = (p1[0] * ey - p1[1] * ex) / den
        s = (p1[0] * uy - p1[1] * ux) / den
        if t > 0 and -1e-9 <= s <= 1 + 1e-9:
            best = min(best, t)
    return best


def fine_offsets():
    """FINE[a][n]: continuous edge offset d (px, along the normal towards black) whose ideal
    black area in the 8x8 cell equals n, for each of the 16 quantised angles (1/16 px)."""
    ys, xs = np.mgrid[0:8, 0:8].astype(float)
    # 4x4 supersampled pixels: smooth area function
    o = (np.arange(4) + 0.5) / 4 - 0.5
    xs, ys = np.broadcast_arrays(xs[..., None, None] + o[None, None, None, :] - C,
                                 ys[..., None, None] + o[None, None, :, None] - C)
    xs, ys = xs.ravel(), ys.ravel()
    ds = np.arange(-6 * 16, 6 * 16 + 1) / 16
    t = np.zeros((16, 65))
    for a in range(16):
        th = 2 * math.pi * a / 16
        proj = xs * math.cos(th) + ys * math.sin(th)
        area = np.array([(proj > d).sum() / 16 for d in ds])  # decreasing in d
        for n in range(65):
            t[a, n] = np.interp(-n, -area, ds)
    return t


class Geo:
    def __init__(self, n_rays=N_RAYS):
        self.n = n_rays
        self.ppr = PX_PER_DEG * 180 / math.pi
        self.cx, self.cy = (W - 1) / 2, (H - 1) / 2
        self.poly = sloped_box(HEIGHT, ROBOT_HALF, ROBOT_TOP, SLOPE_FROM)
        self.phi = 2 * math.pi * np.arange(n_rays) / n_rays
        self.ux, self.uy = np.sin(self.phi), -np.cos(self.phi)  # image direction of each ray
        d_sh = np.array([exit_distance(self.poly, math.sin(p), math.cos(p)) for p in self.phi])
        self.r_shadow = self.ppr * np.arctan(d_sh / HEIGHT)
        self.r_end = self.ppr * math.atan(D_MAX / HEIGHT)
        self.r_start = self.r_shadow + START_MARGIN
        self.ni, self.nj = W // 4 - 1, H // 4 - 1  # cell map size
        self.fine = fine_offsets()
        self.rays = []  # per ray: array of cell indices (j * ni + i), outwards
        for a in range(n_rays):
            rs = np.arange(self.r_start[a], self.r_end + 0.25, 0.25)
            x, y = self.cx + rs * self.ux[a], self.cy + rs * self.uy[a]
            i = np.clip(np.round((x - C) / 4).astype(int), 0, self.ni - 1)
            j = np.clip(np.round((y - C) / 4).astype(int), 0, self.nj - 1)
            k = j * self.ni + i
            keep = np.concatenate([[True], k[1:] != k[:-1]])
            self.rays.append(k[keep])
        self.lut_entries = sum(len(r) for r in self.rays)

    def cell_centre(self, k):
        return 4 * (k % self.ni) + C, 4 * (k // self.ni) + C

    def floor_mm(self, r, a):
        th = r / self.ppr
        d = HEIGHT * math.tan(th)
        return d * math.sin(self.phi[a]), d * math.cos(self.phi[a]), th

    def mm_per_px(self, r):
        th = r / self.ppr
        return HEIGHT / math.cos(th) ** 2 / self.ppr


def cell_counts(img, th):
    """Black pixels per cell (nj, ni) with the same thresholds as the edgel pass (the board has
    them as per-block counts: a cell is the sum of its 4 blocks)."""
    tb = cellref.expand_tiles(th[0], img.shape)
    b = (img.astype(np.int32) < tb).astype(np.int32)
    bc = b.reshape(H // 4, 4, W // 4, 4).sum(axis=(1, 3))
    return bc[:-1, :-1] + bc[:-1, 1:] + bc[1:, :-1] + bc[1:, 1:]


def search(geo, edgels, counts, offset="fine", coarse="fine"):
    """Per ray: (kind, radius px, cell index) of the first event, 'contact', or None."""
    cos_tilt = math.cos(math.radians(MAX_TILT))
    E = edgels.ravel()
    N = counts.ravel()
    hits = []
    for a in range(geo.n):
        ux, uy = geo.ux[a], geo.uy[a]
        cells = geo.rays[a]
        hit = None
        prev_r = None
        for idx, k in enumerate(cells):
            e = int(E[k])
            cx, cy = geo.cell_centre(k)
            r_c = (cx - geo.cx) * ux + (cy - geo.cy) * uy  # cell centre projected on the ray
            if e:
                ang = e & 15
                t = 2 * math.pi * ang / 16
                nx, ny = math.cos(t), math.sin(t)
                dot = nx * ux + ny * uy
                if dot <= -cos_tilt:  # black side towards the robot
                    if offset == "fine":
                        d = geo.fine[ang, int(N[k])] - FINE_BIAS
                    else:
                        d = cellref.OFFSETS[(e >> 4) & 3]
                    px, py = cx + d * nx, cy + d * ny
                    # crossing of the edge line (through p, normal n) with the ray
                    r = ((px - geo.cx) * nx + (py - geo.cy) * ny) / dot
                    hit = (HIT_EDGEL, r, k)
                    break
            if N[k] < FLOOR_MIN:
                if idx == 0:
                    hit = "contact"
                elif coarse == "mid":
                    hit = (HIT_CELL, (prev_r + r_c) / 2, k)
                else:
                    # the floor ends in this cell or the previous one: take the one whose count
                    # is nearer a half cell, the edge normal = the inward ray direction
                    # (quantised to 1/16 turn) and the fine offset of its count
                    kk = k if abs(int(N[k]) - 32) <= abs(int(N[prev_k]) - 32) else prev_k
                    qx, qy = geo.cell_centre(kk)
                    ang = int(round(math.atan2(-uy, -ux) / (2 * math.pi) * 16)) % 16
                    t = 2 * math.pi * ang / 16
                    nx, ny = math.cos(t), math.sin(t)
                    d = geo.fine[ang, int(N[kk])]
                    r = ((qx + d * nx - geo.cx) * nx + (qy + d * ny - geo.cy) * ny) / (nx * ux + ny * uy)
                    hit = (HIT_CELL, r, k)
                break
            prev_r, prev_k = r_c, k
        hits.append(hit)
    return hits


def floor_points(geo, hits, offset, coarse="fine"):
    pts, contact = [], []
    for a, h in enumerate(hits):
        if h is None:
            continue
        if h == "contact":
            contact.append(a)
            continue
        kind, r, k = h
        x, y, th = geo.floor_mm(r, a)
        if th >= math.pi / 2 - 0.01:
            continue
        sig = (SIG_EDGEL[offset] if kind == HIT_EDGEL else SIG_COARSE[coarse]) * geo.mm_per_px(r)
        pts.append((x, y, sig, a, kind))
    return np.array(pts).reshape(-1, 5), contact


# --- interpretation: copied from ../radial-processing/tools/radial.py --------------------------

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
    if c is None:
        return None, np.zeros(len(pts), bool), None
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
    """Rays whose floor ends well inside the fitted circle (or that start on non-floor inside
    it), grouped into circular spans. Returns [(a0, a1, n rays, nearest mm)]."""
    near = {}
    for (x, y, sig, a, k), ok in zip(pts, inl):
        a = int(a)
        if ok or centre is None:
            continue
        u = np.array([math.sin(geo.phi[a]), math.cos(geo.phi[a])])
        b = u @ centre
        disc = b * b - (centre @ centre - R * R)
        dc = b + math.sqrt(disc) if disc >= 0 else np.inf
        d = math.hypot(x, y)
        if d < dc - max(3 * sig, 10):
            near[a] = d
    for a in contact:
        d0 = HEIGHT * math.tan(geo.r_start[a] / geo.ppr)
        p0 = d0 * np.array([math.sin(geo.phi[a]), math.cos(geo.phi[a])])
        if centre is None or np.linalg.norm(p0 - centre) < R:
            near[a] = d0
    if not near:
        return []
    on = np.zeros(geo.n, bool)
    on[list(near)] = True
    for g in range(1, gap + 1):
        on |= np.roll(on, g) & np.roll(on, -1) & ~on & np.any([np.roll(on, -k) for k in range(1, gap + 1)], axis=0)
    spans = []
    if on.all():
        return [(0, geo.n - 1, geo.n, min(near.values()))]
    s = int(np.argmin(on))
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
    t = json.load(open(j))
    rx, ry, rh = t["robot"]
    s, c = math.sin(math.radians(rh)), math.cos(math.radians(rh))
    to_robot = lambda wx, wy: (c * wx - s * wy, s * wx + c * wy)
    out = {"centre": np.array(to_robot(-rx, -ry))}
    if t["opponent"]:
        ox, oy, _ = t["opponent"]
        out["opp"] = np.array(to_robot(ox - rx, oy - ry))
    return out


# --- views -----------------------------------------------------------------------------------

KIND_COLORS = {1: (255, 160, 0), 2: (0, 200, 255), 3: (0, 255, 0)}


def overlay_view(geo, img, edgels, hits, scale=2):
    rgb = Image.fromarray(img).convert("RGB").resize((W * scale, H * scale), Image.NEAREST)
    d = ImageDraw.Draw(rgb)
    S = lambda x, y: ((x + 0.5) * scale, (y + 0.5) * scale)
    for a in range(0, geo.n, max(1, geo.n // 16)):
        for k in geo.rays[a]:
            d.point(S(*geo.cell_centre(k)), fill=(150, 0, 150))
    for j, i in zip(*np.nonzero(edgels)):
        v = int(edgels[j, i])
        t = 2 * math.pi * (v & 15) / 16
        x, y = 4 * i + C, 4 * j + C
        d.line([S(x - 1.5 * math.sin(t), y + 1.5 * math.cos(t)), S(x + 1.5 * math.sin(t), y - 1.5 * math.cos(t))],
               fill=KIND_COLORS[v >> 6])
    for a, h in enumerate(hits):
        if h is None:
            continue
        if h == "contact":
            x, y = geo.cx + geo.r_start[a] * geo.ux[a], geo.cy + geo.r_start[a] * geo.uy[a]
            X, Y = S(x, y)
            d.rectangle([X - 1, Y - 1, X + 1, Y + 1], fill=(255, 0, 0))
            continue
        kind, r, k = h
        X, Y = S(geo.cx + r * geo.ux[a], geo.cy + r * geo.uy[a])
        col = (60, 120, 255) if kind == HIT_EDGEL else (255, 255, 0)
        d.rectangle([X - 1, Y - 1, X + 1, Y + 1], fill=col)
    return rgb


def floor_view(pts, inl, centre, spans, geo, truth=None, scale=0.5, half=850):
    Sz = int(2 * half * scale)
    im = Image.new("RGB", (Sz, Sz), (25, 25, 25))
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
        col = ((0, 255, 0) if k == HIT_EDGEL else (0, 140, 255)) if ok else (255, 60, 60)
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
    lens = np.array([len(r) for r in g.rays])
    print(f"{g.n} rays, cell map {g.ni} x {g.nj}, radii from shadow + {START_MARGIN} px to "
          f"{g.r_end:.1f} px; cells per ray {lens.min()}..{lens.max()} (mean {lens.mean():.1f}); "
          f"LUT {g.lut_entries} u16 = {2 * g.lut_entries} B (+ {g.n} offsets)")
    used = np.unique(np.concatenate(g.rays))
    print(f"distinct cells visited {len(used)} of {g.ni * g.nj}")
    for name, a in [("front", 0), ("front corner", g.n // 8), ("side", g.n // 4), ("back", g.n // 2)]:
        print(f"  {name:12s} ray {a:3d}: starts at r {g.r_start[a]:.1f} px, {len(g.rays[a])} cells")


def other_frame(path):
    o = path.replace("_f00", "_fXX").replace("_f08", "_f00").replace("_fXX", "_f08")
    return o if o != path and os.path.exists(o) else None


def cmd_run(args):
    global FINE_BIAS
    FINE_BIAS = args.bias
    geo = Geo(args.rays)
    tables = cellref.Tables()
    os.makedirs(args.out, exist_ok=True)
    print(f"{geo.n} rays, LUT {geo.lut_entries} cells ({2 * geo.lut_entries} B), offset {args.offset}")
    for path in args.png:
        img = np.array(Image.open(path).convert("L"))
        name = os.path.splitext(os.path.basename(path))[0]
        ref = img
        o = other_frame(path)
        if args.lag and o:
            ref = np.array(Image.open(o).convert("L"))
        th = cellref.thresholds(cellref.block_sums(ref))
        edgels, _, _, stats = cellref.detect(img, tables, th)
        counts = cell_counts(img, th)
        t0 = time.time()
        hits = search(geo, edgels, counts, args.offset, args.coarse)
        dt = time.time() - t0
        pts, contact = floor_points(geo, hits, args.offset, args.coarse)
        centre, inl, rms = fit_circle(pts)
        spans = obstacle_spans(geo, pts, inl, centre, contact)
        truth = truth_of(path)
        overlay_view(geo, img, edgels, hits).save(os.path.join(args.out, name + "_overlay.png"))
        floor_view(pts, inl, centre, spans, geo, truth).save(os.path.join(args.out, name + "_floor.png"))
        ne = int(np.sum(pts[:, 4] == HIT_EDGEL)) if len(pts) else 0
        line = (f"{name}: {stats['edgels']} edgels; rays: {ne} edgel hits, {len(pts) - ne} cell hits, "
                f"{len(contact)} contact, {sum(h is None for h in hits)} none; search {dt * 1000:.0f} ms")
        if centre is not None:
            line += (f"\n  dohyo: centre at {math.hypot(*centre):.0f} mm, bearing "
                     f"{math.degrees(math.atan2(centre[0], centre[1])):.1f} deg, {int(inl.sum())}/{len(pts)} "
                     f"floor ends on the circle, rms {rms:.1f} mm")
            if truth is not None:
                tc = truth["centre"]
                res = np.linalg.norm(pts[inl, :2] - tc, axis=1) - DOHYO_IN
                line += (f" (error {np.linalg.norm(centre - tc):.1f} mm; inliers vs the true circle: "
                         f"mean {res.mean():+.1f} mm, median px {np.median(res / pts[inl, 2]) * 0.35:+.2f})")
        for a0, a1, n, dmin in spans:
            mid = (a0 + ((a1 - a0) % geo.n) / 2) % geo.n
            line += (f"\n  obstacle: rays {a0}..{a1} ({n}), bearing {deg(a0, geo.n):.0f}..{deg(a1, geo.n):.0f} "
                     f"(centre {deg(mid, geo.n):.1f}) deg, nearest {dmin:.0f} mm")
        if truth is not None and "opp" in truth:
            ov = truth["opp"]
            line += (f"\n  truth opponent centre: bearing {math.degrees(math.atan2(ov[0], ov[1])):.1f} deg, "
                     f"{math.hypot(*ov):.0f} mm (box half 50 mm)")
        print(line)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rays", type=int, default=N_RAYS)
    sub = ap.add_subparsers(dest="cmd", required=True)
    g = sub.add_parser("geometry")
    g.set_defaults(fn=cmd_geometry)
    r = sub.add_parser("run")
    r.add_argument("png", nargs="+")
    r.add_argument("--offset", choices=["fine", "byte"], default="fine")
    r.add_argument("--coarse", choices=["fine", "mid"], default="fine",
                   help="position of a non-floor cell hit: fine offset from its count, or half-way")
    r.add_argument("--bias", type=float, default=FINE_BIAS, help="px subtracted from fine edgel offsets")
    r.add_argument("--lag", action="store_true", help="thresholds from the other frame (f00/f08)")
    r.add_argument("--out", default="scratchpad/cellrays")
    r.set_defaults(fn=cmd_run)
    args = ap.parse_args()
    args.fn(args)


if __name__ == "__main__":
    sys.exit(main())
