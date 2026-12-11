#!/usr/bin/env python3
"""Cell rays: the spec for the board (core 0). The prototype is cellrays.py (README section 4).

Input per frame: the cell pass output (`CellOut` in src/cell_frame.rs): the edgel map (row
stride ES, BH - 1 rows of BW - 1 cells) and the black count of every 4x4 block (row stride CS).

1. Search (integer decisions, exact on the board). Ray a walks LUT[OFF[a]..OFF[a+1]]: cell
   indices k = j * 128 + i (cell (i, j) = blocks (i..i+1, j..j+1); its edgel byte is at
   j * ES + i, its black count n = the sum of its 4 block counts). First event wins:
     - edgel e != 0 with INWARD[a] bit (e & 15) set: HIT_EDGEL;
     - n < FLOOR_MIN: CONTACT if it is the ray's first cell, else HIT_CELL (the cell, of this
       one and the previous, whose n is nearer 32; ties: this one);
   none: NO_HIT.
2. Hit radius (f32 on the board, f64 here: close, not bit for bit), along the ray from the
   image centre: with the cell's normal (nx, ny) = NX/NY[ang] (ang = e & 15 for an edgel,
   RAY_ANG[a] for a cell hit) and offset d = FINE[ang][n] / 16 (- BIAS for an edgel):
       r = ((4 i - 220) nx + (4 j - 196) ny + d) / (nx UX[a] + ny UY[a])
   (4 i + 3.5 - 223.5 = 4 i - 220: cell centre relative to the image centre).
3. Floor points (HIT_EDGEL / HIT_CELL with r < R_MAX): q = clamp(r * DSUB, 0, len - 2),
   d = DIST interpolated at q (floor mm), sig = SIGPX[kind] * the local slope of DIST (mm per
   px); x = d UX[a], y = -d UY[a] (robot frame: x right, y forwards).
4. Dohyo fit and obstacle spans: as ../radial-processing/tools/radialref.py (deterministic
   xorshift32 RANSAC on pairs with the known radius, subsampled scoring, weighted Gauss-Newton
   (at most GN_ITERS steps, stops after a step < GN_EPS), optional prior = the previous frame's centre; spans from the rays whose floor ends > 3 sigma
   (>= 10 mm) inside the circle, or CONTACT rays whose start CONTACT_D is inside it).

Usage:
  cellraysref.py run <png>...     spec on frames (thresholds from the frame itself); fit vs truth
  cellraysref.py export           src/cellrays_tables.rs + vectors scratchpad/vectors/rays_<name>.{in,exp}
"""

import argparse
import math
import os
import struct
import sys

import numpy as np
from PIL import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cellref  # noqa: E402
import cellrays as CR  # noqa: E402

N = 256
W, H = CR.W, CR.H
BW, BH = W // 4, H // 4
NI, NJ = BW - 1, BH - 1
ES = (BW - 1 + 3) // 4 * 4
CS = (BW + 15) // 16 * 16 + 16
KSTRIDE = 128  # LUT cell index = j * KSTRIDE + i
assert NI < KSTRIDE

FLOOR_MIN = CR.FLOOR_MIN
BIAS = CR.FINE_BIAS
SIGPX = (CR.SIG_EDGEL["fine"], CR.SIG_COARSE["fine"])  # HIT_EDGEL, HIT_CELL
DSUB = 8
R_MAX = (math.pi / 2 - 0.01) * CR.PX_PER_DEG * 180 / math.pi
R_TAB = 192  # DIST covers radii 0..R_TAB px

NO_HIT, HIT_EDGEL, HIT_CELL, CONTACT = 0, 1, 2, 3

# Core 0 fit (as radialref)
DOHYO_IN = CR.DOHYO_IN
RANSAC_ITERS = 64
SCORE_STRIDE = 2
GN_ITERS = 6
GN_EPS = 0.05  # mm: stop Gauss-Newton once a step is shorter
MIN_INLIERS = 24
SPAN_GAP = 2
SPAN_MIN = 3
SEED = 0x2545F491

VEC_FRAMES = ["synth/centre_opp_f00", "synth/edge_opp_contact_f00", "synth/far_opp_f00",
              "synth/edge_out_f00", "dump11a_f00"]


class Tables:
    def __init__(self):
        g = CR.Geo(N)
        self.g = g
        self.lut = []
        self.off = [0]
        for a in range(N):
            for k in g.rays[a]:
                i, j = int(k % g.ni), int(k // g.ni)
                self.lut.append(j * KSTRIDE + i)
            self.off.append(len(self.lut))
        self.lut = np.array(self.lut, np.uint16)
        assert (self.lut % KSTRIDE).max() < ES - 1 and (self.lut // KSTRIDE).max() < NJ
        cos_tilt = math.cos(math.radians(CR.MAX_TILT))
        self.nx = np.array([math.cos(2 * math.pi * k / 16) for k in range(16)])
        self.ny = np.array([math.sin(2 * math.pi * k / 16) for k in range(16)])
        self.ux, self.uy = g.ux.copy(), g.uy.copy()
        self.inward = np.zeros(N, np.uint16)
        self.ray_ang = np.zeros(N, np.uint8)
        for a in range(N):
            for k in range(16):
                if self.nx[k] * self.ux[a] + self.ny[k] * self.uy[a] <= -cos_tilt:
                    self.inward[a] |= 1 << k
            self.ray_ang[a] = int(round(math.atan2(-self.uy[a], -self.ux[a]) / (2 * math.pi) * 16)) % 16
        self.fine = np.clip(np.round(g.fine * 16), -127, 127).astype(np.int8)
        q = np.arange(R_TAB * DSUB + 1) / DSUB
        self.dist = HEIGHT_TAN(q, g.ppr)
        self.contact_d = np.array([CR.HEIGHT * math.tan(g.r_start[a] / g.ppr) for a in range(N)])


def HEIGHT_TAN(r, ppr):
    return CR.HEIGHT * np.tan(np.minimum(r / ppr, math.pi / 2 - 1e-3))


def block_counts(img, th):
    tb = cellref.expand_tiles(th[0], img.shape)
    b = (img.astype(np.int32) < tb).astype(np.int32)
    return b.reshape(BH, 4, BW, 4).sum(axis=(1, 3)).astype(np.uint8)


def board_layout(edgels, counts):
    """The CellOut arrays: edgel map (NJ rows, stride ES) and block counts (BH rows, stride CS)."""
    em = np.zeros((NJ, ES), np.uint8)
    em[:, :NI] = edgels
    cm = np.zeros((BH, CS), np.uint8)
    cm[:, :BW] = counts
    return em.ravel(), cm.ravel()


def search(T, em, cm):
    """-> per ray (kind, k, r)."""
    out = []
    for a in range(N):
        hit = (NO_HIT, 0, 0.0)
        prev_k, prev_n = 0, 0
        for idx in range(T.off[a], T.off[a + 1]):
            k = int(T.lut[idx])
            i, j = k % KSTRIDE, k // KSTRIDE
            e = int(em[j * ES + i])
            c = j * CS + i
            n = int(cm[c]) + int(cm[c + 1]) + int(cm[c + CS]) + int(cm[c + CS + 1])
            if e and (int(T.inward[a]) >> (e & 15)) & 1:
                ang = e & 15
                d = T.fine[ang, n] / 16 - BIAS
                hit = (HIT_EDGEL, k, radius(T, a, i, j, ang, d))
                break
            if n < FLOOR_MIN:
                if idx == T.off[a]:
                    hit = (CONTACT, k, 0.0)
                else:
                    if abs(prev_n - 32) < abs(n - 32):
                        k, n = prev_k, prev_n
                        i, j = k % KSTRIDE, k // KSTRIDE
                    ang = int(T.ray_ang[a])
                    hit = (HIT_CELL, k, radius(T, a, i, j, ang, T.fine[ang, n] / 16))
                break
            prev_k, prev_n = k, n
        out.append(hit)
    return out


def radius(T, a, i, j, ang, d):
    nx, ny = T.nx[ang], T.ny[ang]
    return ((4 * i - 220) * nx + (4 * j - 196) * ny + d) / (nx * T.ux[a] + ny * T.uy[a])


def floor_points(T, hits):
    pts, contact = [], []
    for a, (kind, k, r) in enumerate(hits):
        if kind == CONTACT:
            contact.append(a)
            continue
        if kind == NO_HIT or r >= R_MAX:
            continue
        q = min(max(r * DSUB, 0.0), len(T.dist) - 2)
        kk = int(q)
        slope = (T.dist[kk + 1] - T.dist[kk]) * DSUB
        d = T.dist[kk] + (T.dist[kk + 1] - T.dist[kk]) * (q - kk)
        sg = SIGPX[kind - 1] * slope
        pts.append((d * T.ux[a], -d * T.uy[a], sg, a))
    return pts, contact


def xorshift(x):
    x ^= (x << 13) & 0xFFFFFFFF
    x ^= x >> 17
    x ^= (x << 5) & 0xFFFFFFFF
    return x & 0xFFFFFFFF


def fit_circle(pts, prior=None, R_=DOHYO_IN):
    """-> (centre or None, inlier flags). Copied from radialref.fit_circle."""
    n = len(pts)
    if n < MIN_INLIERS:
        return None, [False] * n
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    tol = [max(3 * p[2], 6.0) for p in pts]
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
        sx, sy = (a22 * b1 - a12 * b2) / det, (a11 * b2 - a12 * b1) / det
        cx -= sx
        cy -= sy
        if sx * sx + sy * sy < GN_EPS * GN_EPS:
            break
    inl = [lo2[k] < (xs[k] - cx) ** 2 + (ys[k] - cy) ** 2 < hi2[k] for k in range(n)]
    if sum(inl) < MIN_INLIERS:
        return None, inl
    return (cx, cy), inl


def spans(T, pts, inl, centre, contact, R_=DOHYO_IN):
    near = {}
    if centre is not None:
        cx, cy = centre
        cc = cx * cx + cy * cy - R_ * R_
        for (x, y, sg, a), ok in zip(pts, inl):
            if ok:
                continue
            b = T.ux[a] * cx - T.uy[a] * cy
            disc = b * b - cc
            d = math.hypot(x, y)
            if disc >= 0 and d < b + math.sqrt(disc) - max(3 * sg, 10.0):
                near[a] = d
        for a in contact:
            d0 = T.contact_d[a]
            x0, y0 = d0 * T.ux[a], -d0 * T.uy[a]
            if math.hypot(x0 - cx, y0 - cy) < R_:
                near[a] = d0
    if not near:
        return []
    on = sorted(near)
    m = len(on)
    gaps = [(on[(k + 1) % m] - on[k]) % N for k in range(m)]
    if m == N or max(gaps) <= SPAN_GAP + 1:
        return [(on[0], on[-1], m, min(near.values()))]
    k0 = (int(np.argmax([gp > SPAN_GAP + 1 for gp in gaps])) + 1) % m
    out, cur = [], [on[k0]]
    for t in range(1, m):
        a = on[(k0 + t) % m]
        if (a - cur[-1]) % N <= SPAN_GAP + 1:
            cur.append(a)
        else:
            out.append(cur)
            cur = [a]
    out.append(cur)
    return [(c[0], c[-1], len(c), min(near[a] for a in c)) for c in out if len(c) >= SPAN_MIN]


def interpret(T, hits, prior=None):
    pts, contact = floor_points(T, hits)
    centre, inl = fit_circle(pts, prior)
    return pts, centre, inl, spans(T, pts, inl, centre, contact)


def frame_inputs(img, tables):
    th = cellref.thresholds(cellref.block_sums(img))
    edgels, _, _, _ = cellref.detect(img, tables, th)
    return board_layout(edgels, block_counts(img, th))


def load(path):
    return np.array(Image.open(path).convert("L"))


# --- commands --------------------------------------------------------------------------------

def cmd_run(args):
    T = Tables()
    ct = cellref.Tables()
    print(f"{N} rays, LUT {len(T.lut)} cells ({2 * len(T.lut)} B)")
    for p in args.png:
        img = load(p)
        em, cm = frame_inputs(img, ct)
        hits = search(T, em, cm)
        pts, centre, inl, sp = interpret(T, hits)
        kinds = np.bincount([h[0] for h in hits], minlength=4)
        line = (f"{os.path.basename(p)}: hits edgel {kinds[HIT_EDGEL]} cell {kinds[HIT_CELL]} "
                f"contact {kinds[CONTACT]} none {kinds[NO_HIT]}")
        truth = CR.truth_of(p)
        if centre is not None:
            line += f", centre {math.hypot(*centre):.0f} mm, {sum(inl)}/{len(pts)} inliers"
            if truth is not None:
                line += f", error {np.linalg.norm(np.array(centre) - truth['centre']):.1f} mm"
            pts2, centre2, _, _ = interpret(T, hits, centre)
            line += f" (from the prior: moves {np.linalg.norm(np.array(centre2) - centre):.2f} mm)" if centre2 else " (prior lost)"
        else:
            line += ", no dohyo"
        for a0, a1, n, dmin in sp:
            mid = (a0 + ((a1 - a0) % N) / 2) % N
            line += f"\n  obstacle {CR.deg(a0, N):.0f}..{CR.deg(a1, N):.0f} (centre {CR.deg(mid, N):.1f}) deg, {n} rays, nearest {dmin:.0f} mm"
        print(line)


def rs_array(name, ty, vals, per=16):
    lines = [f"pub static {name}: [{ty}; {len(vals)}] = ["]
    for k in range(0, len(vals), per):
        lines.append("    " + ", ".join(str(int(v)) for v in vals[k:k + per]) + ",")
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
    ct = cellref.Tables()
    here = os.path.dirname(os.path.abspath(__file__))
    root = os.path.dirname(here)
    src = [
        "// Generated by `tools/cellraysref.py export`: do not edit (the spec is tools/cellraysref.py).",
        "#![allow(dead_code)]",
        "",
        f"pub const N: usize = {N};",
        f"pub const ES: usize = {ES};",
        f"pub const CS: usize = {CS};",
        f"pub const KSTRIDE: usize = {KSTRIDE};",
        f"pub const EM_ROWS: usize = {NJ};",
        f"pub const LUT_LEN: usize = {len(T.lut)};",
        f"pub const FLOOR_MIN: u32 = {FLOOR_MIN};",
        f"pub const BIAS: f32 = {BIAS};",
        f"pub const SIGPX: [f32; 2] = [{SIGPX[0]}, {SIGPX[1]}];",
        f"pub const DSUB: usize = {DSUB};",
        f"pub const R_MAX: f32 = {R_MAX:.6f};",
        f"pub const DOHYO_IN: f32 = {DOHYO_IN};",
        f"pub const RANSAC_ITERS: u32 = {RANSAC_ITERS};",
        f"pub const SCORE_STRIDE: usize = {SCORE_STRIDE};",
        f"pub const GN_ITERS: u32 = {GN_ITERS};",
        f"pub const GN_EPS: f32 = {GN_EPS};",
        f"pub const MIN_INLIERS: usize = {MIN_INLIERS};",
        f"pub const SPAN_GAP: usize = {SPAN_GAP};",
        f"pub const SPAN_MIN: usize = {SPAN_MIN};",
        f"pub const SEED: u32 = 0x{SEED:08X};",
        "",
        "/// Cells of each ray, outwards: j * KSTRIDE + i.",
        rs_array("LUT", "u16", T.lut),
        "/// First LUT entry of each ray (and the end).",
        rs_array("OFF", "u16", T.off),
        "/// Per ray: bit a set = an edgel of angle a has its black side towards the robot.",
        rs_array("INWARD", "u16", T.inward),
        "/// Per ray: the inward direction in 1/16 turns (normal of a cell hit).",
        rs_array("RAY_ANG", "u8", T.ray_ang),
        "/// Edge offset (1/16 px, along the normal towards black) by angle and cell black count.",
        f"pub static FINE: [[i8; 65]; 16] = [",
    ]
    for a in range(16):
        src.append("    [" + ", ".join(str(int(v)) for v in T.fine[a]) + "],")
    src.append("];")
    src.append("/// Unit normal of each angle (image coordinates, y down).")
    src.append(rs_f32("NX", T.nx))
    src.append(rs_f32("NY", T.ny))
    src.append("/// Ray directions in the image (floor: x = d UX, y = -d UY).")
    src.append(rs_f32("UX", T.ux))
    src.append(rs_f32("UY", T.uy))
    src.append("/// Floor distance (mm) per 1/DSUB px of image radius.")
    src.append(rs_f32("DIST", T.dist))
    src.append("/// Floor distance (mm) of each ray's first cell (contact rays).")
    src.append(rs_f32("CONTACT_D", T.contact_d))
    with open(os.path.join(root, "src", "cellrays_tables.rs"), "w") as f:
        f.write("\n".join(src) + "\n")
    vdir = os.path.join(root, "scratchpad", "vectors")
    os.makedirs(vdir, exist_ok=True)
    for name in VEC_FRAMES:
        img = load(os.path.join(root, "testdata", name + ".png"))
        em, cm = frame_inputs(img, ct)
        base = os.path.basename(name)
        with open(os.path.join(vdir, f"rays_{base}.in"), "wb") as f:
            f.write(em.tobytes() + cm.tobytes())
        hits = search(T, em, cm)
        pts, centre, inl, sp = interpret(T, hits)
        b = bytearray(struct.pack("<4I", 0x31594152, N, len(em) + len(cm), len(sp)))  # "RAY1"
        for kind, k, r in hits:
            b += struct.pack("<BxHf", kind, k, r)
        cx, cy = centre if centre is not None else (float("nan"), float("nan"))
        b += struct.pack("<2fII", cx, cy, sum(inl), len(pts))
        for a0, a1, n, dmin in sp:
            b += struct.pack("<3If", a0, a1, n, dmin)
        with open(os.path.join(vdir, f"rays_{base}.exp"), "wb") as f:
            f.write(b)
        print(f"{base}: {len(pts)} floor ends, centre {cx:.1f},{cy:.1f}, {len(sp)} spans")
    print(f"wrote src/cellrays_tables.rs ({len(T.lut)} LUT entries) and {len(VEC_FRAMES)} vectors")


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("png", nargs="+")
    r.set_defaults(fn=cmd_run)
    e = sub.add_parser("export")
    e.set_defaults(fn=cmd_export)
    args = ap.parse_args()
    args.fn(args)


if __name__ == "__main__":
    sys.exit(main())
