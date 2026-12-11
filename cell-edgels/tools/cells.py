#!/usr/bin/env python3
"""Cell edgels, host prototype (numpy): tune the rules before any board code.

A cell is an 8x8 pixel square; cells start every 4 px in x and y (half overlap). Cell (i, j)
covers rows 4j .. 4j+7 and columns 4i .. 4i+7. A cell is an edgel when a roughly straight edge
near its centre splits it into a mostly black side and, on the other side, one of:
  - WHITE_HALF: mostly white,
  - WHITE_LINE: a white strip along the edge (a thin border line that fits in the cell),
  - NOT_BLACK: just not black (e.g. an object on the floor).

Output: one byte per cell, 0 = empty, else kind << 6 | offset << 4 | angle, where
  angle (4 bits): direction from the cell centre towards the black side, in 1/16 turns
                  (0 = +x, 4 = +y i.e. down, image coordinates),
  offset (2 bits): where the edge line is along that direction, d in {-1.5,-0.5,+0.5,+1.5} px
                   (index 0..3); d > 0 = the edge is on the black side of the centre,
  kind (2 bits): 1 NOT_BLACK, 2 WHITE_LINE, 3 WHITE_HALF.

`run` uses the integer, block-based reference in cellref.py (the spec for the board; --float runs
the float prototype below instead, --compare runs both). The float method:
  1. per-pixel classes: black (< tb), not-black (>= tn), white (>= tw);
  2. per cell: black count nb; reject unless nb is in [nb_min, nb_max] (cheap prefilter);
  3. black centroid (moments) -> angle (1/16 turn), its length must look like a half plane;
  4. offset from nb (area below the line), then masks for that angle/offset (with a guard
     strip of `guard` px along the line, not tested) verify: black side mostly black, other
     side mostly not black; then the kind tests on the other side.

Thresholds: per 32x32 tile from the tile and its neighbours (tile_thresholds), or one set per
image (--global-th).

Usage:
  cells.py run <png>... [--out DIR] [--global-th] [--lag] [--rejects]
      edgel map, overlay PNG (rejected candidates as dots with --rejects), threshold maps
      (tb | tn | tw side by side), counts per image
"""

import argparse
import math
import os
import sys

import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cellref  # noqa: E402

CELL = 8
STRIDE = 4
ANGLES = 16
OFFSETS = (-1.5, -0.5, 0.5, 1.5)

NOT_BLACK, WHITE_LINE, WHITE_HALF = 1, 2, 3
KIND_NAMES = {NOT_BLACK: "not-black", WHITE_LINE: "white-line", WHITE_HALF: "white-half"}
REJ_CENTROID, REJ_BLACK_SIDE, REJ_OTHER_BLACK, REJ_KIND = 1, 2, 3, 4
REJ_NAMES = {REJ_CENTROID: "centroid", REJ_BLACK_SIDE: "black side", REJ_OTHER_BLACK: "other side black",
             REJ_KIND: "other side kind"}
REJ_COLORS = {REJ_CENTROID: (90, 90, 255), REJ_BLACK_SIDE: (200, 0, 255), REJ_OTHER_BLACK: (255, 0, 0),
              REJ_KIND: (255, 255, 0)}
KIND_COLORS = {NOT_BLACK: (255, 160, 0), WHITE_LINE: (0, 200, 255), WHITE_HALF: (0, 255, 0)}


class Params:
    def __init__(self, **kw):
        # Gray thresholds (DN). None = from the histogram (see auto_thresholds).
        self.tb = None
        self.tn = None
        self.tw = None
        # Per-region thresholds (see tile_thresholds): tile size (px, a multiple of 4).
        self.local = True
        self.tile = 32
        # A tile can hold black only if its dark level is at most this far above the global one.
        self.black_max = 25
        # Thresholds above the local dark level B, from the local contrast C = H - B:
        # tb = B + clamp(tb_frac C, tb_min, tb_max), tn = tb + tn_margin ("clearly not black",
        # independent of the contrast: a shadowed object next to the bright border must pass),
        # tw = B + max(tw_frac C, tw_min).
        self.tb_frac, self.tb_min, self.tb_max = 0.25, 8, 20
        self.tn_margin = 8
        self.tw_frac, self.tw_min = 0.70, 40
        # Prefilter: black pixels per cell.
        self.nb_min = 16
        self.nb_max = 48
        # Centroid offset (px) of the black pixels from the centre: a half cell gives 2.0.
        self.min_centroid = 1.2
        # Guard strip half-width (px) along the line, not tested.
        self.guard = 0.75
        # Verification fractions.
        self.black_side = 0.85  # black side: at least this fraction black
        self.other_black = 0.15  # other side: at most this fraction black
        self.other_white = 0.80  # WHITE_HALF: at least this fraction of the other side white
        self.line_white = 0.80  # WHITE_LINE: at least this fraction of the strip white
        self.line_width = 2.0  # WHITE_LINE: strip width (px) beyond the guard
        self.other_notblack = 0.80  # NOT_BLACK: at least this fraction of the other side >= tn
        for k, v in kw.items():
            setattr(self, k, v)


def auto_thresholds(img, p):
    """Black level = the dark peak of the histogram; thresholds as margins above it."""
    h = np.bincount(img.ravel(), minlength=256).astype(float)
    hs = np.convolve(h, np.ones(5) / 5, mode="same")
    lo = int(np.argmax(hs[:128]))  # dark peak (the floor)
    if p.tb == 0:
        return lo, 0, 0
    tb = p.tb if p.tb is not None else lo + 12
    tn = p.tn if p.tn is not None else tb + 8
    tw = p.tw if p.tw is not None else max(tb + 40, int(np.percentile(img, 97)) // 2)
    return tb, tn, tw


def tile_thresholds(img, p):
    """Per-tile thresholds (as on the board: computed from the previous frame, cheaply).

    Per tile: B = min and H = max of the 4x4 block means over the tile and its 8 neighbours
    (so a tile next to an edge sees both levels). If B is more than `black_max` above the global
    dark peak the tile holds no black (tb = 0: no cell passes the prefilter).
    Returns three (tiles_y, tiles_x) arrays tb, tn, tw.
    """
    t = p.tile
    h, w = img.shape
    bm = img.reshape(h // 4, 4, w // 4, 4).mean(axis=(1, 3))
    ty, tx = -(-h // t), -(-w // t)
    k = t // 4
    lo = np.full((ty, tx), 255.0)
    hi = np.zeros((ty, tx))
    for j in range(ty):
        for i in range(tx):
            b = bm[j * k:(j + 1) * k, i * k:(i + 1) * k]
            lo[j, i], hi[j, i] = b.min(), b.max()
    B = np.full_like(lo, 255.0)
    H = np.zeros_like(hi)
    for dj in (-1, 0, 1):
        for di in (-1, 0, 1):
            sl = np.pad(lo, 1, constant_values=255)[1 + dj:1 + dj + ty, 1 + di:1 + di + tx]
            sh = np.pad(hi, 1, constant_values=0)[1 + dj:1 + dj + ty, 1 + di:1 + di + tx]
            B = np.minimum(B, sl)
            H = np.maximum(H, sh)
    peak, _, _ = auto_thresholds(img, Params(tb=0, tn=0, tw=0))
    C = H - B
    tb = B + np.clip(p.tb_frac * C, p.tb_min, p.tb_max)
    tn = tb + p.tn_margin
    tw = B + np.maximum(p.tw_frac * C, p.tw_min)
    tb[B > peak + p.black_max] = 0
    r = lambda a: np.clip(np.round(a), 0, 255).astype(np.uint8)
    return r(tb), r(tn), r(tw)


def expand(tmap, shape, t):
    """Tile map -> per-pixel map."""
    return np.kron(tmap, np.ones((t, t), np.uint8))[: shape[0], : shape[1]]


class Masks:
    """Per angle and offset: boolean 8x8 masks of the black side, the other side, the strip."""

    def __init__(self, p):
        ys, xs = np.mgrid[0:CELL, 0:CELL].astype(float)
        xs -= (CELL - 1) / 2
        ys -= (CELL - 1) / 2
        self.black = np.zeros((ANGLES, len(OFFSETS), CELL, CELL), bool)
        self.other = np.zeros_like(self.black)
        self.strip = np.zeros_like(self.black)
        # Black pixel count of an ideal edge at each angle/offset, to pick the offset from nb.
        self.area = np.zeros((ANGLES, len(OFFSETS)))
        for a in range(ANGLES):
            t = 2 * math.pi * a / ANGLES
            proj = xs * math.cos(t) + ys * math.sin(t)  # towards the black side
            for o, d in enumerate(OFFSETS):
                self.black[a, o] = proj > d + p.guard
                self.other[a, o] = proj < d - p.guard
                self.strip[a, o] = (proj < d - p.guard) & (proj >= d - p.guard - p.line_width)
                self.area[a, o] = (proj > d).sum() + 0.5 * (proj == d).sum()


def cells_view(a):
    """(rows, cols, 8, 8) view of all cells of a 2-D array."""
    h, w = a.shape
    nj = (h - CELL) // STRIDE + 1
    ni = (w - CELL) // STRIDE + 1
    s0, s1 = a.strides
    return np.lib.stride_tricks.as_strided(
        a, (nj, ni, CELL, CELL), (STRIDE * s0, STRIDE * s1, s0, s1), writeable=False
    )


def detect(img, p, masks=None, ref=None):
    """Edgel map of img. Thresholds from `ref` (default img): the previous frame on the board.

    Also returns the stage each candidate cell was rejected at (REJ_*), for the rejection view.
    """
    masks = masks or Masks(p)
    ref = img if ref is None else ref
    if p.local:
        ttb, ttn, ttw = tile_thresholds(ref, p)
        tb, tn, tw = (expand(m, img.shape, p.tile) for m in (ttb, ttn, ttw))
        th = (ttb, ttn, ttw)
    else:
        tb, tn, tw = auto_thresholds(ref, p)
        th = (tb, tn, tw)
    B = cells_view(img < tb)
    N = cells_view(img >= tn)
    W = cells_view(img >= tw)
    nj, ni = B.shape[:2]
    out = np.zeros((nj, ni), np.uint8)
    rej = np.zeros((nj, ni), np.uint8)
    stats = {"cells": nj * ni, "prefilter": 0, "centroid": 0, "black_side": 0, "other_black": 0}

    nb = B.sum(axis=(2, 3))
    cand = (nb >= p.nb_min) & (nb <= p.nb_max)
    stats["prefilter"] = int(cand.sum())
    c = (CELL - 1) / 2
    xs = np.arange(CELL) - c
    sx = (B * xs[None, None, None, :]).sum(axis=(2, 3))
    sy = (B * xs[None, None, :, None]).sum(axis=(2, 3))

    for j, i in zip(*np.nonzero(cand)):
        n = nb[j, i]
        cx, cy = sx[j, i] / n, sy[j, i] / n
        if math.hypot(cx, cy) < p.min_centroid:
            rej[j, i] = REJ_CENTROID
            continue
        stats["centroid"] += 1
        a = int(round(math.atan2(cy, cx) / (2 * math.pi) * ANGLES)) % ANGLES
        o = int(np.argmin(np.abs(masks.area[a] - n)))
        b, ot, st = masks.black[a, o], masks.other[a, o], masks.strip[a, o]
        cb, cn, cw = B[j, i], N[j, i], W[j, i]
        if cb[b].mean() < p.black_side:
            rej[j, i] = REJ_BLACK_SIDE
            continue
        stats["black_side"] += 1
        if cb[ot].mean() > p.other_black:
            rej[j, i] = REJ_OTHER_BLACK
            continue
        stats["other_black"] += 1
        if cw[ot].mean() >= p.other_white:
            kind = WHITE_HALF
        elif cw[st].mean() >= p.line_white:
            kind = WHITE_LINE
        elif cn[ot].mean() >= p.other_notblack:
            kind = NOT_BLACK
        else:
            rej[j, i] = REJ_KIND
            continue
        out[j, i] = kind << 6 | o << 4 | a
    stats["edgels"] = int((out > 0).sum())
    return out, th, stats, rej


def overlay(img, out, rej=None, scale=3):
    """The image (scaled), each edgel drawn as a short segment along the edge, by kind."""
    rgb = Image.fromarray(img).convert("RGB").resize(
        (img.shape[1] * scale, img.shape[0] * scale), Image.NEAREST
    )
    d = ImageDraw.Draw(rgb)
    c = (CELL - 1) / 2
    if rej is not None:
        for j, i in zip(*np.nonzero(rej)):
            x, y = (4 * i + c + 0.5) * scale, (4 * j + c + 0.5) * scale
            d.rectangle([x - 1, y - 1, x + 1, y + 1], fill=REJ_COLORS[int(rej[j, i])])
    for j, i in zip(*np.nonzero(out)):
        v = int(out[j, i])
        a, o, k = v & 15, (v >> 4) & 3, v >> 6
        t = 2 * math.pi * a / ANGLES
        nx, ny = math.cos(t), math.sin(t)
        px = 4 * i + c + OFFSETS[o] * nx
        py = 4 * j + c + OFFSETS[o] * ny
        L = 2.0  # half length (px)
        x0, y0 = px - L * ny, py + L * nx
        x1, y1 = px + L * ny, py - L * nx
        d.line([(x0 + 0.5) * scale, (y0 + 0.5) * scale, (x1 + 0.5) * scale, (y1 + 0.5) * scale],
               fill=KIND_COLORS[k], width=2)
        # tick towards the black side
        d.line([(px + 0.5) * scale, (py + 0.5) * scale,
                (px + 0.5 + 1.2 * nx) * scale, (py + 0.5 + 1.2 * ny) * scale],
               fill=(255, 0, 0), width=1)
    return rgb


def cmd_run(args):
    p = Params()
    masks = Masks(p)
    os.makedirs(args.out, exist_ok=True)
    p.local = not args.global_th
    tables = cellref.Tables()
    for path in args.png:
        img = np.array(Image.open(path).convert("L"))
        ref = None
        if args.lag:
            # The other frame of the same dump (f00 <-> f08) stands for the previous frame.
            other = path.replace("_f00", "_fXX").replace("_f08", "_f00").replace("_fXX", "_f08")
            if os.path.exists(other) and other != path:
                ref = np.array(Image.open(other).convert("L"))
        cmp = ""
        if args.float:
            out, th, stats, rej = detect(img, p, masks, ref)
        else:
            th = None if ref is None else cellref.thresholds(cellref.block_sums(ref))
            out, rej, _, stats = cellref.detect(img, tables, th)
            th = th if th is not None else cellref.thresholds(cellref.block_sums(img))
            th = tuple(np.minimum(t, 255).astype(np.uint8) for t in th)
            cmp = ""
            if args.compare:
                fout, _, _, _ = detect(img, p, masks, ref)
                both = (out > 0) & (fout > 0)
                cmp = (f"\n  vs float: int {int((out > 0).sum())}, float {int((fout > 0).sum())}, "
                      f"both {int(both.sum())}, same byte {int((both & (out == fout)).sum())}, "
                      f"same kind+angle {int((both & ((out & 0xcf) == (fout & 0xcf))).sum())}")
        name = os.path.splitext(os.path.basename(path))[0]
        np.save(os.path.join(args.out, name + "_edgels.npy"), out)
        overlay(img, out, rej if args.rejects else None).save(
            os.path.join(args.out, name + "_overlay.png"))
        if p.local:
            tmaps = [expand(m, img.shape, p.tile) for m in th]
            Image.fromarray(np.hstack(tmaps)).save(os.path.join(args.out, name + "_thresholds.png"))
            th = "per tile"
        kinds = {KIND_NAMES[k]: int(((out >> 6) == k).sum()) for k in KIND_NAMES}
        rejs = {REJ_NAMES[r]: int((rej == r).sum()) for r in REJ_NAMES}
        print(f"{name}: thresholds {th}, {stats}\n  kinds {kinds}\n  rejected {rejs}"
              + ("" if args.float else cmp))


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("png", nargs="+")
    r.add_argument("--out", default="scratchpad/cells")
    r.add_argument("--global-th", action="store_true", help="one set of thresholds per image")
    r.add_argument("--lag", action="store_true", help="thresholds from the other frame (f00/f08)")
    r.add_argument("--rejects", action="store_true", help="mark rejected candidates")
    r.add_argument("--float", action="store_true", help="the float prototype instead of cellref")
    r.add_argument("--compare", action="store_true", help="also run the float one and compare")
    r.set_defaults(fn=cmd_run)
    args = ap.parse_args()
    args.fn(args)


if __name__ == "__main__":
    sys.exit(main())
