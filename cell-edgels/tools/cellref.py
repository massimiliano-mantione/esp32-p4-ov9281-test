"""Cell edgels: integer, block-based reference (the spec the board code must match bit for bit).

Everything here is integer arithmetic that the board can reproduce exactly; the only floats are
in the table generation (`Tables`), whose results are constants (the board gets them as tables).

# Data flow (one frame, W x H pixels, W and H multiples of 4)

1. Blocks. The image is cut into 4x4 blocks (BW = W/4 by BH = H/4). Per block:
   - three 16-bit bitmaps, bit c*4 + r = pixel (row r, column c) of the block (column-major:
     the order the PIE kernel builds them in, see asm/cells_pie.S):
     black (px < tb), not-black (px >= tn), white (px >= tw), with the thresholds of the
     block's tile (below);
   - the sum S of its 16 pixels (u16), for the next frame's thresholds;
   - the packed black moments P = n | sx << 8 | sy << 16 (n black pixels, sx = sum of their
     columns c, sy = sum of their rows r, 0..3 within the block), from two byte LUTs:
     P = MOM_LO[bits & 255] + MOM_HI[bits >> 8] (columns 0-1 and columns 2-3).
2. Cells. Cell (i, j) = blocks (i, j) TL, (i+1, j) TR, (i, j+1) BL, (i+1, j+1) BR: 8x8 pixels
   starting at (4i, 4j). Its bitmaps are two words, block-major: w0 = TL | TR << 16,
   w1 = BL | BR << 16. Its moments: P = P_TL + P_TR + P_BL + P_BR + ((n_TR + n_BR) * 4) << 8
   + ((n_BL + n_BR) * 4) << 16, i.e. n, Sx = sum of x, Sy = sum of y (0..7) of the black pixels
   (all fields fit in 8 bits: n <= 64, Sx, Sy <= 224).
3. Edgel test of a cell (first failing step = the rejection reason):
   a. prefilter: NB_MIN <= n <= NB_MAX;
   b. centroid: X = 2 Sx - 7 n, Y = 2 Sy - 7 n (2 x the centroid offset from the cell centre,
      times n); need 25 (X^2 + Y^2) >= 144 n^2 (centroid offset >= 1.2 px);
   c. angle a = angle16(X, Y) (1/16 turns towards the black side, 0 = +x, 4 = +y = down),
      offset o = OFFSET[a][n] (the line position whose ideal black area is nearest n);
   d. black side: popcount(black & BLACK[a][o]) >= NEED_BLACK[a][o];
   e. other side: popcount(black & OTHER[a][o]) <= MAX_OTHER_BLACK[a][o];
   f. kind: WHITE_HALF if popcount(white & OTHER) >= NEED_WHITE[a][o], else WHITE_LINE if
      popcount(white & STRIP) >= NEED_STRIP[a][o], else NOT_BLACK if
      popcount(notblack & OTHER) >= NEED_NOTBLACK[a][o], else rejected.
   Output byte: kind << 6 | o << 4 | a; 0 = no edgel. The output map is (BW - 1) x (BH - 1).

# Thresholds (per TILE x TILE pixel tile, from a reference frame: the previous one on the board)

Per tile: lo, hi = min, max of the block sums S over the tile and its 8 neighbours (sums are
16 x the block mean). g = the minimum block sum of the whole frame (the dark level). Then, in
sum units (DN x 16), with C = hi - lo:
   tb = (lo + clamp(C >> 2, 8*16, 20*16) + 8) >> 4, or 0 if lo > g + 25*16 (no black here),
   tn = tb + 8,
   tw = (lo + max((C * 179) >> 8, 40*16) + 8) >> 4,
tb in 0..255 (0 = nothing is black), tn and tw in 8..256 (256 = nothing passes). As u8 the
board stores tb, tn - 1 and tw - 1 and tests px < tb, px > tn - 1, px > tw - 1.
"""

import math

import numpy as np

CELL = 8
ANGLES = 16
OFFSETS = (-1.5, -0.5, 0.5, 1.5)
TILE = 32

NB_MIN, NB_MAX = 16, 48
NOT_BLACK, WHITE_LINE, WHITE_HALF = 1, 2, 3
REJ_CENTROID, REJ_BLACK_SIDE, REJ_OTHER_BLACK, REJ_KIND = 1, 2, 3, 4

# Table-generation parameters (fractions of each mask that must match).
GUARD = 0.75
LINE_WIDTH = 2.0
F_BLACK_SIDE = 0.85
F_OTHER_BLACK = 0.15
F_WHITE = 0.80
F_STRIP = 0.80
F_NOTBLACK = 0.80

# Threshold parameters (DN).
BLACK_MAX = 25
TB_FRAC_SHIFT, TB_MIN, TB_MAX = 2, 8, 20  # C >> 2 = 0.25 C
TN_MARGIN = 8
TW_MUL, TW_MIN = 179, 40  # (C * 179) >> 8 ~ 0.70 C

POP8 = np.array([bin(i).count("1") for i in range(256)], np.uint8)


def popcount32(a):
    a = a.astype(np.uint32)
    return (POP8[a & 255].astype(np.int32) + POP8[(a >> 8) & 255] + POP8[(a >> 16) & 255]
            + POP8[a >> 24])


def cell_bit(y, x):
    """(word, bit) of cell pixel (y, x) in the block-major layout."""
    return (y >> 2), ((x >> 2) << 4) | ((x & 3) << 2) | (y & 3)


def angle16(X, Y):
    """Sector of (X, Y) in 1/16 turns (vectorised), boundaries at 11.25 + 22.5 k degrees.

    tan(11.25) * 256 = 50.9, tan(33.75) * 256 = 171.1: in the first octant-pair, with
    ax = |X|, ay = |Y|: 256 ay <= 51 ax -> 0, 256 ay <= 171 ax -> 1, 256 ax <= 51 ay -> 4,
    256 ax <= 171 ay -> 3, else 2; then mirrored by the signs (y down).
    """
    X = np.asarray(X, np.int64)
    Y = np.asarray(Y, np.int64)
    ax, ay = np.abs(X), np.abs(Y)
    a = np.full(X.shape, 2, np.int64)
    a = np.where(256 * ax <= 171 * ay, 3, a)
    a = np.where(256 * ax <= 51 * ay, 4, a)
    a = np.where(256 * ay <= 171 * ax, 1, a)
    a = np.where(256 * ay <= 51 * ax, 0, a)
    a = np.where(X < 0, 8 - a, a)
    a = np.where(Y < 0, (16 - a) % 16, a)
    return a


class Tables:
    """Constant tables: moment LUTs, offset LUT, masks and count thresholds per (angle, offset)."""

    def __init__(self):
        # Moment LUTs: byte = two block columns (4 bits each, bit c*4 + r); MOM_HI adds 2 to
        # the column.
        self.mom_lo = np.zeros(256, np.uint32)
        self.mom_hi = np.zeros(256, np.uint32)
        for b in range(256):
            n = sx = sy = 0
            for k in range(8):
                if b >> k & 1:
                    n += 1
                    sx += k >> 2
                    sy += k & 3
            self.mom_lo[b] = n | sx << 8 | sy << 16
            self.mom_hi[b] = n | (sx + 2 * n) << 8 | sy << 16

        na, no = ANGLES, len(OFFSETS)
        shape = (na, no, 2)
        self.black = np.zeros(shape, np.uint32)
        self.other = np.zeros(shape, np.uint32)
        self.strip = np.zeros(shape, np.uint32)
        self.need_black = np.zeros((na, no), np.int32)
        self.max_other_black = np.zeros((na, no), np.int32)
        self.need_white = np.zeros((na, no), np.int32)
        self.need_strip = np.zeros((na, no), np.int32)
        self.need_notblack = np.zeros((na, no), np.int32)
        area = np.zeros((na, no))
        c = (CELL - 1) / 2
        for a in range(na):
            t = 2 * math.pi * a / na
            ca, sa = math.cos(t), math.sin(t)
            for o, d in enumerate(OFFSETS):
                for y in range(CELL):
                    for x in range(CELL):
                        proj = (x - c) * ca + (y - c) * sa  # towards the black side
                        w, bit = cell_bit(y, x)
                        if proj > d + GUARD:
                            self.black[a, o, w] |= np.uint32(1 << bit)
                        if proj < d - GUARD:
                            self.other[a, o, w] |= np.uint32(1 << bit)
                            if proj >= d - GUARD - LINE_WIDTH:
                                self.strip[a, o, w] |= np.uint32(1 << bit)
                        area[a, o] += 1.0 if proj > d else (0.5 if proj == d else 0.0)
                nb = int(popcount32(self.black[a, o]).sum())
                nt = int(popcount32(self.other[a, o]).sum())
                ns = int(popcount32(self.strip[a, o]).sum())
                self.need_black[a, o] = math.ceil(F_BLACK_SIDE * nb)
                self.max_other_black[a, o] = math.floor(F_OTHER_BLACK * nt)
                self.need_white[a, o] = math.ceil(F_WHITE * nt)
                self.need_strip[a, o] = math.ceil(F_STRIP * ns)
                self.need_notblack[a, o] = math.ceil(F_NOTBLACK * nt)
        # Offset LUT per angle and black count (ties: the lower offset index).
        self.offset = np.zeros((na, 65), np.uint8)
        for a in range(na):
            for n in range(65):
                self.offset[a, n] = int(np.argmin(np.abs(area[a] - n)))
        self.area = area


def block_bits(cmp):
    """(H, W) bool -> (BH, BW) u16 bitmaps, bit c*4 + r."""
    h, w = cmp.shape
    b = cmp.reshape(h // 4, 4, w // 4, 4).transpose(0, 2, 3, 1).reshape(h // 4, w // 4, 16)
    weights = (1 << np.arange(16)).astype(np.uint32)
    return (b.astype(np.uint32) * weights).sum(axis=2).astype(np.uint32)


def block_sums(img):
    h, w = img.shape
    return img.reshape(h // 4, 4, w // 4, 4).astype(np.uint32).sum(axis=(1, 3))


def thresholds(sums):
    """Per-tile (tb, tn, tw) from a frame's block sums (see the module doc). Returns 3 int32
    arrays (tiles_y, tiles_x); tw may be 256 (nothing is white)."""
    bh, bw = sums.shape
    k = TILE // 4
    ty, tx = -(-bh // k), -(-bw // k)
    lo = np.full((ty, tx), 1 << 30, np.int64)
    hi = np.zeros((ty, tx), np.int64)
    for j in range(ty):
        for i in range(tx):
            b = sums[j * k:(j + 1) * k, i * k:(i + 1) * k]
            lo[j, i], hi[j, i] = b.min(), b.max()
    L = np.pad(lo, 1, constant_values=1 << 30)
    Hp = np.pad(hi, 1, constant_values=0)
    nlo = np.full_like(lo, 1 << 30)
    nhi = np.zeros_like(hi)
    for dj in (0, 1, 2):
        for di in (0, 1, 2):
            nlo = np.minimum(nlo, L[dj:dj + ty, di:di + tx])
            nhi = np.maximum(nhi, Hp[dj:dj + ty, di:di + tx])
    g = int(sums.min())
    C = nhi - nlo
    tb = (nlo + np.clip(C >> TB_FRAC_SHIFT, TB_MIN * 16, TB_MAX * 16) + 8) >> 4
    tb = np.where(nlo > g + BLACK_MAX * 16, 0, np.minimum(tb, 255))
    tn = np.minimum(tb + TN_MARGIN, 256)
    tw = np.minimum((nlo + np.maximum((C * TW_MUL) >> 8, TW_MIN * 16) + 8) >> 4, 256)
    return tb.astype(np.int32), tn.astype(np.int32), tw.astype(np.int32)


def expand_tiles(tmap, shape):
    return np.kron(tmap, np.ones((TILE, TILE), np.int32))[: shape[0], : shape[1]]


def detect(img, tables, th=None):
    """Edgel map (BH-1, BW-1) u8, rejection map (same shape, REJ_* or 0), the frame's block
    sums (for the next frame's thresholds) and per-stage counts.

    th: (tb, tn, tw) tile maps; None = from img itself.
    """
    img = np.asarray(img, np.uint8)
    sums = block_sums(img)
    if th is None:
        th = thresholds(sums)
    tb, tn, tw = (expand_tiles(t, img.shape) for t in th)
    pix = img.astype(np.int32)
    bb = block_bits(pix < tb)
    bn = block_bits(pix >= tn)
    bw_ = block_bits(pix >= tw)

    # Block moments, then cell moments.
    P = tables.mom_lo[bb & 255] + tables.mom_hi[bb >> 8]
    tl, tr, bl, br = P[:-1, :-1], P[:-1, 1:], P[1:, :-1], P[1:, 1:]
    n_r = (tr & 255) + (br & 255)
    n_b = (bl & 255) + (br & 255)
    Pc = tl + tr + bl + br + ((n_r * 4) << 8) + ((n_b * 4) << 16)
    n = (Pc & 255).astype(np.int64)
    Sx = ((Pc >> 8) & 255).astype(np.int64)
    Sy = ((Pc >> 16) & 255).astype(np.int64)

    def words(b):
        return (b[:-1, :-1] | (b[:-1, 1:] << 16)), (b[1:, :-1] | (b[1:, 1:] << 16))

    B0, B1 = words(bb)
    N0, N1 = words(bn)
    W0, W1 = words(bw_)

    shape = n.shape
    out = np.zeros(shape, np.uint8)
    rej = np.zeros(shape, np.uint8)
    stats = {"cells": n.size}

    cand = (n >= NB_MIN) & (n <= NB_MAX)
    stats["prefilter"] = int(cand.sum())
    X = 2 * Sx - 7 * n
    Y = 2 * Sy - 7 * n
    ok_c = 25 * (X * X + Y * Y) >= 144 * n * n
    rej[cand & ~ok_c] = REJ_CENTROID
    cand &= ok_c
    stats["centroid"] = int(cand.sum())

    js, is_ = np.nonzero(cand)
    a = angle16(X[js, is_], Y[js, is_])
    o = tables.offset[a, n[js, is_]].astype(np.int64)

    def pc(w0, w1, m):
        return popcount32(w0[js, is_] & m[a, o, 0]) + popcount32(w1[js, is_] & m[a, o, 1])

    black_in = pc(B0, B1, tables.black)
    black_other = pc(B0, B1, tables.other)
    white_other = pc(W0, W1, tables.other)
    white_strip = pc(W0, W1, tables.strip)
    notblack_other = pc(N0, N1, tables.other)

    ok_b = black_in >= tables.need_black[a, o]
    ok_o = black_other <= tables.max_other_black[a, o]
    kind = np.where(white_other >= tables.need_white[a, o], WHITE_HALF,
                    np.where(white_strip >= tables.need_strip[a, o], WHITE_LINE,
                             np.where(notblack_other >= tables.need_notblack[a, o], NOT_BLACK, 0)))
    r = np.where(~ok_b, REJ_BLACK_SIDE, np.where(~ok_o, REJ_OTHER_BLACK,
                                                 np.where(kind == 0, REJ_KIND, 0)))
    rej[js, is_] = r
    good = r == 0
    out[js[good], is_[good]] = (kind[good] << 6 | o[good] << 4 | a[good]).astype(np.uint8)
    stats["black_side"] = int(ok_b.sum())
    stats["other_black"] = int((ok_b & ok_o).sum())
    stats["edgels"] = int(good.sum())
    return out, rej, sums, stats


# ---------------------------------------------------------------------------------------------
# Export: Rust tables and board test vectors.

def fnv1a(data):
    h = 0x811C9DC5
    for b in bytes(data):
        h = ((h ^ b) * 0x01000193) & 0xFFFFFFFF
    return h


def rust_tables(t):
    """src/cell_tables.rs: the constant tables, one MaskSet per (angle, offset)."""
    L = ["// Generated by `tools/cellref.py export`: do not edit (the spec is tools/cellref.py).",
         "",
         "use super::MaskSet;",
         ""]

    def arr(name, ty, vals, per=8, fmt="{}"):
        L.append(f"pub static {name}: [{ty}; {len(vals)}] = [")
        for k in range(0, len(vals), per):
            L.append("    " + " ".join(fmt.format(int(v)) + "," for v in vals[k:k + per]))
        L.append("];")
        L.append("")

    arr("MOM_LO", "u32", t.mom_lo, 8, "0x{:06x}")
    arr("MOM_HI", "u32", t.mom_hi, 8, "0x{:06x}")
    L.append(f"pub static OFFSET: [[u8; 65]; {ANGLES}] = [")
    for a in range(ANGLES):
        L.append("    [" + ", ".join(str(int(v)) for v in t.offset[a]) + "],")
    L.append("];")
    L.append("")
    L.append(f"pub static MASKS: [[MaskSet; {len(OFFSETS)}]; {ANGLES}] = [")
    for a in range(ANGLES):
        L.append("    [")
        for o in range(len(OFFSETS)):
            w = lambda m: f"[0x{int(m[a, o, 0]):08x}, 0x{int(m[a, o, 1]):08x}]"
            L.append(
                f"        MaskSet {{ black: {w(t.black)}, other: {w(t.other)}, strip: {w(t.strip)}, "
                f"need_black: {t.need_black[a, o]}, max_other_black: {t.max_other_black[a, o]}, "
                f"need_white: {t.need_white[a, o]}, need_strip: {t.need_strip[a, o]}, "
                f"need_notblack: {t.need_notblack[a, o]} }},")
        L.append("    ],")
    L.append("];")
    return "\n".join(L) + "\n"


def vectors(img, t):
    """Expected results of one frame (thresholds from the frame itself), for the board check.

    Little-endian u32 words: magic 'CEV1', BW, BH, TX, TY, edgels, prefilter, centroid passed;
    then TY*TX bytes each of tb, tn - 1, tw - 1 (padded to 4); then per block row j < BH the
    FNV-1a hashes of the u16 rows of black, notblack, white bits and block sums; then per cell
    row j < BH - 1 the hash of the edgel bytes.
    """
    sums = block_sums(img)
    th = thresholds(sums)
    tb, tn, tw = (expand_tiles(x, img.shape) for x in th)
    pix = img.astype(np.int32)
    bits = [block_bits(pix < tb), block_bits(pix >= tn), block_bits(pix >= tw)]
    out, rej, _, stats = detect(img, t, th)
    bh, bw = sums.shape
    ty, tx = th[0].shape
    words = [0x31564543, bw, bh, tx, ty, stats["edgels"], stats["prefilter"], stats["centroid"]]
    blob = np.array(words, "<u4").tobytes()
    tb_, tn_, tw_ = th
    tbl = np.concatenate([tb_.ravel(), (tn_ - 1).ravel(), (tw_ - 1).ravel()]).astype(np.uint8)
    blob += tbl.tobytes() + bytes((-len(tbl)) % 4)
    hs = []
    for j in range(bh):
        for m in bits + [sums]:
            hs.append(fnv1a(m[j].astype("<u2").tobytes()))
    for j in range(bh - 1):
        hs.append(fnv1a(out[j].tobytes()))
    blob += np.array(hs, "<u4").tobytes()
    return blob, stats


def cmd_export(args):
    import os
    from PIL import Image
    here = os.path.dirname(os.path.abspath(__file__))
    root = os.path.dirname(here)
    t = Tables()
    with open(os.path.join(root, "src", "cell_tables.rs"), "w") as f:
        f.write(rust_tables(t))
    vdir = os.path.join(root, "scratchpad", "vectors")
    os.makedirs(vdir, exist_ok=True)
    for name in args.frames:
        img = np.array(Image.open(os.path.join(root, "testdata", name + ".png")).convert("L"))
        blob, stats = vectors(img, t)
        with open(os.path.join(vdir, name + ".raw"), "wb") as f:
            f.write(img.tobytes())
        with open(os.path.join(vdir, name + ".exp"), "wb") as f:
            f.write(blob)
        print(f"{name}: {stats}")
    print(f"wrote src/cell_tables.rs and {len(args.frames)} frames to scratchpad/vectors")


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    e = sub.add_parser("export", help="src/cell_tables.rs + board test vectors")
    e.add_argument("frames", nargs="*", default=["dump11a_f00", "dump8f_f00", "dump7f_f00"])
    e.set_defaults(fn=cmd_export)
    a = ap.parse_args()
    a.fn(a)
