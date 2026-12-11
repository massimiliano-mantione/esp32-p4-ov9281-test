#!/usr/bin/env python3
"""Host side of the slot dump (src/dump.rs): extract slots from a console log, decode them,
check the processed rectangles against the encoder reference run on the raw frame, and analyse
the sensor noise.

    tools/slots.py extract <log> <dir>     # slots -> <dir>/c<capture>_<index>.npz
    tools/slots.py analyze <dir>           # images (PNG), reference check, noise -> <dir>/report.md
    tools/slots.py edges <dir> [--param name=value ...]
                                           # run src/edges.rs (tools/edges-host) on the processed
                                           # slots -> <dir>/edges/*.png, edges.txt

Needs numpy and Pillow.
"""

import base64
import glob
import os
import re
import struct
import sys
import zlib

import numpy as np

# ---------------------------------------------------------------------------------------------
# Slot header (src/slots.rs, repr(C), little-endian)
# ---------------------------------------------------------------------------------------------

HEADER_FMT_V1 = "<IHBBIIIIIHHhhHHIBBBx16hIIII"
HEADER_FMT = HEADER_FMT_V1 + "II"  # version 2: + edges_offset, edges_bytes
HEADER_FIELDS = (
    "magic version kind flags capture index frame t_first_us t_last_us width height x_shift "
    "y_shift hts vts exposure_lines sensor_gain n_rects proc_format params raw_offset raw_bytes proc_offset "
    "proc_bytes edges_offset edges_bytes"
).split()
# results::Edge (repr(C), 20 bytes)
EDGE_FMT = "<6hH6B"
EDGE_FIELDS = "x0 y0 x1 y1 nx ny edgels dark bright contrast rms rect flags".split()
RECT_FMT = "<HHHHB1x"  # x, y, w, h, bin (+ padding): 10 bytes
MAGIC = int.from_bytes(b"SLOT", "little")
KIND_RAW, KIND_PROCESSED = 1, 2
FLAG_FOLLOWS = 1


def parse_header(b):
    version = struct.unpack_from("<H", b, 4)[0]
    fmt = HEADER_FMT_V1 if version < 2 else HEADER_FMT
    n = struct.calcsize(fmt)
    v = struct.unpack_from(fmt, b)
    h = {"edges_offset": 0, "edges_bytes": 0}
    i = 0
    for name in HEADER_FIELDS[:len(v) - 15]:
        if name == "params":
            h[name] = list(v[i:i + 16])
            i += 16
        else:
            h[name] = v[i]
            i += 1
    rs = struct.calcsize(RECT_FMT)
    h["rects"] = [struct.unpack_from(RECT_FMT, b, n + k * rs) for k in range(h["n_rects"])]
    if h["magic"] != MAGIC:
        raise ValueError("bad magic")
    return h


# ---------------------------------------------------------------------------------------------
# Extract
# ---------------------------------------------------------------------------------------------

B64_IN = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvw.yz0123456789+/"
B64_STD = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/"
TO_STD = str.maketrans(B64_IN, B64_STD)
LINE = re.compile(r"#([SDE]) (.*)")


def extract(log_path, out_dir):
    os.makedirs(out_dir, exist_ok=True)
    text = open(log_path, "rb").read().decode("ascii", errors="replace")
    slots = {}  # slot -> state of the slot being received
    saved, bad_lines, incomplete = 0, 0, 0
    for line in text.splitlines():
        m = LINE.search(line)
        if not m:
            continue
        kind, rest = m.group(1), m.group(2).split()
        try:
            if kind == "S":
                slot, hl, rl, pl = map(int, rest[:4])
                gl = int(rest[4]) if len(rest) > 4 else 0  # version 2: edges
                lens = {"h": hl, "r": rl, "p": pl, "g": gl}
                slots[slot] = {"len": lens, "data": {s: bytearray(n) for s, n in lens.items()},
                               "got": {s: 0 for s in lens}, "bad": 0}
            elif kind == "D":
                slot, sec, off = int(rest[0]), rest[1], int(rest[2])
                data = base64.b64decode(rest[3].translate(TO_STD), validate=True)
                if zlib.crc32(data) != int(rest[4], 16):
                    raise ValueError("crc")
                st = slots[slot]
                st["data"][sec][off:off + len(data)] = data
                st["got"][sec] += len(data)
            elif kind == "E":
                slot, crc = int(rest[0]), int(rest[1], 16)
                st = slots.pop(slot, None)
                if st is None:
                    continue
                whole = bytes(st["data"]["h"] + st["data"]["r"] + st["data"]["p"] + st["data"]["g"])
                if st["bad"] or st["got"] != st["len"] or zlib.crc32(whole) != crc:
                    incomplete += 1
                    print(f"slot {slot}: incomplete ({st['got']} of {st['len']}, {st['bad']} bad lines)")
                    continue
                h = parse_header(bytes(st["data"]["h"]))
                raw = np.frombuffer(bytes(st["data"]["r"]), np.uint8)
                if h["raw_bytes"]:
                    raw = raw.reshape(h["height"], h["width"])
                proc = np.frombuffer(bytes(st["data"]["p"]), "<u2")
                hdr = {k: v for k, v in h.items() if k != "rects"}
                np.savez(os.path.join(out_dir, f"c{h['capture']:03}_{h['index']:04}.npz"),
                         header=np.array([hdr], dtype=object), rects=np.array(h["rects"], np.int32).reshape(-1, 5),
                         raw=raw, proc=proc, edges=np.frombuffer(bytes(st["data"]["g"]), np.uint8))
                saved += 1
        except (ValueError, KeyError, IndexError, base64.binascii.Error):
            bad_lines += 1
            if kind == "D" and rest and rest[0].isdigit() and int(rest[0]) in slots:
                slots[int(rest[0])]["bad"] += 1
    incomplete += len(slots)
    print(f"{saved} slots saved to {out_dir}, {incomplete} incomplete, {bad_lines} bad lines")
    return saved, incomplete, bad_lines


def parse_board_edges(b):
    n = struct.calcsize(EDGE_FMT)
    return [dict(zip(EDGE_FIELDS, struct.unpack_from(EDGE_FMT, b, k))) for k in range(0, len(b) - n + 1, n)]


def load(out_dir):
    caps = {}
    for f in sorted(glob.glob(os.path.join(out_dir, "c*_*.npz"))):
        z = np.load(f, allow_pickle=True)
        h = z["header"][0]
        h["rects"] = [tuple(r) for r in z["rects"]]
        h["board_edges"] = parse_board_edges(z["edges"].tobytes()) if "edges" in z else None
        caps.setdefault(h["capture"], []).append((h, z["raw"], z["proc"]))
    return caps


# ---------------------------------------------------------------------------------------------
# Encoder reference (numpy port of rects::reference_pixel)
# ---------------------------------------------------------------------------------------------

def layer_image(raw, b):
    """g of a bin-b layer: 2 x pixel at bin 1, (sum of 2x2) * 2048 >> 12 at bin 2."""
    r = raw.astype(np.int32)
    if b == 1:
        return 2 * r
    H, W = r.shape[0] // 2 * 2, r.shape[1] // 2 * 2
    s = r[0:H:2, 0:W:2] + r[0:H:2, 1:W:2] + r[1:H:2, 0:W:2] + r[1:H:2, 1:W:2]
    return (s * 2048) >> 12


def filters(g):
    """dx, dy, s of the whole layer image (valid where 2 px from the border)."""
    def hconv(a, k):
        out = np.zeros_like(a)
        n = len(k) // 2
        for i, c in enumerate(k):
            if c:
                out[:, n:-n] += c * a[:, i:a.shape[1] - 2 * n + i]
        return out

    def vconv(a, k):
        out = np.zeros_like(a)
        n = len(k) // 2
        for i, c in enumerate(k):
            if c:
                out[n:-n, :] += c * a[i:a.shape[0] - 2 * n + i, :]
        return out

    hd = hconv(g, [-1, -2, 0, 2, 1])
    hs = hconv(g, [1, 4, 6, 4, 1])
    hg = np.zeros_like(g)
    hg[:, 1:-1] = g[:, :-2] + 2 * g[:, 1:-1] + g[:, 2:]
    dx = vconv(hd, [1, 4, 6, 4, 1])
    dy = vconv(hs, [-1, -2, 0, 2, 1])
    s = np.zeros_like(g)
    s[1:-1, :] = hg[:-2, :] + 2 * hg[1:-1, :] + hg[2:, :]
    return dx, dy, s


def compand(d, knee, fine, coarse):
    a = np.abs(d)
    lo = np.minimum(a, knee)
    q = ((lo * fine) >> 12) + (((a - lo) * coarse) >> 12)
    return np.minimum(q, 31) * np.sign(d)


def encode(dx, dy, s, p):
    knee, fine, coarse = p[0], p[1], p[2]
    level = np.clip(((s - p[6]) * p[7]) >> 12, 0, 15)
    lo = (4 * compand(dx, knee, fine, coarse) + (level >> 2)) & 0xFF
    hi = (4 * compand(dy, knee, fine, coarse) + (level & 3)) & 0xFF
    return (lo | (hi << 8)).astype(np.uint16)


def reference_rects(raw, h):
    """The expected processed output of a slot (all rectangles, in order)."""
    cache = {}
    out = []
    for (x, y, w, hh, b) in h["rects"]:
        if b not in cache:
            g = layer_image(raw, b)
            cache[b] = encode(*filters(g), h["params"])
        u, v = x // b, y // b
        out.append(cache[b][v:v + hh, u:u + w].ravel())
    return np.concatenate(out) if out else np.zeros(0, np.uint16)


def decode(p):
    lo = (p & 0xFF).astype(np.uint8).view(np.int8) >> 2
    hi = ((p >> 8) & 0xFF).astype(np.uint8).view(np.int8) >> 2
    gray = ((p & 3) << 2) | ((p >> 8) & 3)
    return lo.astype(np.int32), hi.astype(np.int32), gray.astype(np.int32)


def mosaic(h, proc, which):
    """Window-sized image of a decoded channel (dx, dy or gray), and the mask of the rectangles."""
    img = np.zeros((h["height"], h["width"]), np.int32)
    inside = np.zeros(img.shape, bool)
    ch = decode(proc)[which]
    off = 0
    for (x, y, w, hh, b) in h["rects"]:
        a = ch[off:off + w * hh].reshape(hh, w)
        img[y:y + b * hh, x:x + b * w] = np.kron(a, np.ones((b, b), np.int32))
        inside[y:y + b * hh, x:x + b * w] = True
        off += w * hh
    return img, inside


def save_png(path, a, lo, hi):
    from PIL import Image
    v = np.clip((a.astype(np.float32) - lo) * 255.0 / (hi - lo), 0, 255).astype(np.uint8)
    Image.fromarray(v).save(path)


def save_mosaic_png(path, img_inside, lo, hi):
    """Like save_png, with the area outside the rectangles in dark blue."""
    from PIL import Image
    img, inside = img_inside
    v = np.clip((img.astype(np.float32) - lo) * 255.0 / (hi - lo), 0, 255).astype(np.uint8)
    rgb = np.stack([v, v, v], -1)
    rgb[~inside] = (0, 0, 64)
    Image.fromarray(rgb).save(path)


# ---------------------------------------------------------------------------------------------
# Analysis
# ---------------------------------------------------------------------------------------------

def noise_report(frames, h, say):
    """Temporal noise of a stack of raw frames of a static scene."""
    f = np.stack(frames).astype(np.float64)  # n, H, W
    n = f.shape[0]
    say(f"- {n} raw frames, {h['width']}x{h['height']} (binned), exposure {h['exposure_lines']} lines, "
        f"gain 0x{h['sensor_gain']:02x}; frame {h['frame']} on")
    means = f.mean(axis=(1, 2))
    say(f"- frame means: {means.mean():.2f} DN, spread (std over frames) {means.std(ddof=1):.3f} DN, "
        f"range {means.min():.2f}..{means.max():.2f}")
    mean = f.mean(0)
    var = f.var(0, ddof=1)
    sat = (f.max(0) >= 255) | (f.min(0) <= 0)
    say(f"- pixels clipped (0 or 255 in some frame): {sat.mean() * 100:.2f}%")
    ok = ~sat
    say(f"- temporal sigma, all unclipped pixels: {np.sqrt(var[ok].mean()):.3f} DN (mean level {mean[ok].mean():.1f})")
    # Global (frame-wide) fluctuation removed: each frame minus its offset from the average.
    fc = f - (means - means.mean())[:, None, None]
    varc = fc.var(0, ddof=1)
    say(f"- temporal sigma with each frame's global offset removed: {np.sqrt(varc[ok].mean()):.3f} DN")
    # Row and column noise: per frame, the mean residual of each row / column.
    res = fc - fc.mean(0)
    row = res.mean(2)  # n, H
    col = res.mean(1)  # n, W
    sig = np.sqrt(varc[ok].mean())
    say(f"- row noise: std of row means of the residual {row.std(ddof=1):.3f} DN "
        f"(white noise alone: {sig / np.sqrt(h['width']):.3f}); column noise {col.std(ddof=1):.3f} DN "
        f"(white alone: {sig / np.sqrt(h['height']):.3f})")
    # Photon transfer: variance vs mean over the pixels of the scene, binned by mean level.
    # Flat pixels only: on edges of the scene, sub-pixel motion (vibration, the screen) adds
    # variance that is not sensor noise.
    gy, gx = np.gradient(mean)
    flat = ok & (np.hypot(gx, gy) < 1.5)
    say(f"- temporal sigma of the flat pixels (mean gradient < 1.5 DN/px, {flat.mean() * 100:.0f}% of the window): "
        f"{np.sqrt(varc[flat].mean()):.3f} DN; on edges (>= 6 DN/px): "
        f"{np.sqrt(varc[ok & (np.hypot(gx, gy) >= 6)].mean()):.3f} DN at a mean of {mean[ok & (np.hypot(gx, gy) >= 6)].mean():.0f}")
    say("- photon transfer (flat pixels: per-pixel temporal variance vs mean, global offsets removed):")
    say("")
    say("  | mean DN | pixels | variance DN² | sigma DN |")
    say("  |---|---|---|---|")
    edges = np.arange(0, 256, 8)
    pts = []
    for a, b in zip(edges[:-1], edges[1:]):
        sel = flat & (mean >= a) & (mean < b)
        k = int(sel.sum())
        if k < 200:
            continue
        v = float(varc[sel].mean())
        pts.append(((a + b) / 2, float(mean[sel].mean()), v, k))
        say(f"  | {a}-{b} | {k} | {v:.2f} | {np.sqrt(v):.2f} |")
    say("")
    # Fit the linear part only: up to the first bin where the variance stops growing.
    lin = []
    for p in pts:
        if lin and p[2] < lin[-1][2]:
            break
        lin.append(p)
    lin = [p for p in lin if p[1] < 150]
    if len(lin) >= 3:
        m = np.array([p[1] for p in lin])
        v = np.array([p[2] for p in lin])
        w = np.sqrt([p[3] for p in lin])
        slope, icpt = np.polyfit(m, v, 1, w=w)
        say(f"- linear fit over means {lin[0][1]:.0f}..{lin[-1][1]:.0f} DN: variance = {icpt:.2f} + {slope:.4f} x mean, "
            f"i.e. {slope:.3f} DN per electron ({1 / slope:.1f} e- per DN) if the shot noise dominates; "
            f"the variance would vanish at {-icpt / slope:.1f} DN (black level, less the read noise).")
        if len(lin) < len(pts):
            say(f"- above ~{lin[-1][1]:.0f} DN the variance stops growing: compression near the top of the "
                f"range, or the scene")
    return mean, varc, fc, flat


def erode(mask, r):
    out = mask.copy()
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            out &= np.roll(np.roll(mask, dy, 0), dx, 1)
    return out


def derivative_noise(fc, flat, h, say):
    """Temporal noise of the encoder's filters (before companding), bin 1 and bin 2, where the
    filters see flat pixels only."""
    p = h["params"]
    for b in (1, 2):
        m = flat if b == 1 else flat[0::2, 0::2] & flat[1::2, 0::2] & flat[0::2, 1::2] & flat[1::2, 1::2]
        m = erode(m, 2)[2:-2, 2:-2]
        d = [filters(layer_image(fr.round().astype(np.int32).clip(0, 255), b)) for fr in fc]
        dx = np.stack([x[0] for x in d]).astype(np.float64)[:, 2:-2, 2:-2]
        dy = np.stack([x[1] for x in d]).astype(np.float64)[:, 2:-2, 2:-2]
        sx, sy = np.sqrt(dx.var(0, ddof=1)[m].mean()), np.sqrt(dy.var(0, ddof=1)[m].mean())
        q = compand(np.array([int(sx), int(2 * sx), int(3 * sx)]), p[0], p[1], p[2])
        say(f"- bin {b}: temporal sigma of dx {sx:.1f}, dy {sy:.1f} (filter units); 1/2/3 sigma "
            f"compand to q = {list(q)} (knee {p[0]}, fine {p[1]}, coarse {p[2]})")


# ---------------------------------------------------------------------------------------------
# Cell frames (proc_format 1: src/cell_frame.rs CellOut), checked against tools/cellref.py
# ---------------------------------------------------------------------------------------------

def decode_cells(proc):
    """CellOut bytes -> dict (see src/cell_frame.rs for the layout)."""
    b = np.asarray(proc).tobytes()
    magic, bw, bh, tx, ty, edgels, prefilter, centroid, frame, t_last, busy_us = struct.unpack_from("<11I", b)
    assert magic == 0x314C4543, "not a cell frame"
    es = ((bw - 1) + 3) // 4 * 4
    cs = (bw + 15) // 16 * 16 + 16
    mt = 16 * 16  # MAX_TX * MAX_TY
    o = 48
    th = [np.frombuffer(b, np.uint8, mt, o + k * mt)[:tx * ty].reshape(ty, tx).astype(np.int32) for k in range(3)]
    o += 3 * mt
    count = np.frombuffer(b, np.uint8, cs * bh, o).reshape(bh, cs)[:, :bw]
    o += cs * bh
    notblack = np.frombuffer(b, "<u2", bw * bh, o).reshape(bh, bw)
    o += 2 * bw * bh
    emap = np.frombuffer(b, np.uint8, es * (bh - 1), o).reshape(bh - 1, es)[:, :bw - 1]
    return dict(bw=bw, bh=bh, tx=tx, ty=ty, edgels=edgels, prefilter=prefilter, centroid=centroid, frame=frame,
                busy_us=busy_us, tb=th[0], tn=th[1] + 1, tw=th[2] + 1,
                count=count, notblack=notblack, edgel_map=emap)


def check_cells(frames, tag, say):
    """Board cell frames vs cellref on the saved raw frames, with the thresholds the board used."""
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import cellref
    import cells as cells_proto
    from PIL import Image
    t = cellref.Tables()
    bad_total = 0
    for h, raw, proc in frames:
        c = decode_cells(proc)
        c["full_black"], c["no_black"] = int((c["count"] == 16).sum()), int((c["count"] == 0).sum())
        th = (c["tb"], c["tn"], c["tw"])
        out, rej, _, stats = cellref.detect(raw, t, th)
        tb, tn, _ = (cellref.expand_tiles(x, raw.shape) for x in th)
        pix = raw.astype(np.int32)
        nb = cellref.block_bits(pix >= tn)
        cnt = cellref.popcount32(cellref.block_bits(pix < tb))
        bad = {"edgels": int((out != c["edgel_map"]).sum()), "notblack": int((nb != c["notblack"]).sum()),
               "count": int((cnt != c["count"]).sum())}
        same_counts = (stats["edgels"], stats["prefilter"], stats["centroid"]) == (c["edgels"], c["prefilter"], c["centroid"])
        bad_total += sum(bad.values()) + (not same_counts)
        kinds = np.bincount(c["edgel_map"].ravel() >> 6, minlength=4)
        say(f"- frame {c['frame']}: board {c['edgels']} edgels (not-black {kinds[1]}, white-line {kinds[2]}, "
            f"white-half {kinds[3]}), {c['prefilter']} candidates, cell pass {c['busy_us']} us; blocks all black "
            f"{c['full_black']}, none black {c['no_black']} of {c['bw'] * c['bh']}; vs cellref on the raw frame "
            f"with the board's thresholds: differing cells {bad['edgels']}, non-black blocks {bad['notblack']}, "
            f"block counts {bad['count']}, stats {'same' if same_counts else 'DIFFERENT'}")
        name = f"{tag}_{h['index']:04}"
        cells_proto.overlay(raw, c["edgel_map"]).save(name + "_cells.png")
        # The non-black bitmap (1 bit per pixel) and the per-block black counts, as images.
        bits = ((c["notblack"][:, :, None] >> np.arange(16)) & 1).astype(np.uint8)  # bit c*4 + r
        px = bits.reshape(c["bh"], c["bw"], 4, 4).transpose(0, 3, 1, 2).reshape(c["bh"] * 4, c["bw"] * 4)
        Image.fromarray(px * 255).save(name + "_notblack.png")
        Image.fromarray((c["count"] * 16).clip(0, 255).astype(np.uint8)).resize(
            (c["bw"] * 4, c["bh"] * 4), Image.NEAREST).save(name + "_blackcount.png")
    return bad_total


def analyze(out_dir):
    caps = load(out_dir)
    lines = []

    def say(s=""):
        print(s)
        lines.append(s)

    say(f"# Slot dump analysis ({out_dir})")
    total_mismatch = 0
    for cap, frames in sorted(caps.items()):
        frames.sort(key=lambda t: t[0]["index"])
        h0 = frames[0][0]
        kinds = {KIND_RAW: "raw", KIND_PROCESSED: "processed", 3: "raw + processed"}
        say("")
        say(f"## Capture {cap}: {len(frames)} frames, {kinds.get(h0['kind'], h0['kind'])}")
        say("")
        consecutive = sum(1 for a, b in zip(frames, frames[1:]) if b[0]["frame"] == a[0]["frame"] + 1)
        flags_ok = all(bool(b[0]["flags"] & FLAG_FOLLOWS) == (b[0]["frame"] == a[0]["frame"] + 1)
                       for a, b in zip(frames, frames[1:]))
        periods = [b[0]["t_first_us"] - a[0]["t_first_us"] for a, b in zip(frames, frames[1:])]
        say(f"- frames {h0['frame']}..{frames[-1][0]['frame']}, {consecutive} consecutive pairs, follows flags "
            f"{'consistent' if flags_ok else 'WRONG'}, frame periods {min(periods, default=0)}..{max(periods, default=0)} us")
        say(f"- window {h0['width']}x{h0['height']} shift ({h0['x_shift']}, {h0['y_shift']}), HTS {h0['hts']} "
            f"VTS {h0['vts']}, exposure {h0['exposure_lines']} lines, gain 0x{h0['sensor_gain']:02x}, "
            f"{h0['n_rects']} rects, params {h0['params'][:10]}")
        h, raw, proc = frames[0]
        tag = os.path.join(out_dir, f"c{cap:03}")
        if h["raw_bytes"]:
            save_png(tag + "_raw.png", raw, 0, 255)
        if h["proc_bytes"] and h.get("proc_format") == 1:
            if h["raw_bytes"]:
                total_mismatch += check_cells(frames, tag, say)
            else:
                say("- cell frames without raw: not checked")
        elif h["proc_bytes"]:
            save_mosaic_png(tag + "_gray.png", mosaic(h, proc, 2), 0, 15)
            save_mosaic_png(tag + "_dx.png", mosaic(h, proc, 0), -16, 16)
            save_mosaic_png(tag + "_dy.png", mosaic(h, proc, 1), -16, 16)
            dx, dy, gray = decode(proc)
            say(f"- processed: {len(proc)} px; |q(dx)| + |q(dy)| >= 8 at {((abs(dx) + abs(dy)) >= 8).mean() * 100:.1f}% "
                f"of them; gray histogram {np.bincount(gray, minlength=16).tolist()}")
        if (h["kind"] & 3) == 3 and h.get("proc_format", 0) == 0:
            for hh, rr, pp in frames:
                exp = reference_rects(rr, hh)
                bad = int((exp != pp).sum())
                total_mismatch += bad
                say(f"- frame {hh['frame']}: {len(pp)} processed pixels vs the host reference on its raw frame: "
                    f"{bad} differ")
                if bad:
                    i = np.nonzero(exp != pp)[0][:4]
                    say(f"  first: at {i.tolist()}: got {pp[i].tolist()}, expected {exp[i].tolist()}")
        if h["kind"] == KIND_RAW and len(frames) >= 4:
            say("")
            say("### Noise")
            say("")
            mean, varc, fc, flat = noise_report([f[1] for f in frames], h, say)
            save_png(tag + "_mean.png", mean, 0, 255)
            save_png(tag + "_sigma.png", np.sqrt(varc), 0, 8)
            say("")
            say("Encoder derivatives (the edge threshold should sit above the noise):")
            say("")
            derivative_noise(fc, flat, h, say)
    say("")
    say(f"Reference check: {total_mismatch} mismatching pixels in total.")
    open(os.path.join(out_dir, "report.md"), "w").write("\n".join(lines) + "\n")
    return total_mismatch


# ---------------------------------------------------------------------------------------------
# Edges (the board's src/edges.rs, built for the host by tools/edges-host)
# ---------------------------------------------------------------------------------------------

HOST_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "edges-host")


def export(h, proc, path):
    """The input of tools/edges-host: magic, window, kernel params, rects, processed pixels."""
    b = bytearray(b"EDG1")
    b += struct.pack("<HH", h["width"], h["height"])
    b += struct.pack("<16h", *h["params"])
    b += struct.pack("<H", len(h["rects"]))
    for (x, y, w, hh, bn) in h["rects"]:
        b += struct.pack("<5H", x, y, w, hh, bn)
    b += np.asarray(proc, "<u2").tobytes()
    open(path, "wb").write(b)


def run_edges_host(paths, extra):
    import subprocess
    subprocess.run(["cargo", "build", "--release", "-q"], cwd=HOST_DIR, check=True)
    exe = os.path.join(HOST_DIR, "target/x86_64-unknown-linux-gnu/release/edges-host")
    r = subprocess.run([exe, *extra, *paths], check=True, capture_output=True, text=True)
    sys.stderr.write(r.stderr)
    return r.stdout


def parse_edges(text):
    """file -> {"rects": [...], "edges": [...]} from the host tool's output."""
    res, cur = {}, None
    for line in text.splitlines():
        f = line.split()
        if not f:
            continue
        if f[0] == "F":
            cur = res.setdefault(f[1], {"rects": [], "edges": []})
        elif f[0] == "R":
            cur["rects"].append(dict(zip("i x y w h bin edgels chains dropped fitted kept found".split(), map(int, f[1:]))))
        elif f[0] == "E":
            v = list(map(int, f[1:]))
            cur["edges"].append(dict(zip("rect x0 y0 x1 y1 nx ny edgels dark bright contrast rms flags".split(), v)))
    return res


FLAG_NAMES = [(1, "T"), (2, "B"), (4, "L"), (8, "R"), (16, "dark"), (32, "span")]


def draw_edges(h, proc, edges, path, scale=2):
    from PIL import Image, ImageDraw
    img, inside = mosaic(h, proc, 2)
    v = np.clip(img.astype(np.float32) * 255.0 / 15, 0, 255).astype(np.uint8)
    rgb = np.stack([v, v, v], -1)
    rgb[~inside] = (0, 0, 64)
    im = Image.fromarray(rgb).resize((rgb.shape[1] * scale, rgb.shape[0] * scale), Image.NEAREST)
    d = ImageDraw.Draw(im)
    for e in edges:
        p0 = ((e["x0"] / 16 + 0.5) * scale, (e["y0"] / 16 + 0.5) * scale)
        p1 = ((e["x1"] / 16 + 0.5) * scale, (e["y1"] / 16 + 0.5) * scale)
        col = (255, 60, 60) if e["flags"] & 16 else (60, 255, 60)
        if e["flags"] & 32:
            col = (255, 200, 0) if e["flags"] & 16 else (0, 200, 255)
        d.line([p0, p1], fill=col, width=2)
        mx, my = (p0[0] + p1[0]) / 2, (p0[1] + p1[1]) / 2
        d.line([(mx, my), (mx + e["nx"] / 16384 * 4 * scale, my + e["ny"] / 16384 * 4 * scale)], fill=(255, 0, 255), width=1)
    im.save(path)


def edges_cmd(out_dir, extra):
    caps = load(out_dir)
    ed = os.path.join(out_dir, "edges")
    os.makedirs(ed, exist_ok=True)
    jobs = []
    for cap, frames in sorted(caps.items()):
        for h, raw, proc in sorted(frames, key=lambda t: t[0]["index"]):
            if not h["proc_bytes"]:
                continue
            path = os.path.join(ed, f"c{cap:03}_{h['index']:04}.bin")
            export(h, proc, path)
            jobs.append((path, h, proc))
    if not jobs:
        print("no processed slots")
        return
    text = run_edges_host([j[0] for j in jobs], extra)
    open(os.path.join(ed, "edges.txt"), "w").write(text)
    res = parse_edges(text)
    for path, h, proc in jobs:
        r = res[path]
        draw_edges(h, proc, r["edges"], path[:-4] + ".png")
        n_e = sum(x["edgels"] for x in r["rects"])
        print(f"{os.path.basename(path)[:-4]}: {len(r['rects'])} rects, {n_e} edgels "
              f"({n_e / max(1, len(proc)) * 100:.1f}% of {len(proc)} px), "
              f"{sum(x['chains'] for x in r['rects'])} chains, {sum(x['dropped'] for x in r['rects'])} dropped, "
              f"{sum(x['fitted'] for x in r['rects'])} fitted, {sum(x['kept'] for x in r['rects'])} kept, "
              f"{len(r['edges'])} reported")
        be = h.get("board_edges")
        if be is not None and h.get("edges_bytes"):
            host = [{k: e[k] for k in EDGE_FIELDS} for e in r["edges"]]
            same = sum(1 for a, b in zip(host, be) if a == b)
            print(f"  board: {len(be)} segments, {same} identical to the host's ({len(host)})"
                  + ("" if same == len(be) == len(host) else " MISMATCH"))
            for a, b in zip(host, be):
                if a != b:
                    print(f"  first difference: host {a}\n                    board {b}")
                    break


if __name__ == "__main__":
    if len(sys.argv) == 4 and sys.argv[1] == "extract":
        extract(sys.argv[2], sys.argv[3])
    elif len(sys.argv) >= 3 and sys.argv[1] == "edges":
        edges_cmd(sys.argv[2], sys.argv[3:])
    elif len(sys.argv) == 3 and sys.argv[1] == "analyze":
        sys.exit(1 if analyze(sys.argv[2]) else 0)
    else:
        print(__doc__)
        sys.exit(2)
