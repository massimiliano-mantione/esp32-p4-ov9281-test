#!/usr/bin/env python3
"""Synthetic fisheye frames of a minisumo dohyo, with the lens and robot model of cellrays.py (copied from ../radial-processing).

The camera sits HEIGHT mm above the floor at the robot's centre, looking straight down through
an equidistant fisheye (PX_PER_DEG). World: the dohyo is a black disc of DOHYO_R mm (centre at
the origin) whose outer BORDER mm are a white line; around it a gray desk. An opponent is a box
(OPP_HALF half size, OPP_H high, gray sides, lighter top). Our own robot's body hides the floor
inside its shadow (the LUT skips it anyway). 3x3 supersampling, then Gaussian noise
(NOISE DN), rounded to 8 bits. Gray levels are taken from the real arena dumps.

Scenes (robot pose x, y mm, heading deg (0 = world +y, clockwise); opponent pose or none):
  python3 tools/fisheye_sim.py [--out testdata/synth]
writes <scene>_f00.png / _f08.png (two noise draws) and <scene>.json (the truth).
"""

import argparse
import json
import math
import os
import sys

import numpy as np
from PIL import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cellrays import W, H, PX_PER_DEG, HEIGHT  # noqa: E402

DOHYO_R = 385.0
BORDER = 25.0
OPP_HALF, OPP_H = 50.0, 50.0
G_FLOOR, G_BORDER, G_DESK, G_WALL = 20.0, 95.0, 55.0, 70.0
G_OPP_SIDE, G_OPP_TOP, G_SELF = 45.0, 75.0, 30.0
NOISE = 2.2

SCENES = {
    # name: (robot x, y, heading), opponent (x, y, yaw) or None
    "centre_opp": ((0.0, 0.0, 0.0), (120.0, 220.0, 20.0)),
    "edge_out": ((150.0, 220.0, 30.0), None),
    "edge_opp_contact": ((-120.0, -200.0, -60.0), (-260.0, -120.0, -50.0)),
    "far_opp": ((-80.0, 60.0, 135.0), (180.0, -220.0, 10.0)),
}


def rays(ss=3):
    """Unit ray directions in the robot frame (x right, y forwards, z up) per subpixel."""
    o = (np.arange(ss) + 0.5) / ss - 0.5
    ys, xs = np.mgrid[0:H, 0:W].astype(float)
    xs = xs[..., None, None] + o[None, None, None, :]
    ys = ys[..., None, None] + o[None, None, :, None]
    cx, cy = (W - 1) / 2, (H - 1) / 2
    dx, dy = xs - cx, ys - cy
    r = np.maximum(np.hypot(dx, dy), 1e-9)
    th = r / (PX_PER_DEG * 180 / math.pi)
    s = np.sin(th)
    return s * dx / r, s * -dy / r, -np.cos(th)


def render(robot, opp, rng, ss=3):
    vx, vy, vz = rays(ss)
    rx, ry, rh = robot
    psi = math.radians(rh)
    c, s = math.cos(psi), math.sin(psi)
    # robot -> world (heading clockwise from +y): forward (0,1) -> (sin psi, cos psi)
    wx = c * vx + s * vy
    wy = -s * vx + c * vy
    wz = vz
    g = np.full(vx.shape, G_WALL)
    t_floor = np.where(wz < -1e-6, HEIGHT / np.maximum(-wz, 1e-9), np.inf)
    px, py = rx + t_floor * wx, ry + t_floor * wy
    rr = np.hypot(px, py)
    floor = np.isfinite(t_floor)
    g[floor] = np.where(rr[floor] <= DOHYO_R - BORDER, G_FLOOR,
                        np.where(rr[floor] <= DOHYO_R, G_BORDER, G_DESK))
    t_hit = t_floor.copy()
    if opp is not None:
        ox, oy, oyaw = opp
        a = math.radians(oyaw)
        ca, sa = math.cos(a), math.sin(a)
        # world -> box frame
        lx0, ly0 = ca * (rx - ox) - sa * (ry - oy), sa * (rx - ox) + ca * (ry - oy)
        lz0 = HEIGHT
        lvx, lvy, lvz = ca * wx - sa * wy, sa * wx + ca * wy, wz
        tmin = np.zeros(vx.shape)
        tmax = np.full(vx.shape, np.inf)
        face = np.zeros(vx.shape, int)
        for k, (o0, v, lo, hi) in enumerate([(lx0, lvx, -OPP_HALF, OPP_HALF),
                                             (ly0, lvy, -OPP_HALF, OPP_HALF),
                                             (lz0, lvz, 0.0, OPP_H)]):
            with np.errstate(divide="ignore", invalid="ignore"):
                t1, t2 = (lo - o0) / v, (hi - o0) / v
            tn, tf = np.minimum(t1, t2), np.maximum(t1, t2)
            par = np.abs(v) < 1e-12
            inside = (o0 >= lo) & (o0 <= hi)
            tn = np.where(par, np.where(inside, -np.inf, np.inf), tn)
            tf = np.where(par, np.where(inside, np.inf, -np.inf), tf)
            face = np.where(tn > tmin, k, face)
            tmin = np.maximum(tmin, tn)
            tmax = np.minimum(tmax, tf)
        hit = (tmin <= tmax) & (tmin > 0) & (tmin < t_hit)
        shade = np.where(face == 2, G_OPP_TOP, np.where(face == 0, G_OPP_SIDE, G_OPP_SIDE * 0.8))
        g = np.where(hit, shade, g)
        t_hit = np.where(hit, tmin, t_hit)
    # own robot body: the floor point (robot frame) inside the shadow polygon -> body
    from cellrays import sloped_box, ROBOT_HALF, ROBOT_TOP, SLOPE_FROM
    poly = sloped_box(HEIGHT, ROBOT_HALF, ROBOT_TOP, SLOPE_FROM)
    fx, fy = t_floor * vx, t_floor * vy
    inside = np.isfinite(t_floor)
    for j in range(len(poly)):
        x1, y1 = poly[j]
        x2, y2 = poly[(j + 1) % len(poly)]
        with np.errstate(invalid="ignore"):
            inside &= ((x2 - x1) * (fy - y1) - (y2 - y1) * (fx - x1)) >= 0
    g = np.where(inside, G_SELF, g)
    img = g.mean(axis=(2, 3))
    img = img + rng.normal(0, NOISE, img.shape)
    return np.clip(np.round(img), 0, 255).astype(np.uint8)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="testdata/synth")
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    rng = np.random.default_rng(1)
    for name, (robot, opp) in SCENES.items():
        for f in ("f00", "f08"):
            Image.fromarray(render(robot, opp, rng)).save(os.path.join(args.out, f"{name}_{f}.png"))
        with open(os.path.join(args.out, name + ".json"), "w") as fh:
            json.dump({"robot": robot, "opponent": opp, "dohyo_r": DOHYO_R, "border": BORDER,
                       "opp_half": OPP_HALF, "opp_h": OPP_H}, fh)
        print(name, "done")


if __name__ == "__main__":
    sys.exit(main())
