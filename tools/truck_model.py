#!/usr/bin/env python3
"""
The truck's and trailer's scanned points, cut out and set in their frames (the reference tools/truck_mesh.py
builds the cockpit's model on), from a
Scaniverse scan exported as a coloured point cloud (.ply: x y z float, red green blue uchar).

    python3 -I tools/truck_model.py "Scaniverse 2026-12-08 042343.ply" tools/truck-points.bin

What it does, all from the scan itself:
  1. The floor: the plane most points lie on (RANSAC); "up" is away from where the points are.
  2. The truck and trailer: the biggest group of points standing on the floor, cleaned of loose
     points (too few neighbours) and of anything not joined to it.
  3. Which end is which: the trailer's mast is the only thing taller than 13.5 cm.
  4. The truck's frame (truck-shape.js: x forward, y left, z up, origin on the floor under the
     wheelbase midpoint): its axis from the body's spread, its axles where the points near the
     floor bunch along that axis (the tyres), its centre midway between them.
  5. The trailer's frame (trailer.js: origin at the hitch pin, x toward the truck): the hitch where
     vehicle-spec.js puts it on the truck, the heading from where the mast stands
     (TRAILER.poleAt: 115 mm back, 35 mm to the right).
  6. The wheels are cut out (the cockpit draws its own, which steer and roll); the trailer's wheel
     position as measured in the scan goes into the file for that.

Output: "TPC1", u32 json length, json ({parts: [{name, count}], trailerWheel: {...}, ...}), then for
each part count x (i16 x, y, z in 0.1 mm) and count x (u8 r, g, b, pad).
"""

import json
import struct
import sys
from collections import deque

import numpy as np

# vehicle-spec.js / trailer.js, metres
WHEELBASE = 0.099
TYRE_R = 0.0175
TYRE_W = 0.013
TRACK = 0.072 - TYRE_W
HITCH_X = -0.029 - 0.062           # TRAILER.hitchX = d500Centre x - 0.062
POLE_BACK, POLE_SIDE = 0.115, -0.035
MAST_MIN_H = 0.135                 # only the trailer's mast reaches this high
TRAILER_WHEEL_R = 0.020


def read_ply(path):
    b = open(path, "rb").read()
    end = b.find(b"end_header\n")
    head = b[:end].decode("latin1").split("\n")
    if "format binary_little_endian 1.0" not in head:
        raise SystemExit("expected a binary little-endian PLY")
    props = [l.split()[-1] for l in head if l.startswith("property")]
    if props[:6] != ["x", "y", "z", "red", "green", "blue"] or len(props) != 6:
        raise SystemExit(f"expected a coloured point cloud (x y z red green blue), got {props}")
    dt = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("r", "u1"), ("g", "u1"), ("b", "u1")])
    a = np.frombuffer(b, dt, offset=end + 11)
    return np.stack([a["x"], a["y"], a["z"]], 1).astype(np.float64), np.stack([a["r"], a["g"], a["b"]], 1)


def floor_plane(P, tol=0.004, tries=500):
    rng = np.random.default_rng(7)
    best = None
    for _ in range(tries):
        s = P[rng.choice(len(P), 3, replace=False)]
        n = np.cross(s[1] - s[0], s[2] - s[0])
        ln = np.linalg.norm(n)
        if ln < 1e-9:
            continue
        n /= ln
        k = int((np.abs((P - s[0]) @ n) < tol).sum())
        if best is None or k > best[0]:
            best = (k, n, s[0])
    _, n, p0 = best
    # refine on the inliers
    inl = P[np.abs((P - p0) @ n) < tol]
    c = inl.mean(0)
    n = np.linalg.svd(inl - c, full_matrices=False)[2][-1]
    h = (P - c) @ n
    if (h > 0.02).sum() < (h < -0.02).sum():
        n = -n
    return n, c


def grid_keys(g):
    return (g[:, 0] * 8192 + g[:, 1]) * 8192 + g[:, 2]


def neighbour_count(X, cell):
    g = np.floor(X / cell).astype(np.int64)
    g -= g.min(0) - 1
    u, c = np.unique(grid_keys(g), return_counts=True)
    tot = np.zeros(len(X), int)
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            for dz in (-1, 0, 1):
                kk = grid_keys(g + [dx, dy, dz])
                i = np.clip(np.searchsorted(u, kk), 0, len(u) - 1)
                tot += np.where(u[i] == kk, c[i], 0)
    return tot


def components(X, cell):
    """Labels of groups of points joined through neighbouring grid cells."""
    g = np.floor(X / cell).astype(np.int64)
    if g.shape[1] == 2:
        g = np.c_[g, np.zeros(len(g), np.int64)]
    cells = {}
    for i, t in enumerate(map(tuple, g)):
        cells.setdefault(t, []).append(i)
    comp, n = {}, 0
    for c0 in cells:
        if c0 in comp:
            continue
        comp[c0] = n
        dq = deque([c0])
        while dq:
            x, y, z = dq.popleft()
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for dz in (-1, 0, 1):
                        nb = (x + dx, y + dy, z + dz)
                        if nb in cells and nb not in comp:
                            comp[nb] = n
                            dq.append(nb)
        n += 1
    lab = np.empty(len(X), int)
    for c0, ids in cells.items():
        lab[ids] = comp[c0]
    return lab


def largest(lab):
    return lab == np.argmax(np.bincount(lab))


def axis_of(xy):
    m = xy.mean(0)
    w, v = np.linalg.eigh(np.cov((xy - m).T))
    return m, v[:, 1]


def to_frame(xy, origin, fwd):
    left = np.array([-fwd[1], fwd[0]])
    d = xy - origin
    return np.c_[d @ fwd, d @ left]


def main(src, dst):
    P, C = read_ply(src)
    n, c = floor_plane(P)
    u = np.cross(n, [1.0, 0, 0])
    if np.linalg.norm(u) < 0.1:
        u = np.cross(n, [0, 1.0, 0])
    u /= np.linalg.norm(u)
    v = np.cross(n, u)                      # (u, v, n) right-handed, n up
    d = P - c
    X = np.c_[d @ u, d @ v, d @ n]
    keep = (X[:, 2] > 0.003) & (X[:, 2] < 0.3)
    X, C = X[keep], C[keep]

    # the biggest thing standing on the floor (1 cm cells, seen from above)
    X, C = X[(m := largest(components(X[:, :2], 0.01)))], C[m]
    # loose points out, then only what is joined to the main body
    X, C = X[(m := neighbour_count(X, 0.004) >= 12)], C[m]
    X, C = X[(m := largest(components(X, 0.006)))], C[m]

    mast = X[X[:, 2] > MAST_MIN_H]
    if len(mast) < 20:
        raise SystemExit("no trailer mast found (nothing over 13.5 cm)")
    mast_xy = np.median(mast[:, :2], 0)
    pm, pax = axis_of(X[:, :2])
    if (mast_xy - pm) @ pax > 0:
        pax = -pax                           # pair axis: trailer -> truck
    a = (X[:, :2] - pm) @ pax
    nose = a.max()

    # the truck: its axis from the body (above the tyres), front toward the nose
    body = X[(a > nose - 0.16) & (X[:, 2] > 0.03)]
    tm, tax = axis_of(body[:, :2])
    if tax @ pax < 0:
        tax = -tax
    T = to_frame(X[:, :2], tm, tax)
    truckish = T[:, 0] > (T[:, 0].max() - 0.18)
    low = truckish & (X[:, 2] < 0.03) & (np.abs(T[:, 1]) > 0.02)
    hist, edges = np.histogram(T[low, 0], bins=np.arange(T[low, 0].min(), T[low, 0].max() + 0.0025, 0.0025))
    # the two axles: the pair of tyre bunches one wheelbase apart that hold the most points
    centres = (edges[:-1] + edges[1:]) / 2
    best = None
    for i, x0 in enumerate(centres):
        near = lambda x: hist[np.abs(centres - x) <= 0.015].sum()
        score = near(x0) + near(x0 + WHEELBASE)
        if best is None or score > best[0]:
            best = (score, x0)
    mid = best[1] + WHEELBASE / 2
    lat = np.median(T[low & (T[:, 1] > 0), 1]) - np.median(-T[low & (T[:, 1] < 0), 1])
    origin = tm + tax * mid + np.array([-tax[1], tax[0]]) * (lat / 2)
    B = np.c_[to_frame(X[:, :2], origin, tax), X[:, 2]]

    # the trailer's heading from its mast around the hitch
    mxy = np.median(B[B[:, 2] > MAST_MIN_H, :2], 0)
    vec = mxy - [HITCH_X, 0]
    heading = np.arctan2(vec[1], vec[0]) - np.arctan2(POLE_SIDE, -POLE_BACK)   # trailer +x in truck frame
    ch, sh = np.cos(heading), np.sin(heading)
    rel = B[:, :2] - [HITCH_X, 0]
    L = np.c_[rel[:, 0] * ch + rel[:, 1] * sh, -rel[:, 0] * sh + rel[:, 1] * ch, B[:, 2]]

    is_truck = B[:, 0] > HITCH_X + 0.001
    truck, tcol = B[is_truck], C[is_truck]
    trl, lcol = L[~is_truck], C[~is_truck]
    ok = (np.abs(trl[:, 1]) < 0.075) & (trl[:, 0] > -0.24)          # floor speckle beside it out
    trl, lcol = trl[ok], lcol[ok]

    # trailer wheels: a circle through the tyres' sides (seen side-on), both sides together
    tl = trl[(trl[:, 2] < 0.04) & (np.abs(trl[:, 1]) > 0.036) & (trl[:, 0] < -0.06) & (trl[:, 0] > -0.15)]
    if len(tl) > 200:
        A = np.c_[tl[:, 0], tl[:, 2], np.ones(len(tl))]
        sol = np.linalg.lstsq(A, tl[:, 0] ** 2 + tl[:, 2] ** 2, rcond=None)[0]
        wx = float(sol[0] / 2)
        wy_in, wy_out = np.percentile(np.abs(tl[:, 1]), [5, 90])
    else:
        wx, wy_in, wy_out = -0.106, 0.040, 0.057
    wheel_t = {"x": round(wx, 4), "y": round(float(wy_in + wy_out) / 2, 4), "r": TRAILER_WHEEL_R,
               "w": round(float(wy_out - wy_in), 4)}

    def cut_wheels(pts, col, wheels, r, half):
        k = np.ones(len(pts), bool)
        for (x, y, rr, hw) in wheels:
            k &= ~((np.hypot(pts[:, 0] - x, pts[:, 2] - rr) < r) & (np.abs(pts[:, 1] - y) < half))
        return pts[k], col[k]

    tw = [(sx * WHEELBASE / 2, sy * TRACK / 2, TYRE_R, TYRE_W / 2) for sx in (1, -1) for sy in (1, -1)]
    truck, tcol = cut_wheels(truck, tcol, tw, TYRE_R + 0.003, TYRE_W / 2 + 0.004)
    lw = [(wheel_t["x"], sy * wheel_t["y"], TRAILER_WHEEL_R, wheel_t["w"] / 2) for sy in (1, -1)]
    trl, lcol = cut_wheels(trl, lcol, lw, TRAILER_WHEEL_R + 0.003, wheel_t["w"] / 2 + 0.004)

    meta = {
        "source": src.rsplit("/", 1)[-1],
        "units": "0.1 mm",
        "parts": [{"name": "truck", "count": len(truck)}, {"name": "trailer", "count": len(trl)}],
        "trailerWheel": wheel_t,
        "trailerAngleInScanDeg": round(float(np.degrees(np.arctan2(sh, ch))), 1),
        "pointRadiusM": 0.0016,
    }
    js = json.dumps(meta).encode()
    js += b" " * (-len(js) % 4)
    out = [b"TPC1", struct.pack("<I", len(js)), js]
    for pts, col in ((truck, tcol), (trl, lcol)):
        q = np.clip(np.round(pts * 1e4), -32767, 32767).astype("<i2")
        out.append(q.tobytes() + b"\0" * (-q.nbytes % 4))
        out.append(np.c_[col, np.zeros(len(col), np.uint8)].astype(np.uint8).tobytes())
    open(dst, "wb").write(b"".join(out))
    print(json.dumps(meta, indent=1))
    print(f"truck axle spacing used {WHEELBASE} m; lateral offset {lat / 2 * 1000:.1f} mm; wrote {dst} ({sum(map(len, out))} bytes)")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        raise SystemExit(__doc__)
    main(sys.argv[1], sys.argv[2])
