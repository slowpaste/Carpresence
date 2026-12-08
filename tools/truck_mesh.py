#!/usr/bin/env python3
"""
A clean, solid model of the truck and trailer for the cockpit's 3D map (public/js/truck-model.js),
made of simple shapes sized and placed from the scan (tools/truck-points.bin, from
tools/truck_model.py) and the parts' published sizes.

    python3 -I tools/truck_mesh.py tools/truck-points.bin public/models/truck-mesh.tms

Truck (Axial SCX24 Bronco: 162 x 72 x 71 mm, wheelbase 99 mm):
  - the body: a lower body and a narrower cabin with a raked windshield, flat panels with rounded
    edges, outline measured off the scan (bonnet ~58 mm, belt line ~62 mm, roof ~76 mm), painted
    the scan's blue with dark glass, bumpers, grille, headlights and tail lights;
  - the wheel arches: cut as hexagons round the axles, with thick flares on the three upper sides;
  - the Bluefox NX1 on the roof (100 x 49 x 12.5 mm), the LDROBOT D500 on it (46 mm square base,
    round scanning head, 35 mm tall), a dark chassis and axles, the rear ToF holder.
Trailer:
  - a rectangular tray with the Sharge Flow 3 (80 x 50 x 35.8 mm) in it, the orange tube swept
    along the curve the scan shows, the mast and the drawbar fitted to the scan, an axle.
Colours: one a shape, the scan's own (median of its blue, white and orange points) or a fixed
dark / grey. Each vehicle is one field of all its shapes; its surface (surface nets) is
simplified by quadric vertex clustering, with normals from the field. The wheels are not here:
the cockpit draws its own, which steer and roll.

Output (gzip): "TMS1", u32 json length, json {parts: [{name, vertices, indices}], trailerWheel,
...}, then per part: vertices x (i16 x, y, z in 0.1 mm, i16 pad), x (i8 nx, ny, nz, pad),
x (u8 r, g, b, 255), then indices (u32).
"""

import gzip
import json
import struct
import sys

import numpy as np

VOX = 0.0009                      # m, the field's grid
SIMPLIFY_CELL = 0.0018            # m, vertices merged per cell of this size

# --- truck frame: x forward, y left, z up, origin on the floor under the wheelbase midpoint ---
WHEELBASE, TYRE_R = 0.099, 0.0175
LOWER = [(-0.086, 0.036), (0.077, 0.036), (0.083, 0.043), (0.083, 0.054), (0.078, 0.059),
         (0.041, 0.060), (0.041, 0.0625), (-0.086, 0.0625)]                   # side profile (x, z)
LOWER_HW = 0.033
CABIN = [(-0.0855, 0.0615), (0.041, 0.0615), (0.023, 0.0765), (-0.0845, 0.0765)]
CABIN_HW = 0.0295
ARCH = dict(apothem=0.023, band=0.0045, out=0.0035, depth=0.006)   # hexagonal cut and flares
PHONE = dict(c=(-0.007, 0.0, 0.0828), s=(0.100, 0.049, 0.0125), r=0.003)       # Bluefox NX1
D500_BASE = dict(c=(-0.031, 0.0, 0.1020), s=(0.046, 0.0463, 0.021), r=0.004)    # LDROBOT D500
D500_HEAD = dict(c=(-0.031, 0.0), r=0.0195, z0=0.1120, z1=0.1265)
CHASSIS = dict(c=(0.0, 0.0, 0.0245), s=(0.130, 0.032, 0.024), r=0.003)
AXLE_R, AXLE_HW = 0.004, 0.024
REAR_HOLDER = dict(c=(-0.0895, 0.0, 0.040), s=(0.007, 0.026, 0.036), r=0.0015)
# --- trailer frame: origin at the hitch pin, x toward the truck ---
FLOW3 = dict(c=(-0.091, -0.003, 0.0449), s=(0.080, 0.050, 0.0358), r=0.0055)    # Sharge Flow 3
TRAY = dict(x0=-0.141, x1=-0.044, y0=-0.038, y1=0.032, z0=0.016, z1=0.031, wall=0.003, floor=0.027)
TUBE_R = 0.003
TUBE = [(-0.138, 0.000, 0.062), (-0.1455, 0.012, 0.065), (-0.141, 0.027, 0.068), (-0.126, 0.037, 0.070),
        (-0.105, 0.043, 0.070), (-0.085, 0.044, 0.068), (-0.068, 0.038, 0.063), (-0.058, 0.028, 0.056),
        (-0.062, 0.020, 0.052), (-0.078, 0.018, 0.050)]                     # off the scan's orange points
TRAILER_AXLE_R = 0.0025

DARK, TRIM, GREY = (34, 35, 39), (30, 31, 34), (118, 120, 126)


# --- fields -----------------------------------------------------------------------------------
class Grid:
    def __init__(self, lo, hi):
        self.lo = np.array(lo, float)
        self.n = np.ceil((np.array(hi) - self.lo) / VOX).astype(int) + 1
        ax = [self.lo[i] + np.arange(self.n[i]) * VOX for i in range(3)]
        self.X, self.Y, self.Z = np.meshgrid(*[a.astype(np.float32) for a in ax], indexing="ij")


def occ(d):
    """Signed distance (m, negative inside) -> 0..1, 0.5 on the surface, linear across a voxel."""
    return np.clip(0.5 - d / (2 * VOX), 0, 1).astype(np.float32)


def sd_box(g, c, s, r):
    q = [np.abs(a - ci) - (si / 2 - r) for a, ci, si in zip((g.X, g.Y, g.Z), c, s)]
    out = np.sqrt(sum(np.maximum(v, 0) ** 2 for v in q))
    return out + np.minimum(np.maximum(np.maximum(q[0], q[1]), q[2]), 0) - r


def sd_poly2(px, pz, poly):
    """2D signed distance to a polygon (x, z), vectorised over points."""
    v = np.array(poly)
    d = np.full(px.shape, np.inf, np.float32)
    sign = np.ones(px.shape, np.float32)
    for i in range(len(v)):
        a, b = v[i - 1], v[i]
        e = b - a
        wx, wz = px - a[0], pz - a[1]
        t = np.clip((wx * e[0] + wz * e[1]) / (e @ e), 0, 1)
        d = np.minimum(d, (wx - e[0] * t) ** 2 + (wz - e[1] * t) ** 2)
        c1 = pz >= a[1]
        c2 = pz < b[1]
        c3 = e[0] * wz > e[1] * wx
        flip = (c1 & c2 & c3) | (~c1 & ~c2 & ~c3)
        sign[flip] *= -1
    return sign * np.sqrt(d)


def sd_extrusion(g, poly, hw, r):
    """A side profile extruded across the width, every edge rounded by r."""
    w0 = sd_poly2(g.X, g.Z, poly) + r
    w1 = np.abs(g.Y) - hw + r
    return np.minimum(np.maximum(w0, w1), 0) + np.sqrt(np.maximum(w0, 0) ** 2 + np.maximum(w1, 0) ** 2) - r


def sd_cyl_z(g, cx, cy, rad, z0, z1, r=0.0015):
    w0 = np.sqrt((g.X - cx) ** 2 + (g.Y - cy) ** 2) - rad + r
    w1 = np.abs(g.Z - (z0 + z1) / 2) - (z1 - z0) / 2 + r
    return np.minimum(np.maximum(w0, w1), 0) + np.sqrt(np.maximum(w0, 0) ** 2 + np.maximum(w1, 0) ** 2) - r


def sd_cyl_y(g, cx, cz, rad, hw):
    w0 = np.sqrt((g.X - cx) ** 2 + (g.Z - cz) ** 2) - rad
    w1 = np.abs(g.Y) - hw
    return np.minimum(np.maximum(w0, w1), 0) + np.sqrt(np.maximum(w0, 0) ** 2 + np.maximum(w1, 0) ** 2)


def sd_capsule(g, a, b, r):
    ab = np.array(b) - np.array(a)
    px, py, pz = g.X - a[0], g.Y - a[1], g.Z - a[2]
    t = np.clip((px * ab[0] + py * ab[1] + pz * ab[2]) / (ab @ ab), 0, 1)
    return np.sqrt((px - t * ab[0]) ** 2 + (py - t * ab[1]) ** 2 + (pz - t * ab[2]) ** 2) - r


def sd_hex2(px, pz, apothem):
    """2D signed distance to a hexagon with flat top and bottom (apothem: centre to a flat side)."""
    k = (-0.866025404, 0.5, 0.577350269)
    x, z = np.abs(px), np.abs(pz)          # flat sides at z = +-apothem
    d = 2 * np.minimum(k[0] * x + k[1] * z, 0)
    x, z = x - d * k[0], z - d * k[1]
    x = x - np.clip(x, -k[2] * apothem, k[2] * apothem)
    z = z - apothem
    return np.sqrt(x * x + z * z) * np.sign(z)


def sd_arches(g):
    """(cut, flares): hexagons round both axles through the body, and thick flares on their three
    upper sides standing out from the body's sides."""
    a, band, out, depth = ARCH["apothem"], ARCH["band"], ARCH["out"], ARCH["depth"]
    cut = np.full(g.X.shape, np.inf, np.float32)
    flare = np.full(g.X.shape, np.inf, np.float32)
    for ax in (WHEELBASE / 2, -WHEELBASE / 2):
        h_in = sd_hex2(g.X - ax, g.Z - TYRE_R, a)
        h_out = sd_hex2(g.X - ax, g.Z - TYRE_R, a + band)
        ring = np.maximum(h_out, -h_in)
        upper = (TYRE_R - 0.0015) - g.Z
        side = np.abs(np.abs(g.Y) - (LOWER_HW + out - depth / 2)) - depth / 2
        cut = np.minimum(cut, np.maximum(h_in, np.abs(g.Y) - 0.06))
        flare = np.minimum(flare, np.maximum.reduce([ring, upper, side]))
    return cut, flare


def sd_tube(g, pts, r):
    """A tube swept along a polyline (Catmull-Rom smoothed)."""
    p = np.array(pts)
    ext = np.vstack([2 * p[0] - p[1], p, 2 * p[-1] - p[-2]])
    fine = []
    for i in range(1, len(ext) - 2):
        p0, p1, p2, p3 = ext[i - 1:i + 3]
        for t in np.linspace(0, 1, 6, endpoint=False):
            fine.append(0.5 * (2 * p1 + (-p0 + p2) * t + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t * t + (-p0 + 3 * p1 - 3 * p2 + p3) * t ** 3))
    fine.append(p[-1])
    d = np.full(g.X.shape, np.inf, np.float32)
    for a, b in zip(fine[:-1], fine[1:]):
        d = np.minimum(d, sd_capsule(g, a, b, r))
    return d


def sd_tray(g):
    t = TRAY
    outer = sd_box(g, ((t["x0"] + t["x1"]) / 2, (t["y0"] + t["y1"]) / 2, (t["z0"] + t["z1"]) / 2),
                   (t["x1"] - t["x0"], t["y1"] - t["y0"], t["z1"] - t["z0"]), 0.0015)
    w = t["wall"]
    inner = sd_box(g, ((t["x0"] + t["x1"]) / 2, (t["y0"] + t["y1"]) / 2, t["z1"]),
                   (t["x1"] - t["x0"] - 2 * w, t["y1"] - t["y0"] - 2 * w, 2 * (t["z1"] - t["floor"])), 0.001)
    return np.maximum(outer, -inner)


def fit_mast(L):
    """The trailer's mast (the pole the lidar tracks): a straight rod through the points above the
    battery around the tallest ones, from the bed to its top."""
    top = L[L[:, 2] > 0.12]
    c = np.median(top[:, :2], 0)
    m = L[(L[:, 2] > 0.075) & (np.hypot(L[:, 0] - c[0], L[:, 1] - c[1]) < 0.02)]
    mean = m.mean(0)
    d = np.linalg.svd(m - mean, full_matrices=False)[2][0]
    if d[2] < 0:
        d = -d
    rad = np.linalg.norm(np.cross(m - mean, d), axis=1)
    r = float(np.clip(np.median(rad), 0.003, 0.006))
    t0 = (0.03 - mean[2]) / d[2]
    t1 = (L[:, 2].max() - r - mean[2]) / d[2]
    return mean + t0 * d, mean + t1 * d, r


def fit_drawbar(L):
    """The drawbar: a rod from the hitch pin to the box's front, its height and offset along the
    trailer fitted as straight lines through the points between them."""
    m = L[(L[:, 0] > -0.032) & (L[:, 0] < -0.004) & (L[:, 2] < 0.05)]
    ky = np.polyfit(m[:, 0], m[:, 1], 1)
    kz = np.polyfit(m[:, 0], np.percentile(m[:, 2], 50) + 0 * m[:, 2] if len(m) < 30 else m[:, 2], 1)
    x0, x1 = -0.002, FLOW3["c"][0] + FLOW3["s"][0] / 2
    at = lambda x: np.array([x, np.polyval(ky, x), np.polyval(kz, x)])
    return at(x0), at(x1)


# --- surface ----------------------------------------------------------------------------------
CORNERS = np.array([(i, j, k) for i in (0, 1) for j in (0, 1) for k in (0, 1)])
EDGES = [(a, b) for a in range(8) for b in range(a + 1, 8) if np.abs(CORNERS[a] - CORNERS[b]).sum() == 1]


def trilinear(F, p):
    n = np.array(F.shape)
    p = np.clip(p, 0, n - 1.001)
    i = np.floor(p).astype(int)
    f = p - i
    out = np.zeros(len(p), np.float32)
    for c in CORNERS:
        w = np.prod(np.where(c, f, 1 - f), 1)
        out += w * F[i[:, 0] + c[0], i[:, 1] + c[1], i[:, 2] + c[2]]
    return out


def surface_nets(F):
    inside = F > 0.5
    n = np.array(F.shape)
    s = inside.astype(np.uint8)
    tot = sum(s[c[0]:n[0] - 1 + c[0], c[1]:n[1] - 1 + c[1], c[2]:n[2] - 1 + c[2]] for c in CORNERS)
    act = np.argwhere((tot > 0) & (tot < 8))
    vid = np.full(n - 1, -1, np.int64)
    vid[tuple(act.T)] = np.arange(len(act))
    acc = np.zeros((len(act), 3))
    cnt = np.zeros(len(act))
    for a, b in EDGES:
        pa, pb = act + CORNERS[a], act + CORNERS[b]
        va, vb = F[tuple(pa.T)], F[tuple(pb.T)]
        x = (va > 0.5) != (vb > 0.5)
        t = np.where(x, (0.5 - va) / np.where(x, vb - va, 1), 0)
        acc[x] += pa[x] + t[x, None] * (CORNERS[b] - CORNERS[a])
        cnt[x] += 1
    pos = acc / cnt[:, None]
    tris = []
    for ax in range(3):
        b, c = (ax + 1) % 3, (ax + 2) % 3
        e = np.zeros(3, int); e[ax] = 1
        eb = np.zeros(3, int); eb[b] = 1
        ec = np.zeros(3, int); ec[c] = 1
        lo = [0, 0, 0]; hi = list(n)
        hi[ax] -= 1
        lo[b] = 1; lo[c] = 1; hi[b] -= 1; hi[c] -= 1
        sl0 = tuple(slice(lo[i], hi[i]) for i in range(3))
        sl1 = tuple(slice(lo[i] + e[i], hi[i] + e[i]) for i in range(3))
        x = inside[sl0] != inside[sl1]
        p = np.argwhere(x) + lo
        flip = inside[tuple(p.T)]
        q = [vid[tuple((p - d).T)] for d in (0 * e, eb, eb + ec, ec)]
        t1 = np.stack([q[0], q[1], q[2]], 1)
        t2 = np.stack([q[0], q[2], q[3]], 1)
        t1[flip] = t1[flip][:, ::-1]
        t2[flip] = t2[flip][:, ::-1]
        tris += [t1, t2]
    tris = np.concatenate(tris)
    tris = tris[np.all(tris >= 0, 1)]
    return pos, tris


def normals_at(F, pos):
    g = np.stack([trilinear(F, pos + d) - trilinear(F, pos - d) for d in np.eye(3) * 0.75], 1)
    ln = np.linalg.norm(g, axis=1, keepdims=True)
    return np.where(ln > 1e-6, -g / np.maximum(ln, 1e-9), [0, 0, 1])


def simplify(pos, tris, cell):
    """Fewer triangles: vertices merged per grid cell (cell in voxels), each placed where it best keeps
    the planes of the triangles around it (quadric error, regularised toward their mean), so flat
    panels stay flat and edges stay sharp. Triangles that collapse are dropped."""
    key = np.floor(pos / cell).astype(np.int64)
    key = (key[:, 0] * 8192 + key[:, 1]) * 8192 + key[:, 2]
    u, cid = np.unique(key, return_inverse=True)
    k = len(u)
    a, b, c = pos[tris[:, 0]], pos[tris[:, 1]], pos[tris[:, 2]]
    n = np.cross(b - a, c - a)
    area = np.linalg.norm(n, axis=1)
    nn = n / np.maximum(area, 1e-12)[:, None]
    d = -(nn * a).sum(1)
    A = np.zeros((k, 3, 3))
    B = np.zeros((k, 3))
    for j in range(3):
        ci = cid[tris[:, j]]
        np.add.at(A, ci, area[:, None, None] * nn[:, :, None] * nn[:, None, :])
        np.add.at(B, ci, -(area * d)[:, None] * nn)
    mean = np.zeros((k, 3))
    np.add.at(mean, cid, pos)
    mean /= np.bincount(cid, minlength=k)[:, None]
    lam = 0.02 * (np.trace(A, axis1=1, axis2=2) / 3 + 1e-9)
    A2 = A + lam[:, None, None] * np.eye(3)
    x = np.linalg.solve(A2, (B + lam[:, None] * mean)[..., None])[..., 0]
    # keep each vertex near its cell
    x = np.where(np.linalg.norm(x - mean, axis=1, keepdims=True) > cell, mean, x)
    t = cid[tris]
    t = t[(t[:, 0] != t[:, 1]) & (t[:, 1] != t[:, 2]) & (t[:, 0] != t[:, 2])]
    t = np.unique(t, axis=0)
    used = np.unique(t)
    remap = np.full(k, -1)
    remap[used] = np.arange(len(used))
    return x[used], remap[t]


def bronco_colours(v, n, paint):
    """The body as the Bronco is finished: the paint, dark glass in the cabin's side, rear and
    windshield openings, dark sills and bumpers, a dark grille with round headlights, tail lights."""
    x, y, z = v[:, 0], v[:, 1], v[:, 2]
    nx, ny, nz = n[:, 0], n[:, 1], n[:, 2]
    col = np.tile(np.array(paint, float), (len(v), 1))
    glass, light, tail = (30, 36, 47), (226, 228, 222), (178, 34, 30)
    win_z = (z > 0.0652) & (z < 0.0742)
    side = (np.abs(ny) > 0.75) & win_z & (x > -0.081) & (x < 0.019) & (np.abs(x + 0.031) > 0.003) & (np.abs(x - 0.002) > 0.0025)
    rear = (nx < -0.75) & win_z & (np.abs(y) < CABIN_HW - 0.005) & (x < -0.07)
    shield = (nx > 0.4) & (nz > 0.3) & (z > 0.064) & (z < 0.0745) & (np.abs(y) < CABIN_HW - 0.004)
    col[side | rear | shield] = glass
    col[(z < 0.0405) & (np.abs(nz) < 0.7)] = TRIM                                    # sills, bumpers
    front = (nx > 0.7) & (x > 0.075)
    col[front & (z > 0.0405) & (z < 0.0565)] = TRIM                                  # grille
    for sy in (-1, 1):
        col[front & (np.hypot(y - sy * 0.0215, z - 0.0495) < 0.0048)] = light        # headlights
        col[(nx < -0.7) & (x < -0.08) & (np.abs(y - sy * 0.0275) < 0.003) & (z > 0.050) & (z < 0.058)] = tail
    return col


def build(name, g, parts):
    """parts: [(name, signed distance, colour)]; colour: (r, g, b) or f(vertices, normals)."""
    fields = [occ(d) for _, d, _ in parts]
    F = np.maximum.reduce(fields)
    pos, tris = surface_nets(F)
    n0 = len(pos)
    pos, tris = simplify(pos, tris, SIMPLIFY_CELL / VOX)
    nrm = normals_at(F, pos)
    vpos = g.lo + pos * VOX
    owner = np.argmax(np.stack([trilinear(f, pos) for f in fields], 1), 1)
    col = np.zeros((len(vpos), 3))
    for i, (_, _, c) in enumerate(parts):
        m = owner == i
        col[m] = c(vpos[m], nrm[m]) if callable(c) else c
    print(f"{name}: {n0} vertices simplified to {len(vpos)}, {len(tris)} triangles")
    return vpos, nrm, col, tris


def median_colour(C, keep, fallback):
    sel = C[keep]
    return tuple(float(v) for v in np.median(sel, 0)) if len(sel) > 100 else fallback


def read_points(path):
    b = open(path, "rb").read()
    assert b[:4] == b"TPC1"
    jl = struct.unpack_from("<I", b, 4)[0]
    meta = json.loads(b[8:8 + jl])
    o = 8 + jl
    parts = {}
    for p in meta["parts"]:
        n = p["count"]
        q = np.frombuffer(b, "<i2", n * 3, o).reshape(n, 3) / 1e4
        o += (n * 6 + 3) // 4 * 4
        c = np.frombuffer(b, np.uint8, n * 4, o).reshape(n, 4)[:, :3]
        o += n * 4
        parts[p["name"]] = (q, c)
    return meta, parts


def main(src, dst):
    meta, pp = read_points(src)
    T, TC = pp["truck"]
    L, LC = pp["trailer"]
    Ti, Li = TC.astype(int), LC.astype(int)
    paint = median_colour(TC, (Ti[:, 2] - Ti[:, 0] > 40) & (Ti[:, 2] > 90), (30, 66, 126))
    white = median_colour(LC, (Li.min(1) > 150) & (Li.max(1) - Li.min(1) < 40), (210, 212, 216))
    orange = median_colour(LC, (Li[:, 0] > 140) & (Li[:, 0] - Li[:, 1] > 50) & (Li[:, 2] < 120), (214, 96, 52))
    print("colours: paint", np.round(paint), "white", np.round(white), "orange", np.round(orange))

    g = Grid((-0.100, -0.050, 0.0), (0.092, 0.050, 0.135))
    cut, flares = sd_arches(g)
    body = np.maximum(np.minimum(sd_extrusion(g, LOWER, LOWER_HW, 0.0025), sd_extrusion(g, CABIN, CABIN_HW, 0.002)), -cut)
    d500 = np.minimum(sd_box(g, **D500_BASE), sd_cyl_z(g, *D500_HEAD["c"], D500_HEAD["r"], D500_HEAD["z0"], D500_HEAD["z1"]))
    chassis = np.minimum.reduce([sd_box(g, **CHASSIS), sd_cyl_y(g, WHEELBASE / 2, TYRE_R, AXLE_R, AXLE_HW),
                                 sd_cyl_y(g, -WHEELBASE / 2, TYRE_R, AXLE_R, AXLE_HW), sd_box(g, **REAR_HOLDER)])
    head = lambda v, n: np.where((v[:, 2] > D500_HEAD["z0"] + 0.0005)[:, None], [[72, 74, 80]], [[40, 41, 45]])
    truck = build("truck", g, [("body", body, lambda v, n: bronco_colours(v, n, paint)), ("flares", flares, TRIM),
                               ("phone", sd_box(g, **PHONE), (27, 28, 31)), ("d500", d500, head), ("chassis", chassis, DARK)])

    g2 = Grid((-0.160, -0.060, 0.0), (0.006, 0.060, 0.165))
    a, b, r = fit_mast(L)
    da, db = fit_drawbar(L)
    tw = meta["trailerWheel"]
    print(f"mast {np.round(a, 4)} -> {np.round(b, 4)} r {r * 1000:.1f} mm; drawbar {np.round(da, 4)} -> {np.round(db, 4)}")
    trailer = build("trailer", g2, [
        ("flow3", sd_box(g2, **FLOW3), white),
        ("tray", sd_tray(g2), GREY),
        ("tube", sd_tube(g2, TUBE, TUBE_R), orange),
        ("mast", sd_capsule(g2, a, b, r), (52, 53, 58)),
        ("drawbar", sd_capsule(g2, da, db, 0.0035), GREY),
        ("axle", sd_capsule(g2, (tw["x"], -tw["y"], tw["r"]), (tw["x"], tw["y"], tw["r"]), TRAILER_AXLE_R), DARK),
    ])

    out_meta = {
        "source": meta.get("source"),
        "units": "0.1 mm",
        "parts": [{"name": "truck", "vertices": len(truck[0]), "indices": truck[3].size},
                  {"name": "trailer", "vertices": len(trailer[0]), "indices": trailer[3].size}],
        "trailerWheel": tw,
    }
    js = json.dumps(out_meta).encode()
    js += b" " * (-len(js) % 4)
    chunks = [b"TMS1", struct.pack("<I", len(js)), js]
    for vpos, nrm, col, tris in (truck, trailer):
        n = len(vpos)
        q = np.zeros((n, 4), "<i2")
        q[:, :3] = np.clip(np.round(vpos * 1e4), -32767, 32767)
        nn = np.zeros((n, 4), np.int8)
        nn[:, :3] = np.clip(np.round(nrm * 127), -127, 127)
        cc = np.full((n, 4), 255, np.uint8)
        cc[:, :3] = np.clip(np.round(col), 0, 255)
        chunks += [q.tobytes(), nn.tobytes(), cc.tobytes(), tris.astype("<u4").tobytes()]
    raw = b"".join(chunks)
    gz = gzip.compress(raw, 9)
    open(dst, "wb").write(gz)
    print(f"wrote {dst}: {len(raw)} bytes, {len(gz)} gzipped")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        raise SystemExit(__doc__)
    main(sys.argv[1], sys.argv[2])
