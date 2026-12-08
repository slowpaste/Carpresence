#!/usr/bin/env python3
"""
A clean, solid model of the truck and trailer for the cockpit's 3D map (public/js/truck-model.js),
built on the scan (tools/truck-points.bin, from tools/truck_model.py) as the reference for size,
shape and colour.

    python3 -I tools/truck_mesh.py tools/truck-points.bin public/models/truck-mesh.tms

Parts whose real shape is known are drawn as that shape at their published size, placed where
the scan shows them:
  - the Bronco body (Axial SCX24 Bronco: 162 x 72 x 71 mm, wheelbase 99 mm): a lower body
    with wheel arches and a narrower cabin with a raked windshield, flat panels with rounded edges,
    their outline measured off the scan (bonnet ~58 mm, belt line ~62 mm, roof ~76 mm);
  - the Bluefox NX1 on the roof (100 x 49 x 12.5 mm): a rounded slab;
  - the LDROBOT D500 on the phone (46.3 mm wide, 35 mm tall): a base with the round scanning head;
  - the Sharge Flow 3 on the trailer (80 x 50 x 35.8 mm): a rounded box;
  - a dark chassis and axles under the body.
Everything else (the roof frame, the rear ToF holder, the trailer's bed, drawbar, mast and orange
tube) is carved from the scan's points: they are joined into a solid (holes closed, specks
dropped). All parts are one field per vehicle; its surface (surface nets) gets normals from the
field and colours from the scan points around it (fixed colours where the scan can't be trusted:
the phone). Wheels are not here: the cockpit draws its own, which steer and roll.

Output (gzip): "TMS1", u32 json length, json {parts: [{name, vertices, indices}], trailerWheel,
...}, then per part: vertices x (i16 x, y, z in 0.1 mm, i16 pad), x (i8 nx, ny, nz, pad),
x (u8 r, g, b, 255), then indices (u32).
"""

import gzip
import json
import struct
import sys
from collections import deque

import numpy as np

VOX = 0.0009                      # m, the field's grid
SIMPLIFY_CELL = 0.0018            # m, vertices merged per cell of this size

# --- measured off the scan (truck frame: x forward, y left, z up, origin on the floor under the
# wheelbase midpoint) -------------------------------------------------------------------------
WHEELBASE, TYRE_R = 0.099, 0.0175
LOWER = [(-0.086, 0.036), (0.077, 0.036), (0.083, 0.043), (0.083, 0.054), (0.078, 0.059),
         (0.041, 0.060), (0.041, 0.0625), (-0.086, 0.0625)]                   # side profile (x, z)
LOWER_HW = 0.033
CABIN = [(-0.0855, 0.0615), (0.041, 0.0615), (0.023, 0.0765), (-0.0845, 0.0765)]
CABIN_HW = 0.0295
ARCH_R = 0.0225                   # wheel arches, round the axles
PHONE = dict(c=(-0.007, 0.0, 0.0828), s=(0.100, 0.049, 0.0125), r=0.003)       # Bluefox NX1
D500_BASE = dict(c=(-0.031, 0.0, 0.1020), s=(0.046, 0.0463, 0.021), r=0.004)    # LDROBOT D500
D500_HEAD = dict(c=(-0.031, 0.0), r=0.0195, z0=0.1120, z1=0.1265)
CHASSIS = dict(c=(0.0, 0.0, 0.0245), s=(0.130, 0.032, 0.024), r=0.003)
AXLE_R, AXLE_HW = 0.004, 0.024
# trailer frame: origin at the hitch pin, x toward the truck
FLOW3 = dict(c=(-0.091, -0.003, 0.0449), s=(0.080, 0.050, 0.0358), r=0.0055)    # Sharge Flow 3
BED = dict(c=(-0.091, -0.003, 0.0225), s=(0.088, 0.060, 0.006), r=0.002)       # under the Flow 3

DARK = (34, 35, 39)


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


def ball_offsets(rv):
    k = int(np.ceil(rv))
    return [(i, j, l) for i in range(-k, k + 1) for j in range(-k, k + 1) for l in range(-k, k + 1) if i * i + j * j + l * l <= rv * rv]


def shift_or(a, offs):
    out = np.zeros_like(a)
    n = a.shape
    for i, j, l in offs:
        src = a[max(0, -i):n[0] - max(0, i), max(0, -j):n[1] - max(0, j), max(0, -l):n[2] - max(0, l)]
        out[max(0, i):n[0] - max(0, -i), max(0, j):n[1] - max(0, -j), max(0, l):n[2] - max(0, -l)] |= src
    return out


def blur(a, passes=2):
    a = a.astype(np.float32)
    for _ in range(passes):
        for ax in range(3):
            p = np.pad(a, [(1, 1) if i == ax else (0, 0) for i in range(3)], mode="edge")
            sl = lambda s: tuple(slice(s, s + a.shape[ax]) if i == ax else slice(None) for i in range(3))
            a = 0.25 * p[sl(0)] + 0.5 * p[sl(1)] + 0.25 * p[sl(2)]
    return a


def carve(g, pts, close_r=0.0028, open_r=0.0018, min_vox=150):
    """Scan points -> a closed solid: voxels with points, grown by close_r, shrunk back by open_r,
    small specks dropped, smoothed."""
    o = np.zeros(g.n, bool)
    idx = np.round((pts - g.lo) / VOX).astype(int)
    ok = np.all((idx >= 0) & (idx < g.n), 1)
    o[tuple(idx[ok].T)] = True
    o = shift_or(o, ball_offsets(close_r / VOX))
    o = ~shift_or(~o, ball_offsets(open_r / VOX))
    # drop small groups (face-connected)
    vox = np.argwhere(o)
    lab = label_voxels(vox)
    sizes = np.bincount(lab)
    keep = sizes[lab] >= min_vox
    o[:] = False
    o[tuple(vox[keep].T)] = True
    return np.clip(blur(o, 3), 0, 1)


def label_voxels(vox):
    ids = {tuple(v): i for i, v in enumerate(vox)}
    lab = np.full(len(vox), -1)
    n = 0
    for i, v in enumerate(map(tuple, vox)):
        if lab[i] >= 0:
            continue
        lab[i] = n
        dq = deque([v])
        while dq:
            x, y, z = dq.popleft()
            for nb in ((x + 1, y, z), (x - 1, y, z), (x, y + 1, z), (x, y - 1, z), (x, y, z + 1), (x, y, z - 1)):
                j = ids.get(nb)
                if j is not None and lab[j] < 0:
                    lab[j] = n
                    dq.append(nb)
        n += 1
    return lab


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


def colours_at(vpos, pts, cols, fallback, cell=0.0025, sigma=0.002):
    """Average scan colour around each vertex (Gaussian weights through cells of points);
    wider if nothing is near; fallback where there's nothing at all."""
    out = np.zeros((len(vpos), 3))
    have = np.zeros(len(vpos), bool)
    for cs, sg in ((cell, sigma), (2.5 * cell, 2.5 * sigma)):
        key = lambda g: (g[:, 0] * 4096 + g[:, 1]) * 4096 + g[:, 2]
        gp = np.floor(pts / cs).astype(np.int64) + 1000
        k = key(gp)
        o = np.argsort(k)
        k, P, Cc = k[o], pts[o], cols[o].astype(float)
        u, start, count = np.unique(k, return_index=True, return_counts=True)
        csum = np.add.reduceat(Cc, start)
        psum = np.add.reduceat(P, start)
        cm, pm = csum / count[:, None], psum / count[:, None]
        gv = np.floor(vpos / cs).astype(np.int64) + 1000
        acc = np.zeros((len(vpos), 3))
        wsum = np.zeros(len(vpos))
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for dz in (-1, 0, 1):
                    kk = key(gv + [dx, dy, dz])
                    i = np.clip(np.searchsorted(u, kk), 0, len(u) - 1)
                    hit = u[i] == kk
                    d2 = ((vpos - pm[i]) ** 2).sum(1)
                    w = np.where(hit, count[i] * np.exp(-d2 / (2 * sg * sg)), 0)
                    acc += w[:, None] * cm[i]
                    wsum += w
        new = (wsum > 0.05) & ~have
        out[new] = acc[new] / wsum[new, None]
        have |= new
    out[~have] = fallback
    return out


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


def kmeans(x, k, w=None, iters=25):
    rng = np.random.default_rng(3)
    c = x[rng.choice(len(x), k, replace=False)].astype(float)
    w = np.ones(len(x)) if w is None else w
    for _ in range(iters):
        lab = np.argmin(((x[:, None, :] - c[None]) ** 2).sum(2), 1)
        for j in range(k):
            m = lab == j
            if m.any():
                c[j] = np.average(x[m], 0, w[m])
    return c, lab


def palette_colours(col, tris, owner, ks, sel_parts):
    """Each part's vertices take the nearest of its own few main colours (k-means of what the scan
    shows there), then a few rounds of majority vote over neighbours drop single specks: clean
    flat panels with the windows, trim and markings kept."""
    col = col.copy()
    nbr_a = np.concatenate([tris[:, 0], tris[:, 1], tris[:, 2], tris[:, 1], tris[:, 2], tris[:, 0]])
    nbr_b = np.concatenate([tris[:, 1], tris[:, 2], tris[:, 0], tris[:, 0], tris[:, 1], tris[:, 2]])
    for i in sel_parts:
        m = owner == i
        if m.sum() < 50:
            continue
        cen, lab = kmeans(col[m], ks[i])
        full = np.full(len(col), -1)
        full[m] = lab
        for _ in range(3):
            votes = np.zeros((len(col), ks[i]))
            ok = (full[nbr_a] >= 0) & (full[nbr_b] >= 0)
            np.add.at(votes, (nbr_a[ok], full[nbr_b[ok]]), 1)
            votes[m, :] += np.eye(ks[i])[full[m]] * 0.5
            new = np.argmax(votes, 1)
            full[m] = new[m]
        col[m] = cen[full[m]]
    return col


def bronco_colours(v, n, scan, paint):
    """The body painted as the Bronco is finished: one paint colour (the scan's), dark glass in
    the cabin's side, rear and windshield openings, dark trim round the wheel arches and on the
    bumpers, a dark grille with round headlights, small tail lights."""
    x, y, z = v[:, 0], v[:, 1], v[:, 2]
    nx, ny, nz = n[:, 0], n[:, 1], n[:, 2]
    col = np.tile(np.array(paint, float), (len(v), 1))
    glass, trim, light, tail = (30, 36, 47), (30, 31, 34), (226, 228, 222), (178, 34, 30)
    win_z = (z > 0.0652) & (z < 0.0742)
    side = (np.abs(ny) > 0.75) & win_z & (x > -0.081) & (x < 0.019) & (np.abs(x + 0.031) > 0.003) & (np.abs(x - 0.002) > 0.0025)
    rear = (nx < -0.75) & win_z & (np.abs(y) < CABIN_HW - 0.005) & (x < -0.07)
    shield = (nx > 0.4) & (nz > 0.3) & (z > 0.064) & (z < 0.0745) & (np.abs(y) < CABIN_HW - 0.004)
    col[side | rear | shield] = glass
    arch = np.minimum(np.hypot(x - WHEELBASE / 2, z - TYRE_R), np.hypot(x + WHEELBASE / 2, z - TYRE_R))
    col[(arch < ARCH_R + 0.0035) & (z < 0.05)] = trim
    col[(z < 0.0405) & (np.abs(nz) < 0.7)] = trim                                    # sills, bumpers
    front = (nx > 0.7) & (x > 0.075)
    col[front & (z > 0.0405) & (z < 0.0565)] = trim                                  # grille
    for sy in (-1, 1):
        col[front & (np.hypot(y - sy * 0.0215, z - 0.0495) < 0.0048)] = light        # headlights
        col[(nx < -0.7) & (x < -0.08) & (np.abs(y - sy * 0.0275) < 0.003) & (z > 0.050) & (z < 0.058)] = tail
    return col


def build(name, g, parts, pts, cols):
    """parts: [(name, field, colour mode)] mode: the number of main colours to take from the scan,
    or a fixed (r, g, b)."""
    F = np.maximum.reduce([f for _, f, _ in parts])
    pos, tris = surface_nets(F)
    n0 = len(pos)
    pos, tris = simplify(pos, tris, SIMPLIFY_CELL / VOX)
    print(f"{name}: {n0} vertices simplified to {len(pos)}")
    nrm = normals_at(F, pos)
    vpos = g.lo + pos * VOX
    owner = np.argmax(np.stack([trilinear(f, pos) for _, f, _ in parts], 1), 1)
    col = colours_at(vpos, pts, cols, np.median(cols, 0))
    ks = [mode if isinstance(mode, int) and not isinstance(mode, bool) else 0 for _, _, mode in parts]
    col = palette_colours(col, tris, owner, ks, [i for i, k in enumerate(ks) if k])
    for i, (_, _, mode) in enumerate(parts):
        m = owner == i
        if isinstance(mode, tuple):
            col[m] = mode
        elif callable(mode):
            col[m] = mode(vpos[m], nrm[m], col[m])
    print(f"{name}: {len(vpos)} vertices, {len(tris)} triangles")
    return vpos, nrm, col, tris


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

    # --- truck ---
    T, TC = pp["truck"]
    g = Grid((-0.100, -0.050, 0.0), (0.092, 0.050, 0.135))
    arches = np.minimum(sd_cyl_y(g, WHEELBASE / 2, TYRE_R, ARCH_R, 0.06), sd_cyl_y(g, -WHEELBASE / 2, TYRE_R, ARCH_R, 0.06))
    body = np.maximum(np.minimum(sd_extrusion(g, LOWER, LOWER_HW, 0.0025), sd_extrusion(g, CABIN, CABIN_HW, 0.002)), -arches)
    phone = sd_box(g, **PHONE)
    d500 = np.minimum(sd_box(g, **D500_BASE), sd_cyl_z(g, *D500_HEAD["c"], D500_HEAD["r"], D500_HEAD["z0"], D500_HEAD["z1"]))
    chassis = np.minimum(sd_box(g, **CHASSIS), np.minimum(sd_cyl_y(g, WHEELBASE / 2, TYRE_R, AXLE_R, AXLE_HW), sd_cyl_y(g, -WHEELBASE / 2, TYRE_R, AXLE_R, AXLE_HW)))
    solid = np.minimum.reduce([body, phone, d500, chassis])
    # what the shapes don't cover is carved from the scan (points more than 3 mm outside them)
    away = trilinear(solid, (T - g.lo) / VOX) > 0.003
    rest = carve(g, T[away])
    blue = TC[(TC[:, 2].astype(int) - TC[:, 0] > 40) & (TC[:, 2] > 90)]
    paint = tuple(np.median(blue, 0)) if len(blue) > 100 else (38, 84, 168)
    print(f"paint {np.round(paint)} from {len(blue)} blue points")
    d500_col = lambda v, n, c: np.where((v[:, 2] > D500_HEAD["z0"] + 0.0005)[:, None], [[72, 74, 80]], [[40, 41, 45]])
    truck = build("truck", g, [("body", occ(body), lambda v, n, c: bronco_colours(v, n, c, paint)), ("phone", occ(phone), (27, 28, 31)), ("d500", occ(d500), d500_col),
                               ("chassis", occ(chassis), DARK), ("carved", rest, 3)], T, TC)

    # --- trailer ---
    L, LC = pp["trailer"]
    g2 = Grid((-0.235, -0.075, 0.0), (0.012, 0.075, 0.17))
    flow3 = sd_box(g2, **FLOW3)
    a, b, r = fit_mast(L)
    mast = sd_capsule(g2, a, b, r)
    print(f"mast: {np.round(a, 4)} -> {np.round(b, 4)}, radius {r * 1000:.1f} mm")
    da, db = fit_drawbar(L)
    print(f"drawbar: {np.round(da, 4)} -> {np.round(db, 4)}")
    bar = np.minimum(sd_capsule(g2, da, db, 0.0035), sd_box(g2, **BED))
    near = lambda f, tol: trilinear(f, (L - g2.lo) / VOX) <= tol
    away = ~(near(flow3, 0.003) | near(mast, 0.004) | near(bar, 0.004))
    rest2 = carve(g2, L[away])
    trailer = build("trailer", g2, [("flow3", occ(flow3), 3), ("mast", occ(mast), (52, 53, 58)), ("frame", occ(bar), (70, 70, 74)),
                                    ("carved", rest2, 5)], L, LC)

    out_meta = {
        "source": meta.get("source"),
        "units": "0.1 mm",
        "parts": [{"name": "truck", "vertices": len(truck[0]), "indices": truck[3].size},
                  {"name": "trailer", "vertices": len(trailer[0]), "indices": trailer[3].size}],
        "trailerWheel": meta.get("trailerWheel"),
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
    open(dst, "wb").write(gzip.compress(raw, 9))
    print(json.dumps(out_meta))
    print(f"wrote {dst}: {len(raw)} bytes, {len(gzip.compress(raw, 9))} gzipped")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        raise SystemExit(__doc__)
    main(sys.argv[1], sys.argv[2])
