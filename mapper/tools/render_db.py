#!/usr/bin/env python3
"""Top-down PNG per map (session) straight from an RTAB-Map database: each node's stored laser scan
placed at its pose. Uses optimized poses from `rtabmap-export --poses` (format 11, id last) where
given, the node's raw odometry pose otherwise. Path in red.
  render_db.py map.db out_prefix [poses.txt] [--res 0.02]
"""
import argparse, math, sqlite3, struct, zlib
import numpy as np
from PIL import Image


def mat(blob):
    rows, cols, typ = struct.unpack('<3i', blob[-12:])
    raw = zlib.decompress(blob[:-12])
    ch = (typ >> 3) + 1
    return np.frombuffer(raw, '<f4').reshape(rows * cols, ch)


def T(v):
    m = np.eye(4); m[:3, :4] = np.array(v, float).reshape(3, 4); return m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('db'); ap.add_argument('out'); ap.add_argument('poses', nargs='?')
    ap.add_argument('--res', type=float, default=0.02)
    a = ap.parse_args()
    opt = {}
    if a.poses:
        for line in open(a.poses):
            p = line.split()
            if len(p) >= 9 and not line.startswith('#'):
                x, y, z, qx, qy, qz, qw = map(float, p[1:8])
                th = 2 * math.atan2(qz, qw)
                m = np.eye(4); m[0, 0] = m[1, 1] = math.cos(th); m[0, 1] = -math.sin(th); m[1, 0] = math.sin(th)
                m[:3, 3] = (x, y, z); opt[int(p[8])] = m
    c = sqlite3.connect(a.db)
    rows = c.execute('select n.id, n.map_id, n.pose, d.scan, d.scan_info from Node n join Data d on d.id = n.id order by n.id').fetchall()
    maps = {}
    for nid, mid, pose, scan, info in rows:
        if pose is None or len(pose) != 48:
            continue
        P = opt.get(nid, T(struct.unpack('<12f', pose)))
        entry = maps.setdefault(mid, {'pts': [], 'path': [], 'opt': 0, 'n': 0})
        entry['n'] += 1; entry['opt'] += nid in opt
        entry['path'].append(P[:2, 3])
        if scan:
            pts = mat(scan)[:, :3].astype(float)
            fi = struct.unpack('<%df' % (len(info) // 4), info)
            L = T(fi[-12:])
            w = (P @ L @ np.c_[pts, np.ones(len(pts))].T).T
            entry['pts'].append(w[:, :2])
    for mid, e in sorted(maps.items()):
        pts = np.vstack(e['pts']) if e['pts'] else np.zeros((0, 2))
        path = np.array(e['path'])
        allp = np.vstack([pts, path])
        lo, hi = allp.min(0) - 0.5, allp.max(0) + 0.5
        w, h = (((hi - lo) / a.res).astype(int) + 1)
        img = np.zeros((h, w), np.uint32)
        cx = ((pts[:, 0] - lo[0]) / a.res).astype(int).clip(0, w - 1)
        cy = (h - 1 - ((pts[:, 1] - lo[1]) / a.res).astype(int)).clip(0, h - 1)
        np.add.at(img, (cy, cx), 1)
        rgb = np.full((h, w, 3), 255, np.uint8)
        hit = img > 0
        g = np.clip(190 - 45 * np.log2(img[hit].astype(float) + 1), 0, 160).astype(np.uint8)
        rgb[hit] = np.stack([g, g, g], 1)
        px = ((path[:, 0] - lo[0]) / a.res).astype(int).clip(0, w - 1)
        py = (h - 1 - ((path[:, 1] - lo[1]) / a.res).astype(int)).clip(0, h - 1)
        rgb[py, px] = (220, 40, 40)
        out = f'{a.out}-map{mid}.png'
        Image.fromarray(rgb).save(out)
        print(f'{out}: {e["n"]} nodes ({e["opt"]} optimized), {len(pts)} points, {hi[0]-lo[0]:.1f} x {hi[1]-lo[1]:.1f} m')


if __name__ == '__main__':
    main()
