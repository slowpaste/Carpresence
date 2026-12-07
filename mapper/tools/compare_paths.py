#!/usr/bin/env python3
"""Compares RTAB-Map's optimized path (rtabmap-export --poses, format 11: stamp x y z qx qy qz qw id)
with the truck brain's own poses recorded in a run (brain_state, wall-clock ms -> sensor clock).

Per run: both paths over the overlapping time, the best 2D rigid fit between them (they start in
different frames), RMSE / max deviation after the fit, path lengths and end-to-start gaps.
  compare_paths.py poses.txt runs/run-A.zip [runs/run-B.zip ...]
"""
import gzip, json, math, sys, zipfile
import numpy as np


def load_rtab(path):
    rows = []
    for line in open(path):
        p = line.split()
        if len(p) >= 8 and not line.startswith('#'):
            t, x, y, qz, qw = float(p[0]), float(p[1]), float(p[2]), float(p[6]), float(p[7])
            rows.append((t, x, y, 2 * math.atan2(qz, qw)))
    return np.array(sorted(rows))


def load_brain(zpath):
    z = zipfile.ZipFile(zpath)
    ev = next(n for n in z.namelist() if n.endswith('events.jsonl.gz'))
    offs, poses = [], []
    for line in gzip.open(z.open(ev)):
        e = json.loads(line)
        m = e.get('m')
        if not isinstance(m, dict):
            continue
        if m.get('type') == 'lidar' and isinstance(m.get('t'), (int, float)):
            offs.append(m['t'] - e['t'] / 1000)
        elif m.get('type') == 'brain_state':
            p = (m.get('data') or {}).get('pose')
            if p and all(isinstance(p.get(k), (int, float)) for k in ('x', 'y', 'theta')):
                poses.append((e['t'] / 1000, p['x'], p['y'], p['theta']))
    off = sorted(offs)[len(offs) // 2]
    a = np.array(poses)
    a[:, 0] += off
    return a


def length(xy):
    return float(np.sum(np.hypot(*np.diff(xy, axis=0).T))) if len(xy) > 1 else 0.0


def rigid_fit(src, dst):
    """R, t minimizing |R src + t - dst| (2D Kabsch)."""
    cs, cd = src.mean(0), dst.mean(0)
    H = (src - cs).T @ (dst - cd)
    U, _, Vt = np.linalg.svd(H)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[1] *= -1
        R = Vt.T @ U.T
    return R, cd - R @ cs


def main():
    rt = load_rtab(sys.argv[1])
    print(f'RTAB-Map poses: {len(rt)}')
    for zp in sys.argv[2:]:
        br = load_brain(zp)
        name = zp.rsplit('/', 1)[-1]
        sel = (rt[:, 0] >= br[0, 0] - 1) & (rt[:, 0] <= br[-1, 0] + 1)
        r = rt[sel]
        if len(r) < 5:
            print(f'{name}: no RTAB-Map poses in this run\'s time span'); continue
        bx = np.interp(r[:, 0], br[:, 0], br[:, 1])
        by = np.interp(r[:, 0], br[:, 0], br[:, 2])
        B = np.c_[bx, by]
        A = r[:, 1:3]
        R, t = rigid_fit(A, B)
        d = np.hypot(*(A @ R.T + t - B).T)
        print(f'{name}: {len(r)} nodes over {r[-1,0]-r[0,0]:.0f} s | path rtabmap {length(A):.1f} m, brain {length(B):.1f} m '
              f'| after fit: rmse {100*math.sqrt(np.mean(d**2)):.1f} cm, max {100*d.max():.1f} cm '
              f'| end-start gap rtabmap {100*np.hypot(*(A[-1]-A[0])):.0f} cm, brain {100*np.hypot(*(B[-1]-B[0])):.0f} cm')


if __name__ == '__main__':
    main()
