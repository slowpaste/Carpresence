#!/usr/bin/env python3
"""
Checks a splat dataset written by public/js/splat-capture.js (folder or .zip), independently of
the JavaScript that wrote it:

  1. reads COLMAP sparse/0/{cameras,images,points3D}.bin, transforms.json and points3D.ply;
  2. COLMAP and nerfstudio poses agree (same camera centres and axes);
  3. photometric check: the coloured points, projected into the saved JPEGs with the COLMAP poses,
     land on pixels of their own colour far more often than with the images shuffled (wrong poses).
     Wrong axes, intrinsics or pose conventions fail this.

Usage: python3 tests/splat_check.py DATASET(.zip|dir) [--assert]
"""

import argparse
import io
import json
import struct
import sys
import zipfile
from pathlib import Path

import numpy as np
from PIL import Image


class Source:
    def __init__(self, path):
        p = Path(path)
        self.zip = zipfile.ZipFile(p) if p.is_file() else None
        self.dir = None if self.zip else p

    def read(self, name):
        if self.zip:
            return self.zip.read(name)
        return (self.dir / name).read_bytes()


def read_cameras(b):
    n, = struct.unpack_from("<Q", b, 0)
    o = 8
    cams = {}
    for _ in range(n):
        cid, model, w, h = struct.unpack_from("<iiQQ", b, o)
        o += 24
        assert model == 1, f"expected PINHOLE (1), got {model}"
        fx, fy, cx, cy = struct.unpack_from("<4d", b, o)
        o += 32
        cams[cid] = dict(w=w, h=h, fx=fx, fy=fy, cx=cx, cy=cy)
    return cams


def quat_to_R(q):
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def read_images(b):
    n, = struct.unpack_from("<Q", b, 0)
    o = 8
    imgs = []
    for _ in range(n):
        iid, = struct.unpack_from("<i", b, o); o += 4
        q = struct.unpack_from("<4d", b, o); o += 32
        t = struct.unpack_from("<3d", b, o); o += 24
        cid, = struct.unpack_from("<i", b, o); o += 4
        end = b.index(b"\0", o)
        name = b[o:end].decode(); o = end + 1
        n2d, = struct.unpack_from("<Q", b, o); o += 8 + n2d * 24
        imgs.append(dict(id=iid, R=quat_to_R(q), t=np.array(t), cam=cid, name=name, qnorm=float(np.linalg.norm(q))))
    return imgs


def read_points(b):
    n, = struct.unpack_from("<Q", b, 0)
    o = 8
    xyz = np.zeros((n, 3))
    rgb = np.zeros((n, 3))
    for i in range(n):
        _, x, y, z, r, g, bl, _, tl = struct.unpack_from("<Q3d3BdQ", b, o)
        o += 8 + 24 + 3 + 8 + 8 + tl * 8
        xyz[i] = (x, y, z)
        rgb[i] = (r, g, bl)
    return xyz, rgb


def read_ply(b):
    head_end = b.index(b"end_header\n") + len(b"end_header\n")
    header = b[:head_end].decode()
    n = int(header.split("element vertex ")[1].split()[0])
    dt = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("r", "u1"), ("g", "u1"), ("b", "u1")])
    return np.frombuffer(b, dtype=dt, count=n, offset=head_end)


def photometric(imgs, cams, xyz, rgb, src, perm=None, max_images=60, max_range=2.5):
    rng = np.random.default_rng(0)
    pick = imgs if len(imgs) <= max_images else [imgs[i] for i in sorted(rng.choice(len(imgs), max_images, replace=False))]
    diffs = []
    for k, im in enumerate(pick):
        pix_src = im if perm is None else pick[perm[k]]
        arr = np.asarray(Image.open(io.BytesIO(src.read("images/" + pix_src["name"]))).convert("RGB"), dtype=np.float64)
        c = cams[im["cam"]]
        pc = xyz @ im["R"].T + im["t"]
        z = pc[:, 2]
        ok = (z > 0.06) & (z < max_range)
        u = c["fx"] * pc[:, 0] / np.where(ok, z, 1) + c["cx"]
        v = c["fy"] * pc[:, 1] / np.where(ok, z, 1) + c["cy"]
        ok &= (u >= 1) & (v >= 1) & (u < c["w"] - 1) & (v < c["h"] - 1)
        if not ok.any():
            continue
        sampled = arr[v[ok].astype(int), u[ok].astype(int)]
        diffs.append(np.abs(sampled - rgb[ok]).mean(axis=1))
    d = np.concatenate(diffs) if diffs else np.array([np.nan])
    return float(np.median(d)), float(np.mean(d < 20)), int(d.size)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dataset")
    ap.add_argument("--assert", dest="do_assert", action="store_true")
    args = ap.parse_args()
    src = Source(args.dataset)

    cams = read_cameras(src.read("sparse/0/cameras.bin"))
    imgs = read_images(src.read("sparse/0/images.bin"))
    xyz, rgb = read_points(src.read("sparse/0/points3D.bin"))
    ply = read_ply(src.read("points3D.ply"))
    tf = json.loads(src.read("transforms.json"))
    fails = []
    print(f"images {len(imgs)}, points {len(xyz)}, ply {len(ply)}, camera {cams[1]}")
    if len(imgs) < 10:
        fails.append(f"only {len(imgs)} images")
    if len(ply) != len(xyz):
        fails.append("ply and points3D.bin differ in size")

    # 2. COLMAP vs nerfstudio poses
    worst_c, worst_r = 0.0, 0.0
    by_name = {Path(f["file_path"]).name: np.array(f["transform_matrix"]) for f in tf["frames"]}
    for im in imgs:
        c2w = by_name[im["name"]]
        C = -im["R"].T @ im["t"]
        worst_c = max(worst_c, float(np.linalg.norm(C - c2w[:3, 3])))
        R_gl = im["R"].T @ np.diag([1, -1, -1])  # OpenCV camera axes → OpenGL (y up, z back)
        worst_r = max(worst_r, float(np.abs(R_gl - c2w[:3, :3]).max()))
        if abs(im["qnorm"] - 1) > 1e-6:
            fails.append(f"non-unit quaternion in {im['name']}")
            break
    print(f"COLMAP vs nerfstudio: centre diff {worst_c:.2e} m, axes diff {worst_r:.2e}")
    if worst_c > 1e-4 or worst_r > 1e-4:
        fails.append("COLMAP and nerfstudio poses disagree")
    if abs(tf["fl_x"] - cams[1]["fx"]) > 1e-6 or tf["w"] != cams[1]["w"]:
        fails.append("intrinsics differ between transforms.json and cameras.bin")

    # Cameras sit ~7 cm above the floor and look level-ish: down axis ≈ world −z
    downs = np.array([im["R"][1] for im in imgs])
    heights = np.array([(-im["R"].T @ im["t"])[2] for im in imgs])
    print(f"camera height {heights.mean() * 100:.1f} cm (sd {heights.std() * 100:.1f}), mean down axis {downs.mean(axis=0).round(3)}")
    if downs.mean(axis=0)[2] > -0.95:
        fails.append("camera 'down' axis is not pointing down")

    # 3. Photometric consistency vs shuffled images
    med, frac, n = photometric(imgs, cams, xyz, rgb, src)
    rng = np.random.default_rng(1)
    k = min(60, len(imgs))
    perm = rng.permutation(k)
    # a shuffle that moves every image (a derangement-ish roll)
    perm = np.roll(np.arange(k), k // 2)
    med_s, frac_s, n_s = photometric(imgs, cams, xyz, rgb, src, perm=perm)
    print(f"photometric: median |Δrgb| {med:.1f} ({frac * 100:.0f}% within 20) over {n} projections; "
          f"shuffled images: {med_s:.1f} ({frac_s * 100:.0f}% within 20)")
    if not (frac > 0.6 and frac > frac_s + 0.2):
        fails.append("points do not land on their own colour in the images")

    if args.do_assert and fails:
        print("[FAIL] " + "; ".join(fails))
        return 1
    print("[PASS] dataset consistent" if not fails else "[WARN] " + "; ".join(fails))
    return 0


if __name__ == "__main__":
    sys.exit(main())
