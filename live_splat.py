"""Incremental capture -> bounded Brush batches -> atomic, complete browser snapshots.

Uses only the standard library. Brush is an external, explicitly configured executable.
Training is asynchronous between short batches; this is not a modified Brush optimizer.
"""
import asyncio
import json
import math
import re
import shutil
import struct
import uuid
from pathlib import Path

IMAGE = re.compile(r"images/[0-9]{5}\.jpg\Z")
MAX_FRAMES = 160
MAX_POINTS = 40000
MAX_IMAGES = 1200


async def finish_thread(function, *args):
    """On cancellation, let a filesystem operation finish before reusing its batch paths."""
    task = asyncio.create_task(asyncio.to_thread(function, *args))
    try:
        return await asyncio.shield(task)
    except asyncio.CancelledError:
        await task
        raise


def finite(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


def validate_update(data):
    if not isinstance(data, dict) or not isinstance(data.get('transforms'), dict):
        raise ValueError('expected a capture object with transforms')
    t = data.get("transforms", {})
    for key in ("w", "h"):
        if not isinstance(t.get(key), int) or not 1 <= t[key] <= 1920:
            raise ValueError("invalid image dimensions")
    for key in ("fl_x", "fl_y", "cx", "cy"):
        if not finite(t.get(key)) or abs(t[key]) > 100000:
            raise ValueError("invalid camera intrinsics")
    if min(t["fl_x"], t["fl_y"]) <= 0:
        raise ValueError("invalid focal length")
    frames = t.get("frames", [])
    if not isinstance(frames, list) or not 1 <= len(frames) <= MAX_FRAMES:
        raise ValueError("need 1..160 posed frames")
    names = set()
    for f in frames:
        if not isinstance(f, dict):
            raise ValueError('invalid frame object')
        name, m = f.get("file_path", ""), f.get("transform_matrix")
        if not IMAGE.fullmatch(name) or name in names:
            raise ValueError("invalid or duplicate image name")
        names.add(name)
        if not isinstance(m, list) or len(m) != 4 or any(not isinstance(r, list) or len(r) != 4 for r in m):
            raise ValueError("invalid camera matrix")
        if any(not finite(x) or abs(x) > 1e6 for r in m for x in r) or m[3] != [0, 0, 0, 1]:
            raise ValueError("invalid camera matrix")
    total = 0
    for kind in ("measured", "floor"):
        a = data.get(kind, [])
        if not isinstance(a, list) or len(a) % 6 or any(not finite(x) or abs(x) > 1e6 for x in a):
            raise ValueError("invalid point cloud")
        total += len(a) // 6
    if total > MAX_POINTS:
        raise ValueError("too many seed points")
    anchors = data.get("anchors", [])
    if not isinstance(anchors, list) or len(anchors) > MAX_IMAGES:
        raise ValueError("too many anchors")
    if any(a is not None and (not isinstance(a, list) or len(a) != 3 or any(not finite(x) for x in a)) for a in anchors):
        raise ValueError("invalid anchors")
    # Never use user-supplied paths or auxiliary metadata as Brush file references.
    clean = {k: t[k] for k in ("w", "h", "fl_x", "fl_y", "cx", "cy")}
    clean.update(camera_model="OPENCV", k1=0, k2=0, p1=0, p2=0, ply_file_path="points3D.ply")
    clean["frames"] = [{"file_path": f["file_path"], "transform_matrix": f["transform_matrix"]} for f in frames]
    return {"transforms": clean, "measured": data.get("measured", []), "floor": data.get("floor", []), "anchors": anchors}


def anchors_moved(old, new):
    for a, b in zip(old, new):
        if (a is None) != (b is None):
            return True
        if a is not None and (math.hypot(a[0] - b[0], a[1] - b[1]) > .01
                              or abs(math.atan2(math.sin(a[2] - b[2]), math.cos(a[2] - b[2]))) > .01):
            return True
    return len(new) < len(old)


def write_cloud(path, measured, floor, maximum=MAX_POINTS):
    points = measured + floor
    if len(points) // 6 > maximum:
        step = len(points) / 6 / maximum
        points = [v for i in range(maximum) for v in points[int(i * step)*6:int(i * step)*6+6]]
    header = f"ply\nformat binary_little_endian 1.0\nelement vertex {len(points)//6}\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n"
    with path.open("wb") as f:
        f.write(header.encode())
        for i in range(0, len(points), 6):
            f.write(struct.pack("<fffBBB", *points[i:i+3], *(max(0, min(255, round(c))) for c in points[i+3:i+6])))


def pack_splats(path):
    """Brush float PLY -> 32-byte records: xyz, linear scales, RGBA, quaternion wxyz.

    Preserve the PLY's coordinate frame. Nerfstudio input remains Z up in Brush's native
    exports despite its generic 'Vertical axis: y' comment; no unverified axis swap here.
    """
    with Path(path).open("rb") as f:
        header = bytearray()
        while not header.endswith(b"end_header\n"):
            line = f.readline()
            if not line or len(header) > 65536:
                raise ValueError("invalid PLY header")
            header.extend(line)
        lines = header.decode("ascii").splitlines()
        if "format binary_little_endian 1.0" not in lines:
            raise ValueError("expected little-endian binary PLY")
        count = next(int(l.split()[-1]) for l in lines if l.startswith("element vertex "))
        props = [l.split() for l in lines if l.startswith("property ")]
        if not 0 < count <= 200000 or any(p[1] != "float" for p in props):
            raise ValueError("unexpected PLY layout or splat count")
        names = [p[2] for p in props]
        required = ["x", "y", "z", *[f"scale_{i}" for i in range(3)], *[f"rot_{i}" for i in range(4)], *[f"f_dc_{i}" for i in range(3)], "opacity"]
        ix = {n: names.index(n) for n in required}
        record = struct.Struct("<" + "f" * len(names))
        out = bytearray(count * 32)
        for j in range(count):
            row = f.read(record.size)
            if len(row) != record.size:
                raise ValueError("truncated PLY")
            v = record.unpack(row)
            if not all(math.isfinite(x) for x in v):
                raise ValueError("non-finite Gaussian")
            xyz = [v[ix[n]] for n in ("x", "y", "z")]
            scales = [math.exp(max(-20, min(8, v[ix[f"scale_{i}"]]))) for i in range(3)]
            rgb = [max(0, min(255, round((.5 + .28209479177387814 * v[ix[f"f_dc_{i}"]]) * 255))) for i in range(3)]
            alpha = round(255 / (1 + math.exp(-max(-40, min(40, v[ix["opacity"]])))))
            q = [v[ix[f"rot_{i}"]] for i in range(4)]
            norm = math.sqrt(sum(x*x for x in q)) or 1
            quat = [max(0, min(255, round(x / norm * 127 + 128))) for x in q]
            struct.pack_into("<6f8B", out, j * 32, *xyz, *scales, *rgb, alpha, *quat)
    return bytes(out), count


def seed_unseen(source, destination, points, maximum):
    """Add range/floor seeds in newly observed cells when warm-starting a growing map.

    Keep trained Gaussians; if the cap is full, retire a small number of the lowest-opacity
    ones to make room. New seeds are modest (2 cm), translucent, and refined by Brush.
    """
    raw = Path(source).read_bytes()
    end = raw.index(b"end_header\n") + len(b"end_header\n")
    header = raw[:end].decode('ascii')
    count = int(re.search(r"element vertex (\d+)", header)[1])
    names = [line.split()[2] for line in header.splitlines() if line.startswith('property float ')]
    size = len(names) * 4
    if len(raw) - end != count * size:
        raise ValueError('unexpected checkpoint layout')
    rows = list(struct.iter_unpack('<' + 'f' * len(names), raw[end:]))
    ix = {name: i for i, name in enumerate(names)}
    cell = lambda p: tuple(math.floor(x / .1) for x in p)
    occupied = {cell([row[ix[n]] for n in ('x', 'y', 'z')]) for row in rows}
    seeds = []
    budget = min(2000, max(1, maximum // 20))
    for i in range(0, len(points), 6):
        p, colour = points[i:i+3], points[i+3:i+6]
        key = cell(p)
        if key in occupied:
            continue
        occupied.add(key)
        row = [0.] * len(names)
        for j, name in enumerate(('x', 'y', 'z')):
            row[ix[name]] = p[j]
            row[ix[f'scale_{j}']] = math.log(.02)
            row[ix[f'f_dc_{j}']] = (max(0, min(255, colour[j])) / 255 - .5) / .28209479177387814
        row[ix['rot_0']] = 1
        row[ix['opacity']] = -2.197224577  # 10% opacity
        seeds.append(row)
        if len(seeds) >= budget:
            break
    remove = max(0, len(rows) + len(seeds) - maximum)
    if remove:
        drop = set(sorted(range(len(rows)), key=lambda i: rows[i][ix['opacity']])[:remove])
        rows = [row for i, row in enumerate(rows) if i not in drop]
    header = re.sub(r'element vertex \d+', f'element vertex {len(rows)+len(seeds)}', header)
    pack = struct.Struct('<' + 'f' * len(names))
    with Path(destination).open('wb') as f:
        f.write(header.encode('ascii'))
        for row in rows + seeds:
            f.write(pack.pack(*row))
    return len(seeds)


class LiveSplats:
    def __init__(self, root, brush, steps=400, max_splats=100000):
        self.root, self.brush = Path(root), str(Path(brush).resolve())
        self.steps, self.max_splats = steps, max_splats
        self.session = None
        self.task = None
        self.process = None
        self.version = 0
        self.model = None
        self.epoch = 0
        self.update = None
        self.revision = 0
        self.trained_revision = 0
        self.phase, self.error = "idle", None
        self.count, self.batches = 0, 0
        self.checkpoint, self.checkpoint_epoch, self.total = None, -1, 0
        self.anchor_basis = []
        self.paused = False

    async def close(self):
        if self.task:
            self.task.cancel()
            await asyncio.gather(self.task, return_exceptions=True)
            self.task = None

    async def new_session(self):
        await self.close()
        self.session = uuid.uuid4().hex
        self.directory = self.root / self.session
        (self.directory / "images").mkdir(parents=True)
        self.model, self.update = None, None
        self.checkpoint, self.checkpoint_epoch, self.total = None, -1, 0
        self.anchor_basis = []
        self.paused = False
        self.revision = self.trained_revision = self.version = self.epoch = self.count = self.batches = 0
        self.phase, self.error = "waiting for keyframes", None
        return {"session": self.session}

    def status(self):
        return {"enabled": True, "session": self.session, "phase": self.phase, "error": self.error,
                "version": self.version, "epoch": self.epoch, "splats": self.count,
                "revision": self.revision, "trainedRevision": self.trained_revision, "batches": self.batches,
                "frames": len(self.update["transforms"]["frames"]) if self.update else 0,
                "model": f"/api/splat/{self.session}/model?version={self.version}&epoch={self.epoch}" if self.model else None}

    async def request(self, method, route, body):
        """Returns (HTTP status, content type, bytes). All routes are same-origin only."""
        def reply(value, code=200):
            return code, "application/json", json.dumps(value).encode()
        if method == "GET" and route == ["status"]:
            return reply(self.status())
        if method == "POST" and route == ["session"]:
            return reply(await self.new_session())
        if not route or route[0] != self.session:
            return reply({"error": "unknown mapping session"}, 409)
        if method == "POST" and route[1:] == ["pause"]:
            self.paused = True
            await self.close()
            self.phase = "paused"
            return reply(self.status())
        if method == 'POST' and route[1:] == ['resume']:
            self.paused = False
            self.phase = 'ready' if self.model else 'waiting for keyframes'
            return reply(self.status())
        if method == "GET" and route[1:] == ["model"]:
            return (200, "application/octet-stream", self.model) if self.model else reply({"error": "no model yet"}, 404)
        if method == "POST" and len(route) == 3 and route[1] == "image":
            name = "images/" + route[2]
            if not IMAGE.fullmatch(name) or not body.startswith(b"\xff\xd8") or not body.endswith(b"\xff\xd9"):
                raise ValueError("expected a JPEG keyframe")
            path = self.directory / name
            if not path.exists() and len(list((self.directory / "images").iterdir())) >= MAX_IMAGES:
                return reply({"error": "session keyframe limit reached; start a new map"}, 413)
            if path.exists():
                return reply({"ok": True})  # immutable names within one session
            # Brush 0.3 reads exactly 16,387 bytes to inspect each JPEG header.
            path.write_bytes(body + b"\0" * max(0, 16387 - len(body)))
            return reply({"ok": True})
        if method == "POST" and route[1:] == ["update"]:
            if self.paused:
                return reply({'error': 'mapping is paused'}, 409)
            clean = validate_update(json.loads(body))
            missing = [f["file_path"] for f in clean["transforms"]["frames"] if not (self.directory / f["file_path"]).is_file()]
            if missing:
                return reply({"error": "upload images before poses", "missing": missing}, 409)
            if self.update and anchors_moved(self.anchor_basis, clean["anchors"]):
                self.epoch += 1
                self.model = None  # never show geometry at poses known to be stale
                self.count = 0
                self.anchor_basis = clean['anchors']
            elif not self.anchor_basis:
                self.anchor_basis = clean['anchors']
            elif len(clean['anchors']) > len(self.anchor_basis):
                self.anchor_basis = self.anchor_basis + clean['anchors'][len(self.anchor_basis):]
            self.update = clean
            self.revision += 1
            self.error = None
            if not self.task or self.task.done():
                self.task = asyncio.create_task(self.train())
            return reply(self.status())
        return reply({"error": "unknown splat route"}, 404)

    async def train(self):
        checkpoint, checkpoint_epoch, total = self.checkpoint, self.checkpoint_epoch, self.total
        try:
            while self.update and (self.revision != self.trained_revision or total < 4000):
                # Coalesce incoming capture updates, then freeze a complete dataset per batch.
                await asyncio.sleep(.5)
                update, revision, epoch = self.update, self.revision, self.epoch
                if len(update["transforms"]["frames"]) < 3:
                    self.phase = "waiting for at least 3 keyframes"
                    return
                batch = self.directory / "batch"
                batch.mkdir(exist_ok=True)
                images = batch / "images"
                images.mkdir(exist_ok=True)
                for p in images.iterdir():
                    p.unlink()
                for frame in update["transforms"]["frames"]:
                    shutil.copyfile(self.directory / frame["file_path"], batch / frame["file_path"])
                (batch / "transforms.json").write_text(json.dumps(update["transforms"]), encoding="utf-8")
                if checkpoint and checkpoint_epoch == epoch:
                    await finish_thread(seed_unseen, checkpoint, batch / "points3D.ply",
                                            update['measured'] + update['floor'], self.max_splats)
                else:
                    total = 0
                    if update["measured"] or update["floor"]:
                        write_cloud(batch / "points3D.ply", update["measured"], update["floor"], self.max_splats)
                    else:
                        (batch / "points3D.ply").unlink(missing_ok=True)
                self.phase = "training"
                output = self.directory / "output"
                output.mkdir(exist_ok=True)
                # Warm-start from the previous PLY, extending the schedule; optimizer moments reset.
                stop = total + self.steps
                export_name = f'epoch-{epoch}-step-{stop}.ply'
                args = [self.brush, str(batch.resolve()), "--start-iter", str(total), "--total-steps", str(stop),
                        "--growth-stop-iter", str(stop), "--max-splats", str(self.max_splats), "--sh-degree", "0",
                        "--export-every", str(stop), "--export-path", str(output.resolve()), "--export-name", export_name]
                with (self.directory / "training.log").open("ab") as log:
                    self.process = await asyncio.create_subprocess_exec(*args, stdout=log, stderr=log)
                    try:
                        code = await asyncio.wait_for(self.process.wait(), timeout=180)
                    finally:
                        if self.process.returncode is None:
                            self.process.kill()
                            await self.process.wait()
                        self.process = None
                if code != 0:
                    raise RuntimeError(f"Brush exited with code {code}; see {self.directory / 'training.log'}")
                checkpoint = output / export_name
                packed, count = await finish_thread(pack_splats, checkpoint)
                checkpoint_epoch, total = epoch, stop
                self.checkpoint, self.checkpoint_epoch, self.total = checkpoint, epoch, total
                self.trained_revision = revision
                self.batches += 1
                if epoch == self.epoch:
                    self.model, self.count = packed, count
                    self.version += 1  # publish a complete immutable snapshot in one assignment
                self.phase = "ready"
                for old in output.glob('*.ply'):
                    if old != checkpoint:
                        old.unlink(missing_ok=True)
        except asyncio.CancelledError:
            raise
        except Exception as e:
            self.phase, self.error = "error", str(e)
