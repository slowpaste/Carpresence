#!/usr/bin/env python3
"""
Teleplisence internet relay (runs on the rack behind the Cloudflare Tunnel, e.g. glub.plub.club).

The truck's phone sits behind home NAT or 4G, so nothing can connect *to* it. Instead the phone app
logs in here and keeps one outbound WebSocket (/uplink). Operators log in with a browser, get the
cockpit (the same public/ files), and their /ws?role=operator socket is relayed over that uplink.

  operator browser ──wss /ws──▶ relay ◀──wss /uplink── phone app (Hub: BLE, camera, IMU, brain)

Uplink protocol (one socket carries every operator):
  relay → phone  text  {"t":"join","id":N} | {"t":"leave","id":N} | {"t":"msg","id":N,"m":"<operator JSON>"}
  phone → relay  text  {"to":0|N,"m":"<JSON for operators>"}          (0 = every operator,
                                                                       -1 = status heartbeat for /api/status only)
                 binary 4-byte big-endian `to` + payload (JPEG frame / brain map)

Auth: users and PBKDF2 password hashes in /data/users.json (manage with `relay.py user add NAME`).
Browsers get an HttpOnly signed session cookie from /login; the phone app gets a bearer token from
POST /api/login. Every page, API and socket requires one of them.

Scan to drive (no user): the phone asks for a one-time pairing code over its uplink and shows it as a
QR code to https://host/pair#k=CODE. Scanning trades the code (single use, 90 s) for a 2-hour guest
session. "Sign out guests" on the phone bumps the guest epoch, which ends every guest session.
  phone → relay  {"t":"pair_new"} | {"t":"guests_signout"}
  relay → phone  {"t":"pair","code":C,"ttl":S} | {"t":"pair_used"}

Zero dependencies (Python 3.10+ standard library), like server.py.
"""

import argparse
import asyncio
import base64
import getpass
import gzip
import hashlib
import hmac
import html
import json
import math
import mimetypes
import os
import secrets
import struct
import sys
import time
from pathlib import Path
from urllib.parse import parse_qs, urlparse

PUBLIC_DIR = Path(os.environ.get("RELAY_PUBLIC", Path(__file__).resolve().parent.parent / "public"))
DATA_DIR = Path(os.environ.get("RELAY_DATA", "/data"))
USERS_FILE = DATA_DIR / "users.json"
SECRET_FILE = DATA_DIR / "secret.key"
BROWSER_SESSION_S = 7 * 24 * 3600
GUEST_SESSION_S = 2 * 3600              # "scan to drive" sessions from the truck's QR code
PAIR_CODE_S = 90                        # the phone shows a new code every 60 s; a little grace
GUEST_EPOCH_FILE = DATA_DIR / "guest_epoch"
TURN_FILE = DATA_DIR / "turn.json"   # Cloudflare Realtime TURN key: {"keyId", "token"} (relay.py turn set)
TURN_TTL_S = 24 * 3600
DEVICE_SESSION_S = 365 * 24 * 3600
MAX_OPERATOR_BUFFER = 2 * 1024 * 1024   # drop video/map for an operator whose link is this far behind
MAX_UPLINK_BUFFER = 1 * 1024 * 1024

# Simulator sharing (public/js/sim-share.js): while the phone is offline, a cockpit running the
# simulator publishes it like a truck and VR viewers (vr.html) send it goals and driving. Passed
# only between operator sessions of the same user; text limited to these message types.
SIM_SHARE_TYPES = (b'"brain_state"', b'"brain_model"', b'"brain_event"', b'"brain_cmd"', b'"control"', b'"honk"', b'"sim_watch"')
MAX_SIM_BINARY = 2 * 1024 * 1024
PBKDF2_ITERS = 240_000


class StreamStore:
    """Sensor stream for the server mapper (mapper/ on the NAS): everything a truck - or a cockpit
    running the simulator - sends as {"type":"map_feed","m":[hub messages...]} is appended, one JSON
    line per message in RunRecorder's run-log format ({"t": wall ms, "m": message}), to

        <root>/<source>/<session>/events-<n>.jsonl

    A source is "truck" or "sim-<user>", so simulator data never ends up in the truck's map. A new
    session starts when the sender says so (its `session` changes: a reconnect, a restarted cockpit)
    or after GAP_S without data; files roll over every CHUNK_S. The mapper only reads. Old simulator
    sessions are deleted after SIM_KEEP_S."""

    TYPES = {"lidar", "imu", "ble_telemetry", "brain_state", "phone_status", "feed_meta"}
    GAP_S = 30
    CHUNK_S = 300
    SIM_KEEP_S = 7 * 24 * 3600
    MAX_BATCH = 400
    MAX_LINE = 64 * 1024

    def __init__(self, root: Path):
        self.root = Path(root)
        self.open: dict[str, dict] = {}
        self.last_prune = 0.0

    def write(self, source: str, session: str, msgs, now: float | None = None) -> int:
        now = time.time() if now is None else now
        if not isinstance(msgs, list) or not source.replace("-", "").replace("_", "").isalnum():
            return 0
        st = self.open.get(source)
        if st is None or st["hint"] != session or now - st["last"] > self.GAP_S:
            self.close(source)
            name = time.strftime("%Y%m%d-%H%M%S", time.localtime(now))
            d = self.root / source / name
            k = 1
            while d.exists():
                k += 1
                d = self.root / source / f"{name}-{k}"
            d.mkdir(parents=True)
            st = self.open[source] = {"hint": session, "dir": d, "n": 0, "fh": None, "chunk": 0.0, "last": now}
        if st["fh"] is None or now - st["chunk"] > self.CHUNK_S:
            if st["fh"]:
                st["fh"].close()
            st["n"] += 1
            st["fh"] = open(st["dir"] / f"events-{st['n']:04d}.jsonl", "a", encoding="utf-8")
            st["chunk"] = now
        st["last"] = now
        wrote = 0
        t_ms = int(now * 1000)
        for m in msgs[: self.MAX_BATCH]:
            if not isinstance(m, dict) or m.get("type") not in self.TYPES:
                continue
            line = json.dumps({"t": t_ms, "m": m}, separators=(",", ":"))
            if len(line) <= self.MAX_LINE:
                st["fh"].write(line + "\n")
                wrote += 1
        st["fh"].flush()
        if now - self.last_prune > 3600:
            self.prune(now)
        return wrote

    def close(self, source: str):
        st = self.open.pop(source, None)
        if st and st["fh"]:
            st["fh"].close()

    def close_idle(self, now: float | None = None):
        now = time.time() if now is None else now
        for source in [s for s, st in self.open.items() if now - st["last"] > self.GAP_S]:
            self.close(source)

    def prune(self, now: float):
        self.last_prune = now
        for src in self.root.glob("sim-*"):
            for sess in src.iterdir():
                if sess.is_dir() and all(now - f.stat().st_mtime > self.SIM_KEEP_S for f in sess.iterdir()):
                    for f in sess.iterdir():
                        f.unlink()
                    sess.rmdir()

    def handle(self, source: str, payload: bytes) -> int:
        """A map_feed message from a sender allowed to feed `source`."""
        try:
            obj = json.loads(payload)
        except ValueError:
            return 0
        return self.write(source, str(obj.get("session", ""))[:80], obj.get("m"))


class SplatStore:
    """Gaussian splats (or other 3D scans) loaded in the cockpit, kept for every device that logs in.

    The cockpit reads the file (Spirula Studio / 3DGS .ply, .splat, .spz) itself and uploads a compact
    copy - positions and colours, at most a few hundred thousand points (public/js/splat-file.js,
    starts with b"CPS1") - never the original. Next to it the last alignment found against a map, so
    another device starts from it (and checks it against its own map).

        GET  /api/splats                 list
        POST /api/splats?name=...        upload (body: the compact copy) -> its entry
        GET  /api/splats/<id>            the compact copy
        POST /api/splats/<id>/align      {"T": [12 numbers], "quality", "accepted", "provisional"} the
                                         alignment last found (provisional: a best guess in use, not
                                         confident; accepted: a person confirmed one, from before)
        POST /api/splats/<id>/delete
        POST /api/splats/<id>/gaussians  the full Gaussians for the photographic view (b"GSP1": position,
        GET  /api/splats/<id>/gaussians  size, rotation, colour, opacity; public/js/splat-gauss.js)
        POST /api/splats/<id>/sh         their view-dependent colour (b"GSH1", spherical harmonics, up to
        GET  /api/splats/<id>/sh         96 MB: a larger limit than the rest, under Cloudflare's 100 MB)
    """

    MAX_BYTES = 48 * 1024 * 1024
    MAX_SH_BYTES = 96 * 1024 * 1024

    @classmethod
    def upload_cap(cls, path: str) -> int:
        """Largest body a logged-in user may POST to this path (0: not a splat upload)."""
        if path == "/api/splats" or (path.startswith("/api/splats/") and path.endswith("/gaussians")):
            return cls.MAX_BYTES
        if path.startswith("/api/splats/") and path.endswith("/sh"):
            return cls.MAX_SH_BYTES
        return 0
    MAX_COUNT = 40
    MAX_ALIGN = 16384

    def __init__(self, root: Path):
        self.root = root

    def _meta(self, sid: str):
        try:
            return json.loads((self.root / f"{sid}.json").read_text())
        except (OSError, ValueError):
            return None

    @staticmethod
    def _valid_id(sid: str) -> bool:
        return 0 < len(sid) <= 40 and all(c.isalnum() or c == "-" for c in sid)

    def list(self):
        if not self.root.is_dir():
            return []
        out = [m for m in (self._meta(p.stem) for p in self.root.glob("*.json")) if m]
        return sorted(out, key=lambda m: m.get("created", 0), reverse=True)

    def http(self, method: str, path: str, query: dict, body: bytes, who: dict):
        """(status, content type, body) for /api/splats..., or None for any other path."""
        def js(status, obj):
            return status, "application/json", json.dumps(obj).encode()
        if path == "/api/splats":
            if method == "GET":
                return js("200 OK", self.list())
            if method != "POST":
                return js("405 Method Not Allowed", {"error": "GET or POST"})
            if who.get("kind") != "browser":
                return js("403 Forbidden", {"error": "log in with a user to load splats"})
            if not body.startswith(b"CPS1") or len(body) > self.MAX_BYTES:
                return js("400 Bad Request", {"error": "not a compact splat (the cockpit converts the file before upload)"})
            if len(self.list()) >= self.MAX_COUNT:
                return js("409 Conflict", {"error": f"{self.MAX_COUNT} splats stored already: delete one first"})
            name = str((query.get("name") or ["splat"])[0])[:120] or "splat"
            sid = time.strftime("%Y%m%d-%H%M%S") + "-" + secrets.token_hex(3)
            self.root.mkdir(parents=True, exist_ok=True)
            tmp = self.root / f"{sid}.tmp"
            tmp.write_bytes(body)
            tmp.replace(self.root / f"{sid}.cps")
            n = struct.unpack_from("<I", body, 8)[0] if len(body) >= 12 else 0
            meta = {"id": sid, "name": name, "user": who.get("user"), "created": int(time.time() * 1000),
                    "points": n, "bytes": len(body), "align": None}
            (self.root / f"{sid}.json").write_text(json.dumps(meta))
            print(f"[relay] splat {sid} ({name}, {n} points) uploaded by {who.get('user')}", flush=True)
            return js("200 OK", meta)
        parts = path.split("/")          # ['', 'api', 'splats', id, (action)]
        if len(parts) < 4 or not self._valid_id(parts[3]):
            return js("404 Not Found", {"error": "no such splat"})
        sid = parts[3]
        meta = self._meta(sid)
        if not meta:
            return js("404 Not Found", {"error": "no such splat"})
        action = parts[4] if len(parts) > 4 else ""
        if method == "GET" and action in ("", "gaussians", "sh"):
            try:
                return "200 OK", "application/octet-stream", (self.root / f"{sid}.{ {'': 'cps', 'gaussians': 'gsp', 'sh': 'gsh'}[action] }").read_bytes()
            except OSError:
                return js("404 Not Found", {"error": "file missing"})
        if action == "gaussians" and method == "POST":
            if who.get("kind") != "browser":
                return js("403 Forbidden", {"error": "log in with a user to load splats"})
            if not body.startswith(b"GSP1") or len(body) > self.MAX_BYTES:
                return js("400 Bad Request", {"error": "not a Gaussian set (the cockpit converts the file before upload)"})
            tmp = self.root / f"{sid}.gtmp"
            tmp.write_bytes(body)
            tmp.replace(self.root / f"{sid}.gsp")
            meta["gaussians"] = {"n": struct.unpack_from("<I", body, 8)[0] if len(body) >= 12 else 0, "bytes": len(body)}
            (self.root / f"{sid}.json").write_text(json.dumps(meta))
            print(f"[relay] splat {sid}: {meta['gaussians']['n']} Gaussians uploaded by {who.get('user')}", flush=True)
            return js("200 OK", meta)
        if action == "sh" and method == "POST":
            if who.get("kind") != "browser":
                return js("403 Forbidden", {"error": "log in with a user to load splats"})
            if not body.startswith(b"GSH1") or len(body) > self.MAX_SH_BYTES:
                return js("400 Bad Request", {"error": "not a view-dependent colour set (the cockpit converts the file before upload)"})
            tmp = self.root / f"{sid}.shtmp"
            tmp.write_bytes(body)
            tmp.replace(self.root / f"{sid}.gsh")
            n, k = struct.unpack_from("<II", body, 8) if len(body) >= 16 else (0, 0)
            meta["sh"] = {"n": n, "coeffs": k, "bytes": len(body)}
            (self.root / f"{sid}.json").write_text(json.dumps(meta))
            print(f"[relay] splat {sid}: view-dependent colour ({k} coefficients) uploaded by {who.get('user')}", flush=True)
            return js("200 OK", meta)
        if method != "POST":
            return js("405 Method Not Allowed", {"error": "POST"})
        if who.get("kind") not in ("browser", "guest"):
            return js("403 Forbidden", {"error": "not allowed"})
        if action == "align":
            if len(body) > self.MAX_ALIGN:
                return js("400 Bad Request", {"error": "too large"})
            try:
                a = json.loads(body or b"{}")
                T = [float(x) for x in a["T"]]
                assert len(T) == 12 and all(math.isfinite(x) for x in T)
            except Exception:
                return js("400 Bad Request", {"error": "need {\"T\": 12 numbers}"})
            meta["align"] = {"T": T, "quality": a.get("quality"), "accepted": bool(a.get("accepted")),
                             "provisional": bool(a.get("provisional")),
                             "by": who.get("user"), "t": int(time.time() * 1000)}
            (self.root / f"{sid}.json").write_text(json.dumps(meta))
            return js("200 OK", meta)
        if action == "delete":
            if who.get("kind") != "browser":
                return js("403 Forbidden", {"error": "log in with a user to delete splats"})
            for ext in (".cps", ".gsp", ".gsh", ".json"):
                (self.root / f"{sid}{ext}").unlink(missing_ok=True)
            print(f"[relay] splat {sid} deleted by {who.get('user')}", flush=True)
            return js("200 OK", {"deleted": sid})
        return js("404 Not Found", {"error": "unknown action"})


class MapStore:
    """Copies of the truck's lasting map (public/js/lasting-map.js, b"LMP1": its pose graph with
    every keyframe's scan), kept next to the phone's own (lasting-store.js) for backup, for viewing
    from other devices and for the server mapper. The phone's brain sends each save as
    {"type":"lasting_map_chunk", source, id, k, n, size, b64, (k=0: meta, saved)} (the bytes gzip'd) in its stream to
    operators; the relay takes them out (one copy per remote operator arrives) and keeps the last
    MAX_VERSIONS complete ones per source under <root>/<source>/<id>.lmp (+ .json).

        GET /api/maps                    {source: [entries, newest first]}
        GET /api/maps/<source>/<id>      the map's bytes
    """

    MAX_VERSIONS = 10
    MAX_BYTES = 256 * 1024 * 1024
    PARTIAL_S = 600

    def __init__(self, root: Path):
        self.root = Path(root)
        self.partial: dict[tuple, dict] = {}

    @staticmethod
    def _valid(name: str) -> bool:
        return 0 < len(name) <= 60 and all(c.isalnum() or c in "-_" for c in name)

    def chunk(self, obj: dict, now: float | None = None):
        """One chunk; returns the stored entry when it completed a map."""
        now = time.time() if now is None else now
        try:
            source, mid = str(obj["source"]), str(obj["id"])
            k, n, size = int(obj["k"]), int(obj["n"]), int(obj["size"])
            assert self._valid(source) and self._valid(mid) and 0 <= k < n <= 100000 and 0 < size <= self.MAX_BYTES
            data = base64.b64decode(obj["b64"], validate=True)
        except Exception:
            return None
        for key in [key for key, p in self.partial.items() if now - p["t"] > self.PARTIAL_S]:
            del self.partial[key]
        if (self.root / source / f"{mid}.lmp").exists():
            return None                    # already complete (another operator's copy)
        key = (source, mid)
        p = self.partial.get(key)
        if p is None:
            # A newer save of the same source replaces one still arriving
            for other in [o for o in self.partial if o[0] == source]:
                del self.partial[other]
            p = self.partial[key] = {"n": n, "size": size, "parts": {}, "meta": None, "saved": None, "t": now}
        if p["n"] != n or p["size"] != size:
            return None
        p["t"] = now
        p["parts"][k] = data
        if k == 0:
            p["meta"], p["saved"] = obj.get("meta"), obj.get("saved")
        if len(p["parts"]) < n:
            return None
        del self.partial[key]
        body = b"".join(p["parts"][i] for i in range(n))
        if len(body) != size:
            return None
        if body.startswith(b"\x1f\x8b"):          # sent gzip'd (brain.js)
            try:
                body = gzip.decompress(body)
            except Exception:
                return None
            size = len(body)
            if size > self.MAX_BYTES:
                return None
        if not body.startswith(b"LMP1"):
            return None
        d = self.root / source
        d.mkdir(parents=True, exist_ok=True)
        tmp = d / f"{mid}.tmp"
        tmp.write_bytes(body)
        tmp.replace(d / f"{mid}.lmp")
        entry = {"id": mid, "source": source, "bytes": size, "saved": p["saved"], "received": int(now * 1000),
                 "meta": p["meta"] if isinstance(p["meta"], dict) else None}
        (d / f"{mid}.json").write_text(json.dumps(entry))
        for old in self.entries(source)[self.MAX_VERSIONS:]:
            for ext in (".lmp", ".json"):
                (d / f"{old['id']}{ext}").unlink(missing_ok=True)
        print(f"[relay] lasting map {source}/{mid} stored ({size} bytes)", flush=True)
        return entry

    def entries(self, source: str):
        d = self.root / source
        if not self._valid(source) or not d.is_dir():
            return []
        out = []
        for f in d.glob("*.json"):
            try:
                out.append(json.loads(f.read_text()))
            except (OSError, ValueError):
                pass
        return sorted(out, key=lambda e: e.get("received", 0), reverse=True)

    def http(self, method: str, path: str, who: dict):
        """(status, content type, body) for /api/maps..."""
        def js(status, obj):
            return status, "application/json", json.dumps(obj).encode()
        if method != "GET":
            return js("405 Method Not Allowed", {"error": "GET"})
        if who.get("kind") != "browser":
            return js("403 Forbidden", {"error": "log in with a user"})
        parts = path.split("/")            # ['', 'api', 'maps', source, id]
        if len(parts) <= 3 or parts[3] == "":
            srcs = [d.name for d in self.root.iterdir() if d.is_dir()] if self.root.is_dir() else []
            return js("200 OK", {s: self.entries(s) for s in sorted(srcs) if self._valid(s)})
        if len(parts) != 5 or not self._valid(parts[3]) or not self._valid(parts[4]):
            return js("404 Not Found", {"error": "no such map"})
        try:
            return "200 OK", "application/octet-stream", (self.root / parts[3] / f"{parts[4]}.lmp").read_bytes()
        except OSError:
            return js("404 Not Found", {"error": "no such map"})


def is_map_feed(payload: bytes) -> bool:
    head = payload[:48]
    return head.startswith(b'{') and b'"map_feed"' in head and b'"type"' in head

def build_id() -> str:
    """Fingerprint of the cockpit files: changes whenever any of them does."""
    h = hashlib.sha256()
    for f in sorted(PUBLIC_DIR.rglob("*")):
        if f.is_file():
            h.update(str(f.relative_to(PUBLIC_DIR)).encode())
            h.update(f.read_bytes())
    return h.hexdigest()[:12]


BUILD_ID = build_id()

mimetypes.add_type("application/javascript", ".js")
mimetypes.add_type("application/wasm", ".wasm")
mimetypes.add_type("model/gltf-binary", ".glb")


# ----------------------------------------------------------------------------------------------
# Users, passwords, sessions
# ----------------------------------------------------------------------------------------------

def hash_password(password: str) -> str:
    salt = secrets.token_bytes(16)
    dk = hashlib.pbkdf2_hmac("sha256", password.encode(), salt, PBKDF2_ITERS)
    return f"pbkdf2_sha256${PBKDF2_ITERS}${base64.b64encode(salt).decode()}${base64.b64encode(dk).decode()}"


def check_password(password: str, stored: str) -> bool:
    try:
        algo, iters, salt, want = stored.split("$")
        if algo != "pbkdf2_sha256":
            return False
        dk = hashlib.pbkdf2_hmac("sha256", password.encode(), base64.b64decode(salt), int(iters))
        return hmac.compare_digest(dk, base64.b64decode(want))
    except Exception:
        return False


def load_users() -> dict:
    try:
        return json.loads(USERS_FILE.read_text())
    except FileNotFoundError:
        return {}


def save_users(users: dict):
    DATA_DIR.mkdir(parents=True, exist_ok=True)
    tmp = USERS_FILE.with_suffix(".tmp")
    tmp.write_text(json.dumps(users, indent=1))
    os.chmod(tmp, 0o600)
    tmp.replace(USERS_FILE)


def load_secret() -> bytes:
    DATA_DIR.mkdir(parents=True, exist_ok=True)
    if not SECRET_FILE.exists():
        SECRET_FILE.write_bytes(secrets.token_bytes(32))
        os.chmod(SECRET_FILE, 0o600)
    return SECRET_FILE.read_bytes()


class Sessions:
    """Stateless signed tokens: base64(user|kind|expiry|pwgen).hmac. Changing a user's password
    (or removing the user) invalidates their tokens, because `pwgen` is part of the signed data."""

    def __init__(self, secret: bytes):
        self.secret = secret
        try:
            self.guest_epoch = GUEST_EPOCH_FILE.read_text().strip() or "0"
        except FileNotFoundError:
            self.guest_epoch = "0"

    def signout_guests(self):
        self.guest_epoch = secrets.token_hex(4)
        DATA_DIR.mkdir(parents=True, exist_ok=True)
        GUEST_EPOCH_FILE.write_text(self.guest_epoch)

    def issue_guest(self) -> str:
        body = f"guest-{secrets.token_hex(3)}|guest|{int(time.time()) + GUEST_SESSION_S}|{self.guest_epoch}"
        b = base64.urlsafe_b64encode(body.encode()).decode().rstrip("=")
        return f"{b}.{hmac.new(self.secret, b.encode(), hashlib.sha256).hexdigest()[:40]}"

    @staticmethod
    def _pwgen(users: dict, user: str) -> str:
        return hashlib.sha256(users.get(user, "").encode()).hexdigest()[:12]

    def issue(self, user: str, kind: str, ttl: int) -> str:
        users = load_users()
        body = f"{user}|{kind}|{int(time.time()) + ttl}|{self._pwgen(users, user)}"
        b = base64.urlsafe_b64encode(body.encode()).decode().rstrip("=")
        sig = hmac.new(self.secret, b.encode(), hashlib.sha256).hexdigest()[:40]
        return f"{b}.{sig}"

    def verify(self, token: str):
        try:
            b, sig = token.split(".", 1)
            want = hmac.new(self.secret, b.encode(), hashlib.sha256).hexdigest()[:40]
            if not hmac.compare_digest(sig, want):
                return None
            user, kind, exp, pwgen = base64.urlsafe_b64decode(b + "=" * (-len(b) % 4)).decode().split("|")
            if kind == "guest":
                if int(exp) < time.time() or pwgen != self.guest_epoch:
                    return None
                return {"user": user, "kind": kind}
            users = load_users()
            if int(exp) < time.time() or user not in users or pwgen != self._pwgen(users, user):
                return None
            return {"user": user, "kind": kind}
        except Exception:
            return None


class LoginLimiter:
    """At most 10 failed logins per client address per 10 minutes."""

    def __init__(self):
        self.fails: dict[str, list[float]] = {}

    def blocked(self, ip: str) -> bool:
        now = time.time()
        recent = [t for t in self.fails.get(ip, []) if now - t < 600]
        self.fails[ip] = recent
        return len(recent) >= 10

    def fail(self, ip: str):
        self.fails.setdefault(ip, []).append(time.time())


# ----------------------------------------------------------------------------------------------
# WebSocket plumbing
# ----------------------------------------------------------------------------------------------

def ws_frame(opcode: int, payload: bytes) -> bytes:
    header = bytearray([0x80 | (opcode & 0x0F)])
    n = len(payload)
    if n < 126:
        header.append(n)
    elif n < 65536:
        header.append(126)
        header.extend(struct.pack("!H", n))
    else:
        header.append(127)
        header.extend(struct.pack("!Q", n))
    return bytes(header) + payload


async def ws_read(reader: asyncio.StreamReader):
    """Returns (opcode, payload); reassembles fragmented messages."""
    chunks, first_op = [], None
    while True:
        b0, b1 = await reader.readexactly(2)
        op, fin, masked, n = b0 & 0x0F, b0 & 0x80, b1 & 0x80, b1 & 0x7F
        if n == 126:
            n = struct.unpack("!H", await reader.readexactly(2))[0]
        elif n == 127:
            n = struct.unpack("!Q", await reader.readexactly(8))[0]
        if n > 8 * 1024 * 1024:
            raise ValueError("frame too large")
        mask = await reader.readexactly(4) if masked else b""
        data = bytearray(await reader.readexactly(n))
        if masked:
            for i in range(n):
                data[i] ^= mask[i % 4]
        if op >= 0x8:            # control frames are never fragmented
            return op, bytes(data)
        if op != 0:
            first_op = op
        chunks.append(bytes(data))
        if fin:
            return first_op, b"".join(chunks)


def ws_accept(key: str) -> str:
    return base64.b64encode(hashlib.sha1((key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").encode()).digest()).decode()


class Peer:
    """One WebSocket connection with a write lock and a backlog check."""

    def __init__(self, writer: asyncio.StreamWriter, limit: int):
        self.writer = writer
        self.limit = limit
        self.closed = False

    def backlog(self) -> int:
        t = self.writer.transport
        return t.get_write_buffer_size() if t else 0

    def send(self, opcode: int, payload: bytes, droppable: bool = False):
        if self.closed:
            return
        if droppable and self.backlog() > self.limit:
            return  # slow link: skip this video frame / map; the next one replaces it
        try:
            self.writer.write(ws_frame(opcode, payload))
        except Exception:
            self.closed = True


# ----------------------------------------------------------------------------------------------
# Relay hub
# ----------------------------------------------------------------------------------------------

class Relay:
    def __init__(self):
        self.operators: dict[int, Peer] = {}
        self.op_users: dict[int, str] = {}
        self.phone: Peer | None = None
        self.phone_user: str | None = None
        self.phone_since = 0.0
        self.next_id = 1
        self.last_status: dict | None = None
        self.op_kinds: dict[int, str] = {}
        self.pair_codes: dict[str, float] = {}   # code → expiry
        self.sessions = None                     # set by Server (guest sign-out)
        self.maps: MapStore | None = None        # set by Server (the lasting map's copies)

    # --- scan-to-drive pairing ---
    def new_pair_code(self):
        now = time.time()
        self.pair_codes = {c: e for c, e in self.pair_codes.items() if e > now}
        while len(self.pair_codes) >= 3:          # current + the one still on screen + spare
            self.pair_codes.pop(min(self.pair_codes, key=self.pair_codes.get))
        code = secrets.token_urlsafe(16)
        self.pair_codes[code] = now + PAIR_CODE_S
        self.to_phone({"t": "pair", "code": code, "ttl": PAIR_CODE_S})

    def redeem_pair_code(self, code: str) -> bool:
        exp = self.pair_codes.pop(code, None) if isinstance(code, str) else None
        if exp is None or exp < time.time() or self.phone is None:
            return False
        self.to_phone({"t": "pair_used"})         # phone shows a fresh code straight away
        return True

    def signout_guests(self):
        if self.sessions:
            self.sessions.signout_guests()
        self.pair_codes.clear()
        for oid, kind in list(self.op_kinds.items()):
            if kind == "guest" and oid in self.operators:
                p = self.operators[oid]
                p.closed = True
                try:
                    p.writer.close()
                except Exception:
                    pass
        print("[relay] all guest sessions signed out", flush=True)

    def status(self) -> dict:
        """The phone's own status while it is online. While it is offline there is no `ble` key, so
        the cockpit opens in (or falls back to) simulator mode on the same link."""
        s = dict(self.last_status or {}) if self.phone else {}
        s["relay"] = {
            "phoneOnline": self.phone is not None,
            "phoneUser": self.phone_user,
            "operators": len(self.operators),
            "guests": sum(1 for k in self.op_kinds.values() if k == "guest"),
        }
        return s

    def sim_share(self, oid: int, opcode: int, payload: bytes):
        """Phone offline: pass a simulator-share message to the sender's other sessions."""
        if self.phone or oid not in self.operators:
            return
        if opcode == 0x1:
            head = payload[:40]
            if not (head.startswith(b'{"type":') and any(t in head for t in SIM_SHARE_TYPES)):
                return
        elif len(payload) > MAX_SIM_BINARY:
            return
        user = self.op_users.get(oid)
        for other, peer in list(self.operators.items()):
            if other != oid and self.op_users.get(other) == user:
                peer.send(opcode, payload, droppable=opcode == 0x2)

    def to_phone(self, obj: dict):
        if self.phone:
            self.phone.send(0x1, json.dumps(obj, separators=(",", ":")).encode())

    def add_operator(self, peer: Peer, user: str, kind: str = "browser") -> int:
        oid = self.next_id
        self.next_id += 1
        self.operators[oid] = peer
        self.op_users[oid] = user
        self.op_kinds[oid] = kind
        self.to_phone({"t": "join", "id": oid})
        return oid

    def remove_operator(self, oid: int):
        self.operators.pop(oid, None)
        self.op_users.pop(oid, None)
        self.op_kinds.pop(oid, None)
        self.to_phone({"t": "leave", "id": oid})

    def set_phone(self, peer: Peer, user: str):
        if self.phone:
            self.phone.closed = True
            try:
                self.phone.writer.close()   # a newer phone session replaces the old one
            except Exception:
                pass
        self.phone, self.phone_user, self.phone_since = peer, user, time.time()
        for oid in self.operators:
            self.to_phone({"t": "join", "id": oid})

    def drop_phone(self, peer: Peer):
        if self.phone is peer:
            self.phone = None
            self.phone_user = None
            self.last_status = None
            self.pair_codes.clear()                # codes on a screen that is gone stop working
            note = json.dumps({"type": "phone_status", "data": self.status()}).encode()
            for p in self.operators.values():
                p.send(0x1, note)

    def from_phone_text(self, payload: bytes):
        try:
            env = json.loads(payload)
            if env.get("t") == "pair_new":
                self.new_pair_code()
                return
            if env.get("t") == "guests_signout":
                self.signout_guests()
                return
            to, m = int(env.get("to", 0)), env["m"]
        except Exception:
            return
        if '"lasting_map_chunk"' in m[:40]:
            # The truck's lasting map going to the relay's copy (MapStore): kept, not forwarded
            if self.maps is not None:
                try:
                    self.maps.chunk(json.loads(m))
                except Exception:
                    pass
            return
        if '"phone_status"' in m[:40]:
            try:
                self.last_status = json.loads(m).get("data")
            except Exception:
                pass
        if to < 0:
            return
        data = m.encode()
        targets = self.operators.values() if to == 0 else [self.operators[to]] if to in self.operators else []
        droppable = '"imu"' in m[:20]
        for p in targets:
            p.send(0x1, data, droppable=droppable)

    def from_phone_binary(self, payload: bytes):
        if len(payload) < 4:
            return
        to = struct.unpack("!I", payload[:4])[0]
        data = payload[4:]
        targets = self.operators.values() if to == 0 else [self.operators[to]] if to in self.operators else []
        for p in targets:
            p.send(0x2, data, droppable=True)


# ----------------------------------------------------------------------------------------------
# AI agents: an MCP endpoint (/mcp) to drive the truck by goals
# ----------------------------------------------------------------------------------------------
#
# An agent gets its own token (`relay.py agent add NAME`), good only for /mcp: it can't open the
# cockpit, the operator socket or the phone uplink. While it is calling tools the relay holds a
# virtual operator connection for it, so the phone's brain sees an operator (it only drives on
# its own while one is connected) and sends the agent its state, camera and map. Tools are
# goal-level (the brain drives the closed loop): status, camera frame, map (image or JSON),
# go to a point, stop, wait for arrival, honk. Safety: people win (motion is refused while a
# person drives, holds E-STOP or recently set a goal), crawl speed, a rate limit, and a dead-man
# rule: no tool call for AGENT_IDLE_S and the relay cancels the agent's goal and disconnects it.

AGENT_PREFIX = "agent:"                         # users.json key of an agent (no password login)
AGENTS_FILE = DATA_DIR / "agents.json"          # {"enabled": bool}: AI mode, switched in the cockpit
AGENT_SESSION_DAYS = 90
AGENT_IDLE_S = float(os.environ.get("RELAY_AGENT_IDLE_S", "15"))
AGENT_RATE = (6, 10.0)                          # at most 6 motion commands per 10 s
HUMAN_PRIORITY_S = 5.0                          # a person's stick / E-STOP blocks agent motion this long
GOAL_SETTLE_S = 0.5                             # relay → phone → brain → relay, with margin
HUMAN_GOAL_S = 60.0                             # and a person's own goal, while it is still running
AGENT_MOODS = ["neutral", "happy", "excited", "curious", "thinking", "surprised", "sad", "confused", "sleepy"]
AGENT_TALK_RATE = (8, 30.0)                     # at most 8 say / think / listen per 30 s
MCP_VERSIONS = ("2025-06-18", "2025-03-26", "2024-11-05")
MAP_RES_M, MAP_HALF_M = 0.05, 8.0               # vslam.js GRID_RES_M / MAP_HALF_M
MAP_MAGICS = (0x3150414D, 0x3250414D)           # 'MAP1', 'MAP2' (brain-link.js encodeBrainMap)


def decode_brain_map(buf: bytes):
    """Occupancy grid from the brain's MAP1/MAP2 message: header, int8 log-odds ×20, int16 max height mm."""
    if len(buf) < 68:
        return None
    magic, version = struct.unpack_from("<II", buf, 0)
    if magic not in MAP_MAGICS:
        return None
    ox, oy = struct.unpack_from("<ff", buf, 8)
    gx0, gy0, w, h = struct.unpack_from("<IIII", buf, 16)
    if w * h == 0 or len(buf) < 68 + w * h * 3:
        return None
    lo = struct.unpack_from(f"<{w * h}b", buf, 68)
    hmm = struct.unpack_from(f"<{w * h}h", buf, 68 + w * h)
    # Centre of cell (gx0, gy0) in world metres
    x0 = ox - MAP_HALF_M + (gx0 + 0.5) * MAP_RES_M
    y0 = oy - MAP_HALF_M + (gy0 + 0.5) * MAP_RES_M
    return {"version": version, "w": w, "h": h, "x0": x0, "y0": y0, "lo": lo, "hmm": hmm}


def cell_state(lo: int) -> int:
    """0 unknown, 1 free, 2 occupied (vslam: log-odds > 0.75 is an obstacle; ×20 on the wire)."""
    return 2 if lo > 15 else 1 if lo < 0 else 0


def png_rgb(w: int, h: int, rows) -> bytes:
    """Minimal PNG (8-bit RGB) from rows of bytes, standard library only."""
    import zlib

    def chunk(t, d):
        return struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d) & 0xFFFFFFFF)
    raw = b"".join(b"\x00" + bytes(r) for r in rows)
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b""))


class AgentPeer:
    """Stands in for an operator's WebSocket: keeps the newest of what the phone sends."""

    def __init__(self):
        self.closed = False
        self.state = None            # brain_state data
        self.state_t = 0.0
        self.status = None           # phone_status data
        self.frame = None            # newest JPEG
        self.frame_t = 0.0
        self.map = None              # newest MAP1/MAP2 bytes
        self.map_t = 0.0
        self.events = []             # recent brain_event messages
        self.changed = asyncio.Event()
        self.replies = {}            # truck screen replies by id: agent_said / agent_heard
        self.replied = asyncio.Event()
        self.face_missing = False
        self.felt = []               # what the face's dot felt: toppled, righted, bump, hit a wall, spun

    def backlog(self) -> int:
        return 0

    def send(self, opcode: int, payload: bytes, droppable: bool = False):
        now = time.time()
        if opcode == 0x2:
            if payload[:2] == b"\xff\xd8":
                self.frame, self.frame_t = payload, now
            elif payload[:3] == b"MAP":
                self.map, self.map_t = payload, now
            return
        head = payload[:40]
        if b'"agent_' in head:
            try:
                m = json.loads(payload)
            except Exception:
                return
            if m.get("type") == "agent_unavailable":
                self.face_missing = True
            elif m.get("type") == "agent_felt":
                self.felt = (self.felt + [{"kind": str(m.get("kind"))[:20], "t": time.time()}])[-6:]
            elif m.get("id") is not None:
                self.replies[str(m["id"])] = m
                self.replied.set()
            return
        if b'"brain_state"' in head or b'"phone_status"' in head or b'"brain_event"' in head:
            try:
                m = json.loads(payload)
            except Exception:
                return
            if m.get("type") == "brain_state":
                self.state, self.state_t = m.get("data"), now
                self.changed.set()
            elif m.get("type") == "phone_status":
                self.status = m.get("data")
            else:
                self.events = (self.events + [{k: v for k, v in m.items() if k != "type"}])[-10:]


class AgentSession:
    def __init__(self, name: str):
        self.name = name
        self.peer = AgentPeer()
        self.oid = None
        self.last_call = 0.0
        self.goal = None              # the goal this agent set, while it may still be running
        self.goal_t = 0.0             # when it was sent: brain states from before then are old news
        self.motion_times = []
        self.talk_times = []
        self.presence_t = 0.0


class Agents:
    """Agent sessions on the relay, the MCP tools, and who else is driving."""

    def __init__(self, relay: "Relay"):
        self.relay = relay
        self.sessions: dict[str, AgentSession] = {}
        try:
            self.enabled = bool(json.loads(AGENTS_FILE.read_text()).get("enabled"))
        except Exception:
            self.enabled = False                     # AI mode starts off: a person turns it on
        self.human_drive_t = 0.0
        self.human_estop_t = 0.0
        self.human_goal_t = 0.0

    # --- people come first ---
    def note_human(self, payload: bytes):
        """A person's operator message (cockpit / VR): remember stick input, E-STOP and goals."""
        head = payload[:30]
        if not (b'"control"' in head or b'"drive"' in head or b'"brain_cmd"' in head):
            return
        try:
            m = json.loads(payload)
        except Exception:
            return
        now = time.time()
        t = m.get("type")
        if t == "control" and isinstance(m.get("packet"), list) and len(m["packet"]) == 8:
            p = bytes(int(v) & 0xFF for v in m["packet"])
            steer, thr = struct.unpack_from("<hh", p, 2)
            if p[6] & 0x04:
                self.human_estop_t = now
            if abs(steer) > 80 or abs(thr) > 50:
                self.human_drive_t = now
        elif t == "drive":
            if abs(float(m.get("v") or 0)) > 0.005 or abs(float(m.get("steering") or 0)) > 0.08:
                self.human_drive_t = now
        elif t == "brain_cmd" and m.get("cmd") in ("goto", "explore", "follow"):
            self.human_goal_t = now
            for s in self.sessions.values():
                s.goal = None        # a person's goal replaces the agent's

    def set_enabled(self, on: bool, by: str):
        """AI mode on/off (cockpit). Off ends every agent's session: goal cancelled, disconnected."""
        self.enabled = bool(on)
        try:
            DATA_DIR.mkdir(parents=True, exist_ok=True)
            AGENTS_FILE.write_text(json.dumps({"enabled": self.enabled}))
        except OSError as e:
            print(f"[relay] couldn't save AI mode: {e}", flush=True)
        print(f"[relay] AI mode {'on' if on else 'off'} ({by})", flush=True)
        if not on:
            for s in self.sessions.values():
                self.end(s, "AI mode off")

    def overview(self) -> dict:
        """For the cockpit: AI mode, agents with tokens, which are connected and what they do."""
        names = sorted(u[len(AGENT_PREFIX):] for u in load_users() if u.startswith(AGENT_PREFIX))
        now = time.time()
        active = []
        for s in self.sessions.values():
            if s.oid is not None:
                active.append({"name": s.name, "secondsSinceCall": round(now - s.last_call),
                               "driving": s.goal is not None})
        return {"enabled": self.enabled, "agents": names, "active": active}

    def humans(self) -> int:
        return sum(1 for k in self.relay.op_kinds.values() if k != "agent")

    def blocked_by_human(self, s: AgentSession):
        now = time.time()
        if now - self.human_estop_t < HUMAN_PRIORITY_S:
            return "a person is holding E-STOP"
        if now - self.human_drive_t < HUMAN_PRIORITY_S:
            return "a person is driving the truck"
        st = s.peer.state or {}
        if now - self.human_goal_t < HUMAN_GOAL_S and st.get("autonomyActive") and s.goal is None:
            return "a person's goal is still running"
        return None

    # --- sessions and the dead-man rule ---
    def session(self, name: str) -> AgentSession:
        s = self.sessions.get(name)
        if s is None:
            s = self.sessions[name] = AgentSession(name)
        s.last_call = time.time()
        if s.oid is None and self.relay.phone:
            s.peer = AgentPeer()
            s.oid = self.relay.add_operator(s.peer, AGENT_PREFIX + name, "agent")
            self.cmd(s, {"type": "brain_cmd", "cmd": "config", "crawl": True})   # agents drive at crawl
            self.cmd(s, {"type": "video", "on": False})   # no second video stream up the phone's link
            self.face(s, presence=True)
            print(f"[relay] agent {name} connected (operator {s.oid})", flush=True)
        return s

    def cmd(self, s: AgentSession, m: dict):
        self.relay.to_phone({"t": "msg", "id": s.oid, "m": json.dumps(m, separators=(",", ":"))})

    def face(self, s: AgentSession, **m):
        """A message for the truck screen's AI face (agent-face.js)."""
        if m.get("presence"):
            s.presence_t = time.time()
        self.cmd(s, {"type": "agent_face", "name": s.name, **m})

    def end(self, s: AgentSession, why: str):
        if s.oid is not None:
            if self.relay.phone:
                self.face(s, presence=False)
            if s.goal is not None and self.relay.phone:
                self.cmd(s, {"type": "brain_cmd", "cmd": "clearGoal"})
            self.relay.remove_operator(s.oid)
            print(f"[relay] agent {s.name} disconnected ({why})", flush=True)
        s.oid, s.goal = None, None
        s.peer.closed = True

    async def watch(self):
        while True:
            await asyncio.sleep(1.0)
            now = time.time()
            for s in list(self.sessions.values()):
                if s.oid is not None and (now - s.last_call > AGENT_IDLE_S or s.oid not in self.relay.operators):
                    self.end(s, "idle" if now - s.last_call > AGENT_IDLE_S else "dropped")
                elif s.oid is not None and now - s.presence_t > 5.0:
                    self.face(s, presence=True)      # the screen hides the face after 15 s without one

    # --- MCP ---
    TOOLS = [
        {"name": "get_status", "description": "The truck's position, what autonomy is doing, sensor health, whether a person is driving, and the people its leg tracker sees around it (distance, bearing: 0 ahead, + to the left). Positions are metres in the map frame (x, y), heading in degrees counter-clockwise from +x.",
         "inputSchema": {"type": "object", "properties": {}, "additionalProperties": False}},
        {"name": "get_camera_frame", "description": "The newest picture from the truck's forward camera (JPEG).",
         "inputSchema": {"type": "object", "properties": {}, "additionalProperties": False}},
        {"name": "get_map", "description": "The truck's occupancy map. format 'image': a PNG (north = +y up; black obstacles, white free, grey unknown, red truck with a heading line, green goal, orange people, faint lines every metre). format 'json': rows of characters ('#' obstacle, '.' free, ' ' unknown; the first row is the largest y), the world position of the bottom-left cell's centre, cell size, the truck pose, goal and people seen.",
         "inputSchema": {"type": "object", "properties": {
             "format": {"type": "string", "enum": ["image", "json"], "default": "image"},
             "cell_m": {"type": "number", "minimum": 0.05, "maximum": 0.5, "default": 0.1, "description": "json only: cell size; coarser cells count as obstacles if any part is"}},
             "additionalProperties": False}},
        {"name": "go_to", "description": "Drive by itself to a point on the map (metres, map frame). The truck plans a route around known obstacles at crawl speed; the heading at arrival is not controlled. Use wait_for_arrival to follow it.",
         "inputSchema": {"type": "object", "properties": {"x": {"type": "number"}, "y": {"type": "number"}}, "required": ["x", "y"], "additionalProperties": False}},
        {"name": "go_relative", "description": "Drive by itself to a point relative to where the truck is now: forward_m ahead and left_m to its left (negative = right/back), up to 5 m away.",
         "inputSchema": {"type": "object", "properties": {"forward_m": {"type": "number"}, "left_m": {"type": "number", "default": 0}}, "required": ["forward_m"], "additionalProperties": False}},
        {"name": "follow_person", "description": "on: follow the nearest person walking ahead of the truck (its leg tracker; they should be 0.5-2.5 m in front). off: stop following. Use get_status (following) to see how it goes.",
         "inputSchema": {"type": "object", "properties": {"on": {"type": "boolean", "default": True}}, "additionalProperties": False}},
        {"name": "stop", "description": "Cancel the current goal or following: the truck stops.",
         "inputSchema": {"type": "object", "properties": {}, "additionalProperties": False}},
        {"name": "wait_for_arrival", "description": "Wait until the current goal ends (arrived, blocked, stopped...) or timeout_s passes; returns the result and position.",
         "inputSchema": {"type": "object", "properties": {"timeout_s": {"type": "number", "minimum": 1, "maximum": 60, "default": 20}}, "additionalProperties": False}},
        {"name": "honk", "description": "Honk the truck's horn (a goose sound on its speaker).",
         "inputSchema": {"type": "object", "properties": {}, "additionalProperties": False}},
        {"name": "say", "description": "Say something out loud to people near the truck: your face on its screen (a dot) turns into a speech bubble with the words while the phone speaks them. Up to 200 characters. Waits until it has been said unless wait is false.",
         "inputSchema": {"type": "object", "properties": {
             "text": {"type": "string", "maxLength": 200}, "mood": {"type": "string", "enum": AGENT_MOODS},
             "wait": {"type": "boolean", "default": True}}, "required": ["text"], "additionalProperties": False}},
        {"name": "think", "description": "Show a silent thought on the truck's screen: your dot turns into a thought bubble (nothing is spoken). Up to 200 characters.",
         "inputSchema": {"type": "object", "properties": {
             "text": {"type": "string", "maxLength": 200}, "mood": {"type": "string", "enum": AGENT_MOODS}},
             "required": ["text"], "additionalProperties": False}},
        {"name": "set_mood", "description": "Change your face's expression on the truck's screen.",
         "inputSchema": {"type": "object", "properties": {"mood": {"type": "string", "enum": AGENT_MOODS}}, "required": ["mood"], "additionalProperties": False}},
        {"name": "listen", "description": "Listen to people near the truck: your dot becomes a red recording dot and a chime plays; it stops when they pause or after timeout_s (another chime). Returns the words heard (speech-to-text on the phone; no audio is kept or sent). Empty text means nobody spoke.",
         "inputSchema": {"type": "object", "properties": {"timeout_s": {"type": "number", "minimum": 1, "maximum": 15, "default": 8}}, "additionalProperties": False}},
    ]
    INSTRUCTIONS = (
        "Drives a small RC crawler truck (Teleplisence) by goals: its phone runs SLAM and plans the route. "
        "Its screen shows you as an expressive dot: say speaks to people nearby, think shows a silent thought, "
        "listen hears them (a red recording dot shows while it does). "
        "Start with get_status and get_map. Coordinates are metres in the truck's map frame; the map resets "
        "when the truck's map is cleared. People always come first: motion is refused while someone drives "
        "or holds E-STOP. Keep calling tools (e.g. wait_for_arrival) while a goal runs: after "
        f"{AGENT_IDLE_S:.0f} s without a call the goal is cancelled.")

    async def rpc(self, name: str, req: dict):
        """One JSON-RPC request → result dict, or raises (code, message)."""
        method, params = req.get("method"), req.get("params") or {}
        if method == "initialize":
            want = params.get("protocolVersion")
            return {"protocolVersion": want if want in MCP_VERSIONS else MCP_VERSIONS[0],
                    "capabilities": {"tools": {"listChanged": False}},
                    "serverInfo": {"name": "teleplisence-truck", "version": BUILD_ID},
                    "instructions": self.INSTRUCTIONS}
        if method == "ping":
            return {}
        if method == "tools/list":
            return {"tools": self.TOOLS}
        if method == "tools/call":
            tool, args = params.get("name"), params.get("arguments") or {}
            if not any(t["name"] == tool for t in self.TOOLS):
                raise ValueError(-32602, f"unknown tool {tool}")
            if not self.enabled:
                return {"content": [{"type": "text", "text": "AI mode is off on this truck: a person turns it on in the cockpit (Driving menu → AI mode)."}], "isError": True}
            try:
                content = await getattr(self, "tool_" + tool)(self.session(name), args)
                return {"content": content, "isError": False}
            except AgentRefusal as e:
                return {"content": [{"type": "text", "text": str(e)}], "isError": True}
        raise ValueError(-32601, f"method not found: {method}")

    # --- tools ---
    def _need_phone(self, s: AgentSession):
        if not self.relay.phone or s.oid is None:
            raise AgentRefusal("The truck is offline (its phone isn't connected to the relay).")

    async def _fresh_state(self, s: AgentSession, wait_s: float = 3.0):
        self._need_phone(s)
        end = time.time() + wait_s
        while time.time() - s.peer.state_t > 2.0 and time.time() < end:
            s.peer.changed.clear()
            try:
                await asyncio.wait_for(s.peer.changed.wait(), timeout=max(0.05, end - time.time()))
            except asyncio.TimeoutError:
                pass
        if time.time() - s.peer.state_t > 2.0:
            raise AgentRefusal("The truck's brain isn't reporting (no state for over 2 s).")
        return s.peer.state

    def _summary(self, s: AgentSession, st: dict) -> dict:
        p = st.get("pose") or {}
        status = s.peer.status or self.relay.last_status or {}
        ble = status.get("ble") or {}
        now = time.time()
        return {
            "pose": {"x": round(p.get("x", 0), 3), "y": round(p.get("y", 0), 3),
                     "headingDeg": round(math.degrees(p.get("theta", 0)), 1)},
            "autonomy": {"active": bool(st.get("autonomyActive")), "goal": st.get("goal"),
                         "result": st.get("navigationResult"), "maneuver": st.get("maneuverState"),
                         "goalReached": bool(st.get("goalReached")), "collisions": st.get("collisionCount", 0)},
            "mapLost": bool(st.get("mapLost")),
            "tiltDeg": st.get("tiltDeg"),
            "navLimits": st.get("navLimits"),
            "truckLink": ble.get("state"),
            "rollover": st.get("rollover"),
            "people": {"connected": self.humans(),
                       "drivingNow": now - self.human_drive_t < HUMAN_PRIORITY_S,
                       "estopNow": now - self.human_estop_t < HUMAN_PRIORITY_S},
            "peopleSeen": self._people(st),
            "following": self._follow(st),
            "recentEvents": s.peer.events[-5:],
            "feltRecently": [{"what": e["kind"], "secondsAgo": round(now - e["t"])} for e in s.peer.felt if now - e["t"] < 120],
        }

    @staticmethod
    def _people(st: dict) -> list:
        """People the leg tracker sees (moving legs near the floor), nearest first, with where they are from the truck."""
        p = st.get("pose") or {}
        px, py, th = p.get("x", 0), p.get("y", 0), p.get("theta", 0)
        out = []
        for q in st.get("people") or []:
            if not (isinstance(q, list) and len(q) >= 2):
                continue
            dx, dy = q[0] - px, q[1] - py
            b = math.degrees(math.atan2(dy, dx) - th)
            b = (b + 180) % 360 - 180
            out.append({"x": round(q[0], 2), "y": round(q[1], 2), "distanceM": round(math.hypot(dx, dy), 2),
                        "bearingDeg": round(b), "side": "ahead" if abs(b) < 30 else "behind" if abs(b) > 150 else "left" if b > 0 else "right"})
        return sorted(out, key=lambda o: o["distanceM"])

    @staticmethod
    def _follow(st: dict):
        f = st.get("follow")
        if not isinstance(f, dict):
            return None
        return {"active": bool(f.get("active")), "state": f.get("state"), "message": f.get("message"), "person": f.get("person")}

    async def tool_get_status(self, s, args):
        st = await self._fresh_state(s)
        return [{"type": "text", "text": json.dumps(self._summary(s, st))}]

    async def tool_get_camera_frame(self, s, args):
        self._need_phone(s)
        asked = time.time()
        self.cmd(s, {"type": "video", "on": True})       # just long enough for one fresh frame
        try:
            end = asked + 4.0
            while (s.peer.frame is None or s.peer.frame_t < asked + 0.15) and time.time() < end:
                await asyncio.sleep(0.05)
        finally:
            if s.oid is not None:
                self.cmd(s, {"type": "video", "on": False})
        if s.peer.frame is not None and time.time() - s.peer.frame_t > 2.0:
            raise AgentRefusal("No fresh camera picture from the truck (camera off or unavailable).")
        if s.peer.frame is None:
            raise AgentRefusal("No camera picture from the truck (camera off or unavailable).")
        age = time.time() - s.peer.frame_t
        return [{"type": "image", "data": base64.b64encode(s.peer.frame).decode(), "mimeType": "image/jpeg"},
                {"type": "text", "text": f"Forward camera, {age:.1f} s old."}]

    async def tool_get_map(self, s, args):
        st = await self._fresh_state(s)
        end = time.time() + 4.0
        while s.peer.map is None and time.time() < end:
            await asyncio.sleep(0.1)
        m = decode_brain_map(s.peer.map) if s.peer.map else None
        if m is None:
            raise AgentRefusal("No map from the truck yet.")
        pose, goal = st.get("pose") or {}, st.get("goal")
        if args.get("format", "image") == "json":
            # Off the event loop: drawing a big map takes a moment and video keeps flowing meanwhile
            j = await asyncio.to_thread(self._map_json, m, pose, goal, float(args.get("cell_m", 0.1)), self._people(st))
            return [{"type": "text", "text": json.dumps(j)}]
        png, meta = await asyncio.to_thread(self._map_png, m, pose, goal, self._people(st))
        return [{"type": "image", "data": base64.b64encode(png).decode(), "mimeType": "image/png"},
                {"type": "text", "text": json.dumps(meta)}]

    @staticmethod
    def _map_json(m, pose, goal, cell_m, people=None):
        k = max(1, min(10, round(cell_m / MAP_RES_M)))
        w, h = m["w"], m["h"]
        cw, ch = (w + k - 1) // k, (h + k - 1) // k
        rows = []
        for cy in range(ch - 1, -1, -1):                # first row = largest y
            row = []
            for cx in range(cw):
                best = 0
                for gy in range(cy * k, min(h, cy * k + k)):
                    for gx in range(cx * k, min(w, cx * k + k)):
                        best = max(best, cell_state(m["lo"][gy * w + gx]))
                        if best == 2:
                            break
                row.append(" .#"[best])
            rows.append("".join(row))
        half = (k - 1) * MAP_RES_M / 2
        return {"cellM": k * MAP_RES_M, "width": cw, "height": ch,
                "bottomLeftCellCentre": {"x": round(m["x0"] + half, 3), "y": round(m["y0"] + half, 3)},
                "legend": {"#": "obstacle", ".": "free", " ": "unknown"}, "rowsTopToBottom": rows,
                "truck": {"x": round(pose.get("x", 0), 3), "y": round(pose.get("y", 0), 3),
                          "headingDeg": round(math.degrees(pose.get("theta", 0)), 1)},
                "goal": goal, "people": people or []}

    @staticmethod
    def _map_png(m, pose, goal, people=None):
        w, h = m["w"], m["h"]
        px = max(1, min(8, 800 // max(w, h)))
        W, H = w * px, h * px
        img = [bytearray(W * 3) for _ in range(H)]
        colours = {0: (150, 150, 150), 1: (250, 250, 250), 2: (20, 20, 20)}
        metre = round(1 / MAP_RES_M)
        for gy in range(h):
            for gx in range(w):
                c = colours[cell_state(m["lo"][gy * w + gx])]
                # Index of the cell's lower edge (centres sit on .5: round() would wobble)
                wx_cell = math.floor((m["x0"] + gx * MAP_RES_M) / MAP_RES_M + 1e-6)
                wy_cell = math.floor((m["y0"] + gy * MAP_RES_M) / MAP_RES_M + 1e-6)
                if c != colours[2] and (wx_cell % metre == 0 or wy_cell % metre == 0):
                    c = tuple(max(0, v - 35) for v in c)     # faint metre grid
                for yy in range(px):
                    row = img[H - 1 - (gy * px + yy)]
                    for xx in range(px):
                        o = (gx * px + xx) * 3
                        row[o:o + 3] = bytes(c)

        def to_px(x, y):
            return ((x - m["x0"]) / MAP_RES_M + 0.5) * px, H - ((y - m["y0"]) / MAP_RES_M + 0.5) * px

        def dot(x, y, r, c):
            cx, cy = to_px(x, y)
            for yy in range(int(cy - r), int(cy + r) + 1):
                for xx in range(int(cx - r), int(cx + r) + 1):
                    if 0 <= xx < W and 0 <= yy < H and (xx - cx) ** 2 + (yy - cy) ** 2 <= r * r:
                        img[yy][xx * 3:xx * 3 + 3] = bytes(c)
        r = max(5.0, max(W, H) / 90)                     # markers readable at any map size
        for q in people or []:
            dot(q["x"], q["y"], r * 0.9, (245, 140, 20))
        if goal and isinstance(goal, dict) and "x" in goal:
            dot(goal["x"], goal["y"], r, (30, 170, 60))
        if pose:
            th, step = pose.get("theta", 0), MAP_RES_M / px  # heading line, 3.5 marker radii long
            for i in range(int(r * 3.5)):
                d = i * step
                dot(pose["x"] + d * math.cos(th), pose["y"] + d * math.sin(th), max(1.5, r / 3), (220, 30, 30))
            dot(pose["x"], pose["y"], r, (220, 30, 30))
        meta = {"pixelsPerMetre": px / MAP_RES_M, "imageSize": [W, H],
                "bottomLeftPixelWorld": {"x": round(m["x0"] - MAP_RES_M / 2, 3), "y": round(m["y0"] - MAP_RES_M / 2, 3)},
                "truck": {"x": round(pose.get("x", 0), 3), "y": round(pose.get("y", 0), 3),
                          "headingDeg": round(math.degrees(pose.get("theta", 0)), 1)}, "goal": goal, "people": people or []}
        return png_rgb(W, H, img), meta

    def _motion_ok(self, s: AgentSession, st: dict):
        why = self.blocked_by_human(s)
        if why:
            raise AgentRefusal(f"Refused: {why}. People come first; try again later.")
        if st.get("mapLost"):
            raise AgentRefusal("Refused: the truck has lost track of where it is (map lost).")
        if st.get("rollover"):
            raise AgentRefusal("Refused: the truck is tipped over.")
        now = time.time()
        s.motion_times = [t for t in s.motion_times if now - t < AGENT_RATE[1]]
        if len(s.motion_times) >= AGENT_RATE[0]:
            raise AgentRefusal(f"Refused: more than {AGENT_RATE[0]} motion commands in {AGENT_RATE[1]:.0f} s.")
        s.motion_times.append(now)

    def _goto(self, s: AgentSession, st: dict, x: float, y: float):
        self._motion_ok(s, st)
        self.cmd(s, {"type": "brain_cmd", "cmd": "config", "crawl": True})
        self.cmd(s, {"type": "brain_cmd", "cmd": "goto", "x": x, "y": y})
        s.goal, s.goal_t = (x, y), time.time()
        p = st.get("pose") or {}
        d = math.hypot(x - p.get("x", 0), y - p.get("y", 0))
        print(f"[relay] agent {s.name}: goto {x:.2f}, {y:.2f}", flush=True)
        return [{"type": "text", "text": f"Goal set at ({x:.2f}, {y:.2f}) m, {d:.2f} m away. Use wait_for_arrival."}]

    async def tool_go_to(self, s, args):
        st = await self._fresh_state(s)
        x, y = float(args["x"]), float(args["y"])
        if not (math.isfinite(x) and math.isfinite(y)) or abs(x) > 50 or abs(y) > 50:
            raise AgentRefusal("x and y must be finite and within 50 m.")
        return self._goto(s, st, x, y)

    async def tool_go_relative(self, s, args):
        st = await self._fresh_state(s)
        f, l = float(args["forward_m"]), float(args.get("left_m", 0))
        if not (math.isfinite(f) and math.isfinite(l)) or math.hypot(f, l) > 5:
            raise AgentRefusal("The point must be finite and within 5 m.")
        p = st.get("pose") or {}
        th = p.get("theta", 0)
        return self._goto(s, st, p.get("x", 0) + f * math.cos(th) - l * math.sin(th),
                          p.get("y", 0) + f * math.sin(th) + l * math.cos(th))

    async def tool_follow_person(self, s, args):
        st = await self._fresh_state(s)
        following = bool((st.get("follow") or {}).get("active"))
        if args.get("on", True) is False:
            if following:
                self.cmd(s, {"type": "brain_cmd", "cmd": "clearGoal"})
            s.goal = None
            return [{"type": "text", "text": "Stopped following." if following else "Wasn't following anyone."}]
        if following:
            return [{"type": "text", "text": "Already following."}]
        self._motion_ok(s, st)
        self.cmd(s, {"type": "brain_cmd", "cmd": "config", "crawl": True})
        self.cmd(s, {"type": "brain_cmd", "cmd": "follow"})     # the brain's follow toggles: only sent when off
        s.goal, s.goal_t = ("follow",), time.time()
        print(f"[relay] agent {s.name}: follow person", flush=True)
        return [{"type": "text", "text": "Looking for legs ahead to follow. Keep calling tools (get_status shows 'following')."}]

    async def tool_stop(self, s, args):
        self._need_phone(s)
        self.cmd(s, {"type": "brain_cmd", "cmd": "clearGoal"})
        s.goal = None
        print(f"[relay] agent {s.name}: stop", flush=True)
        return [{"type": "text", "text": "Stopped: goal cancelled."}]

    async def tool_wait_for_arrival(self, s, args):
        timeout = max(1.0, min(60.0, float(args.get("timeout_s", 20))))
        end = time.time() + timeout
        st = await self._fresh_state(s)
        while True:
            s.last_call = time.time()                   # waiting counts as being here
            # A state sent before the brain took the goal would read as "already finished"
            settled = s.peer.state_t > s.goal_t + GOAL_SETTLE_S
            if settled and (not st.get("autonomyActive") or st.get("navigationResult")):
                break
            left = end - time.time()
            if left <= 0:
                break
            s.peer.changed.clear()
            try:
                await asyncio.wait_for(s.peer.changed.wait(), timeout=min(left, 1.0))
            except asyncio.TimeoutError:
                pass
            if time.time() - s.peer.state_t > 3.0:
                raise AgentRefusal("The truck stopped reporting while waiting.")
            st = s.peer.state or st
        done = s.peer.state_t > s.goal_t + GOAL_SETTLE_S and (not st.get("autonomyActive") or bool(st.get("navigationResult")))
        if done:
            s.goal = None
        out = self._summary(s, st)
        out["finished"] = done
        return [{"type": "text", "text": json.dumps(out)}]

    async def tool_honk(self, s, args):
        self._need_phone(s)
        self.cmd(s, {"type": "honk", "seed": secrets.randbelow(2 ** 31)})
        return [{"type": "text", "text": "Honked."}]


def _clean_text(text) -> str:
    """One line of plain text, at most 200 characters (control characters dropped)."""
    t = " ".join("".join(c if c.isprintable() else " " for c in str(text or "")).split())
    if not t:
        raise AgentRefusal("text is empty")
    if len(t) > 200:
        raise AgentRefusal(f"text is {len(t)} characters; the screen takes 200")
    return t


async def _await_reply(s: "AgentSession", rid: str, timeout: float):
    """Waits for the truck screen's reply with this id (keeps the agent alive meanwhile)."""
    end = time.time() + timeout
    while rid not in s.peer.replies and time.time() < end:
        s.last_call = time.time()
        if s.peer.face_missing:
            raise AgentRefusal("The truck's screen isn't running (no face page on the phone).")
        s.peer.replied.clear()
        try:
            await asyncio.wait_for(s.peer.replied.wait(), timeout=min(1.0, max(0.05, end - time.time())))
        except asyncio.TimeoutError:
            pass
    return s.peer.replies.pop(rid, None)


def _talk_ok(s: "AgentSession"):
    now = time.time()
    s.talk_times = [t for t in s.talk_times if now - t < AGENT_TALK_RATE[1]]
    if len(s.talk_times) >= AGENT_TALK_RATE[0]:
        raise AgentRefusal(f"Refused: more than {AGENT_TALK_RATE[0]} say / think / listen in {AGENT_TALK_RATE[1]:.0f} s.")
    s.talk_times.append(now)


async def _tool_say(self, s, args):
    self._need_phone(s)
    text = _clean_text(args.get("text"))
    mood = args.get("mood")
    _talk_ok(s)
    rid = secrets.token_hex(4)
    s.peer.face_missing = False
    self.face(s, say=text, id=rid, **({"mood": mood} if mood in AGENT_MOODS else {}))
    print(f"[relay] agent {s.name} says: {text}", flush=True)
    if args.get("wait", True) is False:
        return [{"type": "text", "text": "Showing and speaking."}]
    r = await _await_reply(s, rid, 40.0)
    if r is None:
        return [{"type": "text", "text": "Sent to the screen; no confirmation that it finished (older truck app?)."}]
    how = "said aloud" if r.get("spoken") else "shown (the truck's AI voice is off or unavailable, so not spoken)"
    if r.get("replaced"):
        how += ", cut short by something newer"
    return [{"type": "text", "text": f"{how.capitalize()} in {r.get('ms', 0) / 1000:.1f} s."}]


async def _tool_think(self, s, args):
    self._need_phone(s)
    text = _clean_text(args.get("text"))
    mood = args.get("mood")
    _talk_ok(s)
    self.face(s, think=text, id=secrets.token_hex(4), **({"mood": mood} if mood in AGENT_MOODS else {}))
    print(f"[relay] agent {s.name} thinks: {text}", flush=True)
    return [{"type": "text", "text": "Thought bubble showing."}]


async def _tool_set_mood(self, s, args):
    self._need_phone(s)
    mood = args.get("mood")
    if mood not in AGENT_MOODS:
        raise AgentRefusal(f"mood must be one of {', '.join(AGENT_MOODS)}")
    self.face(s, mood=mood)
    return [{"type": "text", "text": f"Mood: {mood}."}]


async def _tool_listen(self, s, args):
    self._need_phone(s)
    t = max(1.0, min(15.0, float(args.get("timeout_s", 8))))
    _talk_ok(s)
    rid = secrets.token_hex(4)
    s.peer.face_missing = False
    self.face(s, listen={"id": rid, "maxS": t})
    print(f"[relay] agent {s.name}: listening up to {t:.0f} s", flush=True)
    r = await _await_reply(s, rid, t + 10.0)
    if r is None:
        raise AgentRefusal("No answer from the truck's screen (older truck app?).")
    if r.get("error"):
        raise AgentRefusal(f"Couldn't listen: {r['error']}.")
    heard = (r.get("text") or "").strip()
    print(f"[relay] agent {s.name} heard: {heard or '(nothing)'}", flush=True)
    return [{"type": "text", "text": json.dumps({"heard": heard})}]


Agents.tool_say = _tool_say
Agents.tool_think = _tool_think
Agents.tool_set_mood = _tool_set_mood
Agents.tool_listen = _tool_listen


class AgentRefusal(Exception):
    """A tool call the truck won't do now: reported to the agent as a tool error, not a protocol error."""


# ----------------------------------------------------------------------------------------------
# HTTP
# ----------------------------------------------------------------------------------------------

SECURITY_HEADERS = (
    "X-Content-Type-Options: nosniff\r\n"
    "Referrer-Policy: same-origin\r\n"
    "X-Frame-Options: SAMEORIGIN\r\n"
)


def response(status: str, ctype: str, body: bytes, extra: str = "", cache: str = "no-store") -> bytes:
    return (
        f"HTTP/1.1 {status}\r\nContent-Type: {ctype}\r\nContent-Length: {len(body)}\r\n"
        f"Cache-Control: {cache}\r\n{SECURITY_HEADERS}{extra}Connection: close\r\n\r\n"
    ).encode("latin1") + body


def redirect(location: str, extra: str = "") -> bytes:
    return response("303 See Other", "text/plain", b"", f"Location: {location}\r\n{extra}")


PAIR_PAGE = """<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>Teleplisence Pairing</title>
<style>
:root { color-scheme: dark; }
body { margin: 0; min-height: 100vh; display: grid; place-items: center; background: #0b1220; color: #cbd5e1;
       font: 16px/1.5 system-ui, sans-serif; padding: 16px; box-sizing: border-box; text-align: center; }
a { color: #7dd3fc; }
</style></head><body>
<div><h1 style="font-size:22px;color:#e2e8f0">Teleplisence</h1><p id="msg">Connecting to the truck…</p></div>
<script>
(async () => {
  const msg = document.getElementById('msg');
  const k = new URLSearchParams(location.hash.slice(1)).get('k');
  history.replaceState(null, '', '/pair');              // the code is single-use; keep it out of history
  if (!k) { msg.innerHTML = "Scan the QR code on the truck’s screen, or <a href='/login'>log in</a>."; return; }
  try {
    const r = await fetch('/api/pair', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ k }) });
    if (r.ok) { location.replace('/'); return; }
    const j = await r.json().catch(() => ({}));
    msg.innerHTML = (j.error || 'Pairing failed.') + '<br><br><a href="/login">Log in with a user instead</a>';
  } catch (e) { msg.textContent = 'Could not reach the server: ' + e.message; }
})();
</script></body></html>"""


LOGIN_PAGE = """<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>Teleplisence Login</title>
<style>
:root {{ color-scheme: dark; }}
body {{ margin: 0; min-height: 100vh; display: grid; place-items: center; background: #0b1220; color: #cbd5e1;
       font: 15px/1.5 system-ui, sans-serif; padding: 16px; box-sizing: border-box; }}
form {{ width: min(340px, 100%); display: grid; gap: 12px; background: #111a2e; padding: 24px; border-radius: 12px;
       border: 1px solid #1e293b; }}
h1 {{ margin: 0 0 4px; font-size: 20px; color: #e2e8f0; }}
label {{ display: grid; gap: 4px; font-size: 13px; color: #94a3b8; }}
input {{ font: inherit; padding: 9px 10px; border-radius: 8px; border: 1px solid #334155; background: #0b1220; color: #e2e8f0; }}
button {{ font: 600 15px system-ui, sans-serif; padding: 10px; border-radius: 8px; border: 0; background: #0284c7; color: #fff; cursor: pointer; }}
.err {{ color: #fda4af; font-size: 13px; min-height: 1em; }}
</style></head><body>
<form method="post" action="/login">
  <h1>Teleplisence</h1>
  <label>User <input name="user" autocomplete="username" autofocus required></label>
  <label>Password <input name="password" type="password" autocomplete="current-password" required></label>
  <input type="hidden" name="next" value="{next}">
  <button type="submit">Log in</button>
  <div class="err">{error}</div>
</form></body></html>"""


def parse_cookies(h: str) -> dict:
    out = {}
    for part in (h or "").split(";"):
        if "=" in part:
            k, v = part.strip().split("=", 1)
            out[k] = v
    return out


class Server:
    def __init__(self, relay: Relay, sessions: Sessions, ice: list):
        self.relay = relay
        self.sessions = sessions
        relay.sessions = sessions
        self.ice = ice
        self.limiter = LoginLimiter()
        self.agents = Agents(relay)
        self.streams = StreamStore(DATA_DIR / "stream")   # sensor stream for the server mapper
        self.splats = SplatStore(DATA_DIR / "splats")     # splats loaded in the cockpit, for every device
        self.maps = relay.maps = MapStore(DATA_DIR / "maps")   # copies of the truck's lasting map

    def auth(self, headers: dict):
        authz = headers.get("authorization", "")
        if authz.lower().startswith("bearer "):
            return self.sessions.verify(authz[7:].strip())
        tok = parse_cookies(headers.get("cookie", "")).get("cp_session")
        return self.sessions.verify(tok) if tok else None

    @staticmethod
    def client_ip(headers: dict, writer) -> str:
        return headers.get("cf-connecting-ip") or (writer.get_extra_info("peername") or ("?",))[0]

    async def handle(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter):
        try:
            head = await asyncio.wait_for(reader.readuntil(b"\r\n\r\n"), timeout=15)
        except Exception:
            writer.close()
            return
        lines = head.decode("latin1").split("\r\n")
        try:
            method, target, _ = lines[0].split(" ", 2)
        except ValueError:
            writer.close()
            return
        headers = {}
        for line in lines[1:]:
            if ":" in line:
                k, v = line.split(":", 1)
                headers[k.strip().lower()] = v.strip()
        url = urlparse(target)
        path, query = url.path, parse_qs(url.query)
        body = b""
        if method == "POST":
            try:
                want = int(headers.get("content-length", "0") or 0)
            except ValueError:
                want = 0
            cap = 16384
            # A splat upload is large: allowed only to a logged-in user, checked before reading it
            splat_cap = SplatStore.upload_cap(path)
            if splat_cap and want > cap:
                who = self.auth(headers)
                if not who or who["kind"] != "browser" or want > splat_cap:
                    writer.write(response("413 Payload Too Large", "application/json",
                                          b'{"error":"log in with a user; this splat upload is too large"}'))
                    await writer.drain()
                    writer.close()
                    return
                cap = splat_cap
            n = min(want, cap)
            try:
                body = await asyncio.wait_for(reader.readexactly(n), timeout=300) if n else b""
            except (asyncio.TimeoutError, asyncio.IncompleteReadError):
                writer.close()
                return
        try:
            if path in ("/ws", "/uplink") and headers.get("upgrade", "").lower() == "websocket":
                await self.websocket(reader, writer, headers, path, query)
            else:
                writer.write(await self.http(method, path, query, headers, body, writer))
                await writer.drain()
        except (asyncio.IncompleteReadError, ConnectionError):
            pass
        finally:
            try:
                writer.close()
            except Exception:
                pass

    async def http(self, method, path, query, headers, body, writer) -> bytes:
        secure = "Secure; " if headers.get("x-forwarded-proto", "https") == "https" else ""
        if path == "/healthz":
            return response("200 OK", "text/plain", b"ok")

        if path == "/login":
            nxt = (query.get("next") or ["/"])[0]
            if method == "POST":
                form = {k: v[0] for k, v in parse_qs(body.decode("utf-8", "replace")).items()}
                nxt = form.get("next") or "/"
                ok, err = await self.check_login(form.get("user", ""), form.get("password", ""), headers, writer)
                if ok:
                    tok = self.sessions.issue(form["user"], "browser", BROWSER_SESSION_S)
                    if not nxt.startswith("/") or nxt.startswith("//"):
                        nxt = "/"
                    return redirect(nxt, f"Set-Cookie: cp_session={tok}; Path=/; Max-Age={BROWSER_SESSION_S}; {secure}HttpOnly; SameSite=Lax\r\n")
                return response("401 Unauthorized", "text/html; charset=utf-8",
                                LOGIN_PAGE.format(next=html.escape(nxt), error=html.escape(err)).encode())
            return response("200 OK", "text/html; charset=utf-8", LOGIN_PAGE.format(next=html.escape(nxt), error="").encode())

        if path == "/logout":
            return redirect("/login", f"Set-Cookie: cp_session=; Path=/; Max-Age=0; {secure}HttpOnly; SameSite=Lax\r\n")

        if path == "/api/login" and method == "POST":
            # Phone app: JSON {user, password} → {token}
            try:
                req = json.loads(body or b"{}")
            except Exception:
                req = {}
            ok, err = await self.check_login(str(req.get("user", "")), str(req.get("password", "")), headers, writer)
            if not ok:
                return response("401 Unauthorized", "application/json", json.dumps({"error": err}).encode())
            tok = self.sessions.issue(req["user"], "device", DEVICE_SESSION_S)
            return response("200 OK", "application/json", json.dumps({"token": tok, "user": req["user"]}).encode())

        if path == "/api/renew" and method == "POST":
            # Phone app: swap a valid device token for a fresh one (keeps a built-in key alive)
            auth = headers.get("authorization", "")
            who = self.sessions.verify(auth[7:]) if auth.lower().startswith("bearer ") else None
            if not who or who["kind"] != "device":
                return response("401 Unauthorized", "application/json", b'{"error":"not a valid device token"}')
            tok = self.sessions.issue(who["user"], "device", DEVICE_SESSION_S)
            return response("200 OK", "application/json", json.dumps({"token": tok, "user": who["user"]}).encode())

        if path == "/pair":
            return response("200 OK", "text/html; charset=utf-8", PAIR_PAGE.encode())

        if path == "/api/pair" and method == "POST":
            ip = self.client_ip(headers, writer)
            if self.limiter.blocked(ip):
                return response("429 Too Many Requests", "application/json", b'{"error":"too many attempts, try again in a few minutes"}')
            try:
                code = json.loads(body or b"{}").get("k")
            except Exception:
                code = None
            if not self.relay.redeem_pair_code(code):
                self.limiter.fail(ip)
                return response("401 Unauthorized", "application/json",
                                b'{"error":"This code has expired or was already used. Scan the truck\'s screen again."}')
            tok = self.sessions.issue_guest()
            print("[relay] guest paired by QR code", flush=True)
            return response("200 OK", "application/json", b'{"ok":true}',
                            f"Set-Cookie: cp_session={tok}; Path=/; Max-Age={GUEST_SESSION_S}; {secure}HttpOnly; SameSite=Lax\r\n")

        if path == "/mcp":
            return await self.mcp(method, headers, body)
        if path.startswith("/.well-known/"):
            # No OAuth here (agents use a token): a clear 404 instead of the HTML login page
            return response("404 Not Found", "application/json", b'{"error":"not found: /mcp uses an agent token (cockpit: Driving menu, AI mode)"}')

        who = self.auth(headers)
        if who and who["kind"] == "agent":
            who = None                              # agent tokens open /mcp only
        if not who:
            if path.startswith("/api/") or method != "GET":
                return response("401 Unauthorized", "application/json", b'{"error":"login required"}')
            return redirect(f"/login?next={path if path.startswith('/') else '/'}")

        if path == "/api/status":
            return response("200 OK", "application/json", json.dumps(self.relay.status()).encode())
        if path == "/api/ice":
            return response("200 OK", "application/json", json.dumps({"iceServers": await self.ice.get()}).encode())
        if path == "/api/honks":  # the user's honk sounds (public/sounds/honks), for the cockpit's own preview
            d = PUBLIC_DIR / "sounds" / "honks"
            names = sorted(p.name for p in d.iterdir() if p.suffix.lower() in (".wav", ".mp3", ".ogg", ".m4a", ".webm")) if d.is_dir() else []
            return response("200 OK", "application/json", json.dumps([f"/sounds/honks/{n}" for n in names]).encode())
        if path == "/api/ai":
            # AI mode for people logged in with a password (not scan-to-drive guests)
            if who["kind"] != "browser":
                return response("403 Forbidden", "application/json", b'{"error":"log in with a user to manage AI mode"}')
            if method == "POST":
                origin = headers.get("origin")
                if origin and urlparse(origin).netloc != headers.get("host"):
                    return response("403 Forbidden", "application/json", b'{"error":"cross-site request"}')
                try:
                    req = json.loads(body or b"{}")
                except Exception:
                    req = {}
                out = {}
                if "enabled" in req:
                    self.agents.set_enabled(bool(req["enabled"]), who["user"])
                name = str(req.get("newToken") or req.get("remove") or "")
                if name and not (len(name) <= 40 and all(c.isalnum() or c in "-_." for c in name)):
                    return response("400 Bad Request", "application/json", b'{"error":"name: letters, digits, - _ . (up to 40)"}')
                if req.get("newToken"):
                    users = load_users()
                    users[AGENT_PREFIX + name] = hash_password(secrets.token_urlsafe(32))   # replaces an older token
                    save_users(users)
                    out["token"] = self.sessions.issue(AGENT_PREFIX + name, "agent", AGENT_SESSION_DAYS * 86400)
                    out["name"] = name
                    print(f"[relay] agent token for {name} issued by {who['user']}", flush=True)
                if req.get("remove"):
                    users = load_users()
                    users.pop(AGENT_PREFIX + name, None)
                    save_users(users)
                    if name in self.agents.sessions:
                        self.agents.end(self.agents.sessions[name], "token removed")
                    print(f"[relay] agent {name} removed by {who['user']}", flush=True)
                return response("200 OK", "application/json", json.dumps({**self.agents.overview(), **out}).encode())
            return response("200 OK", "application/json", json.dumps(self.agents.overview()).encode())
        if path == "/api/whoami":
            return response("200 OK", "application/json", json.dumps(who).encode())
        if path == "/api/maps" or path.startswith("/api/maps/"):
            status, ctype, out = self.maps.http(method, path, who)
            return response(status, ctype, out)
        if path == "/api/splats" or path.startswith("/api/splats/"):
            if method == "POST":
                origin = headers.get("origin")
                if origin and urlparse(origin).netloc != headers.get("host"):
                    return response("403 Forbidden", "application/json", b'{"error":"cross-site request"}')
            status, ctype, out = self.splats.http(method, path, query, body, who)
            return response(status, ctype, out)
        if method not in ("GET", "HEAD"):
            return response("405 Method Not Allowed", "text/plain", b"method not allowed")

        # Versioned assets: /v/<build>/js/app.js is /js/app.js. Pages load their scripts and styles
        # through the current build's prefix (and module imports are relative, so they follow), so a
        # browser never mixes a new page with a cached old script. Cloudflare gives .js/.css a 4-hour
        # browser cache whatever the origin says; with a new prefix per build that is harmless.
        versioned = False
        if path.startswith("/v/"):
            parts = path.split("/", 3)
            path = "/" + (parts[3] if len(parts) > 3 else "")
            versioned = True
        rel = "index.html" if path in ("/", "") else path.lstrip("/")
        f = (PUBLIC_DIR / rel).resolve()
        root = PUBLIC_DIR.resolve()
        if root not in f.parents or not f.is_file():
            return response("404 Not Found", "text/plain", b"not found")
        ctype = mimetypes.guess_type(str(f))[0] or "application/octet-stream"
        if ctype.startswith("text/") or ctype == "application/javascript":
            ctype += "; charset=utf-8"
        data = f.read_bytes()
        if ctype.startswith("text/html"):
            prefix = f'="/v/{BUILD_ID}/'.encode()
            for d in (b'="/js/', b'="/css/', b'="/vendor/'):
                data = data.replace(d, prefix + d[3:])
            return response("200 OK", ctype, b"" if method == "HEAD" else data, cache="no-store")
        cache = "public, max-age=31536000, immutable" if versioned else "no-cache"
        return response("200 OK", ctype, b"" if method == "HEAD" else data, cache=cache)

    async def mcp(self, method, headers, body) -> bytes:
        """MCP over streamable HTTP, JSON responses only (no server-initiated stream)."""
        who = self.auth(headers)
        if not who or who["kind"] != "agent":
            return response("401 Unauthorized", "application/json",
                            b'{"error":"agent token required (relay.py agent add NAME)"}',
                            'WWW-Authenticate: Bearer realm="teleplisence"\r\n')
        if method != "POST":
            return response("405 Method Not Allowed", "application/json", b'{"error":"POST JSON-RPC to /mcp"}', "Allow: POST\r\n")
        try:
            req = json.loads(body or b"null")
        except Exception:
            return response("400 Bad Request", "application/json",
                            b'{"jsonrpc":"2.0","id":null,"error":{"code":-32700,"message":"parse error"}}')
        name = who["user"][len(AGENT_PREFIX):]
        batch = isinstance(req, list)
        out = []
        for r in (req if batch else [req]):
            if not isinstance(r, dict) or "method" not in r:
                if isinstance(r, dict) and ("result" in r or "error" in r):
                    continue                       # a reply to us: we never ask, ignore
                out.append({"jsonrpc": "2.0", "id": None, "error": {"code": -32600, "message": "invalid request"}})
                continue
            if "id" not in r:
                continue                           # notification (e.g. notifications/initialized)
            try:
                out.append({"jsonrpc": "2.0", "id": r["id"], "result": await self.agents.rpc(name, r)})
            except ValueError as e:
                code, msg = e.args if len(e.args) == 2 else (-32602, str(e))
                out.append({"jsonrpc": "2.0", "id": r["id"], "error": {"code": code, "message": msg}})
            except (KeyError, TypeError) as e:
                out.append({"jsonrpc": "2.0", "id": r["id"], "error": {"code": -32602, "message": f"bad arguments: {e}"}})
        if not out:
            return response("202 Accepted", "application/json", b"")
        return response("200 OK", "application/json", json.dumps(out if batch else out[0]).encode())

    async def check_login(self, user: str, password: str, headers, writer):
        ip = self.client_ip(headers, writer)
        if self.limiter.blocked(ip):
            return False, "Too many attempts. Try again in a few minutes."
        stored = None if user.startswith(AGENT_PREFIX) else load_users().get(user)
        # Same work whether or not the user exists (no user enumeration by timing)
        ok = check_password(password, stored or hash_password("x"))
        if stored and ok:
            return True, ""
        self.limiter.fail(ip)
        await asyncio.sleep(1.0)
        return False, "Wrong user or password."

    async def websocket(self, reader, writer, headers, path, query):
        who = self.auth(headers)
        origin = headers.get("origin")
        # Browsers send Origin: refuse cross-site pages riding on the session cookie
        if origin and urlparse(origin).netloc != headers.get("host"):
            who = None
        if not who or who["kind"] == "agent" or (path == "/uplink" and who["kind"] != "device"):
            writer.write(response("401 Unauthorized", "text/plain", b"login required"))
            await writer.drain()
            return
        key = headers.get("sec-websocket-key", "")
        writer.write((
            "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
            f"Sec-WebSocket-Accept: {ws_accept(key)}\r\n\r\n").encode())
        await writer.drain()

        relay = self.relay
        if path == "/uplink":
            peer = Peer(writer, MAX_UPLINK_BUFFER)
            relay.set_phone(peer, who["user"])
            print(f"[relay] phone connected ({who['user']})", flush=True)
            try:
                await self.pump(reader, peer, on_text=relay.from_phone_text, on_binary=relay.from_phone_binary)
            finally:
                relay.drop_phone(peer)
                print("[relay] phone disconnected", flush=True)
            return

        if (query.get("role") or ["operator"])[0] != "operator":
            return
        if (query.get("feed") or [""])[0] == "1":
            # A cockpit's simulator feed for the server mapper (map-feed.js): stored, nothing else.
            # Not an operator: the phone doesn't see it join and simulator sharing doesn't reach it.
            if who["kind"] != "browser":
                return
            source = "sim-" + "".join(c if c.isalnum() else "_" for c in who["user"])
            peer = Peer(writer, MAX_OPERATOR_BUFFER)
            print(f"[relay] simulator feed from {who['user']} connected", flush=True)
            try:
                await self.pump(reader, peer, on_text=lambda p: self.streams.handle(source, p) if is_map_feed(p) else None)
            finally:
                # The session stays open: a reconnect within StreamStore.GAP_S carries on with it
                print(f"[relay] simulator feed from {who['user']} disconnected", flush=True)
            return
        peer = Peer(writer, MAX_OPERATOR_BUFFER)
        oid = relay.add_operator(peer, who["user"], who["kind"])
        # The cockpit decides "live" from phone_status: send the last one straight away
        peer.send(0x1, json.dumps({"type": "phone_status", "data": relay.status()}).encode())
        print(f"[relay] operator {oid} ({who['user']}) joined", flush=True)
        try:
            def on_text(p):
                if is_map_feed(p):
                    # The simulator's sensor stream for the server mapper: stored, never forwarded.
                    # Logged-in people only (not guests or agents), each user their own source.
                    if who["kind"] == "browser":
                        self.streams.handle("sim-" + "".join(c if c.isalnum() else "_" for c in who["user"]), p)
                    return
                self.agents.note_human(p)
                if relay.phone:
                    relay.to_phone({"t": "msg", "id": oid, "m": p.decode("utf-8", "replace")})
                else:
                    relay.sim_share(oid, 0x1, p)
            await self.pump(reader, peer, on_text=on_text, on_binary=lambda p: relay.sim_share(oid, 0x2, p))
        finally:
            relay.remove_operator(oid)
            print(f"[relay] operator {oid} left", flush=True)

    @staticmethod
    async def pump(reader, peer: Peer, on_text, on_binary=None):
        async def flusher():
            while not peer.closed:
                try:
                    await peer.writer.drain()
                except Exception:
                    peer.closed = True
                    return
                await asyncio.sleep(0.02)
        fl = asyncio.ensure_future(flusher())
        try:
            while not peer.closed:
                op, payload = await asyncio.wait_for(ws_read(reader), timeout=60)
                if op == 0x8:
                    peer.send(0x8, b"")
                    break
                if op == 0x9:
                    peer.send(0xA, payload)
                elif op == 0x1:
                    on_text(payload)
                elif op == 0x2 and on_binary:
                    on_binary(payload)
        except (asyncio.IncompleteReadError, asyncio.TimeoutError, ConnectionError, ValueError):
            pass
        finally:
            peer.closed = True
            fl.cancel()


class TurnCredentials:
    """
    Short-lived TURN credentials from Cloudflare Realtime TURN, for calls between networks where
    peer-to-peer can't connect (carrier NAT on 4G, strict hotel / office Wi-Fi). The key lives in
    the data volume (relay.py turn set), never in the page; browsers only ever get credentials that
    expire in a day. Cached until 2 h before expiry. Without a key: the static ICE list (STUN).
    """

    def __init__(self, fallback):
        self.fallback = fallback
        self.cached = None
        self.expires = 0.0
        self.lock = asyncio.Lock()

    @staticmethod
    def key():
        try:
            k = json.loads(TURN_FILE.read_text())
            if k.get("keyId") and k.get("token"):
                return k
        except (OSError, ValueError):
            pass
        kid, tok = os.environ.get("RELAY_TURN_KEY_ID"), os.environ.get("RELAY_TURN_KEY_TOKEN")
        return {"keyId": kid, "token": tok} if kid and tok else None

    @staticmethod
    def _fetch(k):
        import urllib.error
        import urllib.request
        req = urllib.request.Request(
            f"https://rtc.live.cloudflare.com/v1/turn/keys/{k['keyId']}/credentials/generate-ice-servers",
            data=json.dumps({"ttl": TURN_TTL_S}).encode(), method="POST",
            # A User-Agent of our own: Cloudflare refuses Python's default one (error 1010)
            headers={"Authorization": f"Bearer {k['token']}", "Content-Type": "application/json",
                     "User-Agent": "teleplisence-relay/1"})
        try:
            with urllib.request.urlopen(req, timeout=8) as r:
                servers = json.loads(r.read()).get("iceServers") or []
        except urllib.error.HTTPError as e:
            raise RuntimeError(f"HTTP {e.code}: {e.read()[:200].decode(errors='replace').strip()}") from None
        # Port 53 is blocked by browsers and only makes ICE wait for a timeout
        for srv in servers:
            urls = srv.get("urls")
            if isinstance(urls, list):
                srv["urls"] = [u for u in urls if ":53?" not in u and not u.endswith(":53")]
        return servers

    async def get(self):
        k = self.key()
        if not k:
            return self.fallback
        async with self.lock:
            if self.cached and time.time() < self.expires - 2 * 3600:
                return self.cached
            try:
                self.cached = await asyncio.to_thread(self._fetch, k)
                self.expires = time.time() + TURN_TTL_S
                print(f"[relay] TURN credentials renewed ({sum(len(s.get('urls') or []) for s in self.cached)} urls)", flush=True)
            except Exception as e:  # noqa: BLE001 - any failure: STUN only, try again next call
                print(f"[relay] TURN credentials failed: {e}", flush=True)
                return self.cached if self.cached and time.time() < self.expires else self.fallback
            return self.cached


async def keepalive(relay: Relay):
    """Pings every 20 s so idle sockets survive Cloudflare's 100 s idle timeout."""
    while True:
        await asyncio.sleep(20)
        for p in list(relay.operators.values()) + ([relay.phone] if relay.phone else []):
            p.send(0x9, b"")


async def serve(host: str, port: int):
    ice = json.loads(os.environ.get("RELAY_ICE_SERVERS", "[]")) or [{"urls": "stun:stun.cloudflare.com:3478"}]
    relay = Relay()
    server = Server(relay, Sessions(load_secret()), TurnCredentials(ice))
    print(f"[relay] calls: {'STUN + Cloudflare TURN' if TurnCredentials.key() else 'STUN only (add TURN: relay.py turn set KEY_ID)'}", flush=True)
    if not load_users():
        print(f"[relay] WARNING: no users yet. Add one: docker compose exec relay python relay.py user add NAME", flush=True)
    srv = await asyncio.start_server(server.handle, host, port, limit=1 << 20)
    asyncio.ensure_future(keepalive(relay))
    asyncio.ensure_future(server.agents.watch())
    print(f"[relay] serving {PUBLIC_DIR} (build {BUILD_ID}) on {host}:{port}", flush=True)
    stop = asyncio.Event()
    import signal
    for sig in (signal.SIGTERM, signal.SIGINT):   # PID 1 in a container ignores SIGTERM by default
        asyncio.get_running_loop().add_signal_handler(sig, stop.set)
    async with srv:
        await stop.wait()
    print("[relay] stopped", flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd")
    s = sub.add_parser("serve")
    s.add_argument("--host", default="0.0.0.0")
    s.add_argument("--port", type=int, default=int(os.environ.get("RELAY_PORT", "8080")))
    u = sub.add_parser("user", help="manage users")
    u.add_argument("action", choices=["add", "remove", "list"])
    u.add_argument("name", nargs="?")
    u.add_argument("--password-stdin", action="store_true", help="read the password from stdin")
    a = sub.add_parser("agent", help="AI agent tokens for the /mcp endpoint")
    a.add_argument("action", choices=["add", "remove", "list"])
    a.add_argument("name", nargs="?")
    a.add_argument("--days", type=int, default=AGENT_SESSION_DAYS, help="token lifetime (default %(default)s)")
    t = sub.add_parser("turn", help="Cloudflare Realtime TURN key for calls across networks")
    t.add_argument("action", choices=["set", "remove", "test"])
    t.add_argument("key_id", nargs="?")
    t.add_argument("--token-stdin", action="store_true", help="read the API token from stdin")
    args = ap.parse_args()

    if args.cmd == "turn":
        if args.action == "remove":
            TURN_FILE.unlink(missing_ok=True)
            print("TURN key removed: calls use STUN only")
        elif args.action == "set":
            if not args.key_id:
                sys.exit("usage: relay.py turn set KEY_ID   (then paste the API token)")
            tok = sys.stdin.readline().strip() if args.token_stdin else getpass.getpass("TURN key API token: ").strip()
            DATA_DIR.mkdir(parents=True, exist_ok=True)
            TURN_FILE.write_text(json.dumps({"keyId": args.key_id.strip(), "token": tok}))
            os.chmod(TURN_FILE, 0o600)
            print("saved; testing…")
            args.action = "test"
        if args.action == "test":
            k = TurnCredentials.key()
            if not k:
                sys.exit("no TURN key set")
            try:
                servers = TurnCredentials._fetch(k)
                print("OK:", ", ".join(u for s in servers for u in (s.get("urls") or [])))
            except Exception as e:  # noqa: BLE001
                sys.exit(f"failed: {e}")
        return

    if args.cmd == "agent":
        users = load_users()
        if args.action == "list":
            print("\n".join(sorted(u[len(AGENT_PREFIX):] for u in users if u.startswith(AGENT_PREFIX))) or "(no agents)")
            return
        if not args.name or not all(c.isalnum() or c in "-_." for c in args.name):
            sys.exit(f"usage: relay.py agent {args.action} NAME   (letters, digits, - _ .)")
        key = AGENT_PREFIX + args.name
        if args.action == "remove":
            users.pop(key, None)
            save_users(users)
            print(f"removed agent {args.name} (its token stops working now)")
            return
        # A random unguessable hash: no password logs in as an agent; re-adding revokes the old token
        users[key] = hash_password(secrets.token_urlsafe(32))
        save_users(users)
        tok = Sessions(load_secret()).issue(key, "agent", max(1, args.days) * 86400)
        print(f"agent {args.name}: token valid {max(1, args.days)} days (shown once; `agent add` again replaces it)")
        print(tok)
        return

    if args.cmd == "user":
        users = load_users()
        if args.action == "list":
            print("\n".join(sorted(u for u in users if not u.startswith(AGENT_PREFIX))) or "(no users)")
        elif args.action == "remove":
            users.pop(args.name, None)
            save_users(users)
            print(f"removed {args.name} (their sessions are now invalid)")
        else:
            if not args.name or args.name.startswith(AGENT_PREFIX):
                sys.exit("usage: relay.py user add NAME")
            pw = sys.stdin.readline().rstrip("\n") if args.password_stdin else getpass.getpass(f"password for {args.name}: ")
            if len(pw) < 10:
                sys.exit("use at least 10 characters")
            users[args.name] = hash_password(pw)
            save_users(users)
            print(f"saved {args.name} (existing sessions for this user are now invalid)")
        return
    asyncio.run(serve(getattr(args, "host", "0.0.0.0"), getattr(args, "port", 8080)))


if __name__ == "__main__":
    main()
