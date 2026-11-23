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
import hashlib
import hmac
import html
import json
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
            n = min(int(headers.get("content-length", "0") or 0), 16384)
            body = await reader.readexactly(n) if n else b""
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

        who = self.auth(headers)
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
        if path == "/api/whoami":
            return response("200 OK", "application/json", json.dumps(who).encode())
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

    async def check_login(self, user: str, password: str, headers, writer):
        ip = self.client_ip(headers, writer)
        if self.limiter.blocked(ip):
            return False, "Too many attempts. Try again in a few minutes."
        stored = load_users().get(user)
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
        if not who or (path == "/uplink" and who["kind"] != "device"):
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
        peer = Peer(writer, MAX_OPERATOR_BUFFER)
        oid = relay.add_operator(peer, who["user"], who["kind"])
        # The cockpit decides "live" from phone_status: send the last one straight away
        peer.send(0x1, json.dumps({"type": "phone_status", "data": relay.status()}).encode())
        print(f"[relay] operator {oid} ({who['user']}) joined", flush=True)
        try:
            def on_text(p):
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

    if args.cmd == "user":
        users = load_users()
        if args.action == "list":
            print("\n".join(sorted(users)) or "(no users)")
        elif args.action == "remove":
            users.pop(args.name, None)
            save_users(users)
            print(f"removed {args.name} (their sessions are now invalid)")
        else:
            if not args.name:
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
