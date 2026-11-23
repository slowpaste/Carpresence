#!/usr/bin/env python3
"""
Zero-dependency Python 3 asyncio HTTP static server & RFC 6455 WebSocket relay
for Axial SCX30 + Bluefox NX1 + Seeed Studio XIAO ESP32-C6 Telepresence.
"""

import argparse
import asyncio
import base64
import hashlib
import json
import time
import mimetypes
import os
import ssl
import struct
import subprocess
from pathlib import Path
from urllib.parse import parse_qs, urlparse
from live_splat import LiveSplats

PROJECT_DIR = Path(__file__).resolve().parent
PUBLIC_DIR = PROJECT_DIR / "public"
WS_MAGIC = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"

mimetypes.add_type("application/javascript", ".js")
mimetypes.add_type("text/css", ".css")
mimetypes.add_type("application/json", ".json")
mimetypes.add_type("application/wasm", ".wasm")


class RelayHub:
    def __init__(self):
        self.operators: set[asyncio.StreamWriter] = set()
        self.phones: set[asyncio.StreamWriter] = set()
        # SLAM + navigation brain (public/brain.html) running on this machine instead of the phone
        self.brains: set[asyncio.StreamWriter] = set()
        # Passive listeners (test harnesses): hear what operators send, like a phone, but don't count
        # as a truck on the link (simulator sharing stays on)
        self.listeners: set[asyncio.StreamWriter] = set()

    def register(self, role: str, writer: asyncio.StreamWriter):
        if role == "phone":
            self.phones.add(writer)
        elif role == "brain":
            self.brains.add(writer)
        elif role == "listener":
            self.listeners.add(writer)
        else:
            self.operators.add(writer)
        asyncio.ensure_future(self.notify_brains())

    def unregister(self, role: str, writer: asyncio.StreamWriter):
        self.phones.discard(writer)
        self.operators.discard(writer)
        self.brains.discard(writer)
        self.listeners.discard(writer)
        asyncio.ensure_future(self.notify_brains())

    async def notify_brains(self):
        # The brain only drives autonomously while an operator is connected
        if not self.brains:
            return
        msg = json.dumps({"type": "phone_status", "data": {"clients": {"operators": len(self.operators), "brains": len(self.brains)}}})
        frame = build_ws_frame(0x1, msg.encode())
        for w in list(self.brains):
            try:
                w.write(frame)
            except Exception:
                self.brains.discard(w)

    def status_dict(self) -> dict:
        return {
            "status": "ok",
            "operators_connected": len(self.operators),
            "phones_connected": len(self.phones),
            "brains_connected": len(self.brains),
        }

    async def relay(self, sender_role: str, opcode: int, payload: bytes, sender=None):
        if sender_role == "operator":
            targets = self.phones | self.brains | self.listeners
            # No phone: simulator sharing between operators (see SIM_SHARE_TYPES)
            if not self.phones and is_sim_share(opcode, payload):
                targets = targets | {w for w in self.operators if w is not sender}
        elif sender_role == "phone":
            targets = self.operators | self.brains
        else:  # brain: state/map to operators, control frames to the phone bridge
            targets = self.operators | self.phones
        frame = build_ws_frame(opcode, payload)
        dead = []
        for writer in list(targets):
            try:
                writer.write(frame)
                await writer.drain()
            except Exception:
                dead.append(writer)
        for w in dead:
            targets.discard(w)


# Simulator sharing (public/js/sim-share.js): while no phone is connected, a cockpit running the
# simulator publishes it like a truck (brain_state, brain_model, map, camera JPEGs) and VR viewers
# (vr.html) send it goals and driving; operators pass these to each other. Text messages are
# limited to these types; binary (map, JPEG) passes as is.
SIM_SHARE_TYPES = (b'"brain_state"', b'"brain_model"', b'"brain_event"', b'"brain_cmd"', b'"control"', b'"honk"', b'"sim_watch"')


def is_sim_share(opcode: int, payload: bytes) -> bool:
    if opcode == 0x2:
        return True
    head = payload[:40]
    return head.startswith(b'{"type":') and any(t in head for t in SIM_SHARE_TYPES)


def build_ws_frame(opcode: int, payload: bytes) -> bytes:
    header = bytearray([0x80 | (opcode & 0x0F)])
    length = len(payload)
    if length < 126:
        header.append(length)
    elif length < 65536:
        header.append(126)
        header.extend(struct.pack("!H", length))
    else:
        header.append(127)
        header.extend(struct.pack("!Q", length))
    return bytes(header) + payload


async def read_ws_frame(reader: asyncio.StreamReader):
    first_two = await reader.readexactly(2)
    b0, b1 = first_two[0], first_two[1]
    opcode = b0 & 0x0F
    masked = (b1 & 0x80) != 0
    length = b1 & 0x7F

    if length == 126:
        length = struct.unpack("!H", await reader.readexactly(2))[0]
    elif length == 127:
        length = struct.unpack("!Q", await reader.readexactly(8))[0]

    if length > 8 * 1024 * 1024:
        raise ValueError("WebSocket frame too large")

    mask_key = await reader.readexactly(4) if masked else b""
    payload = bytearray(await reader.readexactly(length))
    if masked:
        for i in range(length):
            payload[i] ^= mask_key[i % 4]

    return opcode, bytes(payload)


def http_response(status_code: int, reason: str, content_type: str, body: bytes) -> bytes:
    headers = (
        f"HTTP/1.1 {status_code} {reason}\r\n"
        f"Content-Type: {content_type}\r\n"
        f"Content-Length: {len(body)}\r\n"
        "Cache-Control: no-store\r\n"
        "Connection: close\r\n\r\n"
    ).encode("ascii")
    return headers + body


async def handle_websocket(reader: asyncio.StreamReader, writer: asyncio.StreamWriter, headers: dict, query: dict, hub: RelayHub):
    ws_key = headers.get("sec-websocket-key")
    if not ws_key:
        writer.write(http_response(400, "Bad Request", "text/plain", b"Missing Sec-WebSocket-Key"))
        await writer.drain()
        return

    accept = base64.b64encode(hashlib.sha1((ws_key + WS_MAGIC).encode("ascii")).digest()).decode("ascii")
    handshake = (
        "HTTP/1.1 101 Switching Protocols\r\n"
        "Upgrade: websocket\r\n"
        "Connection: Upgrade\r\n"
        f"Sec-WebSocket-Accept: {accept}\r\n\r\n"
    ).encode("ascii")
    writer.write(handshake)
    await writer.drain()

    role = (query.get("role") or ["operator"])[0]
    if role not in ("operator", "phone", "brain", "listener"):
        role = "operator"

    hub.register(role, writer)
    try:
        while True:
            opcode, payload = await read_ws_frame(reader)
            if opcode == 0x8:  # Close
                try:
                    writer.write(build_ws_frame(0x8, b""))
                    await writer.drain()
                except Exception:
                    pass
                break
            elif opcode == 0x9:  # Ping -> Pong
                writer.write(build_ws_frame(0xA, payload))
                await writer.drain()
            elif opcode in (0x1, 0x2) and role == "listener":
                continue  # listeners only listen
            elif opcode in (0x1, 0x2):  # Text or Binary
                # Lag measurement (cockpit driving aids): answered here with this machine's clock,
                # like the phone app does, and not relayed
                if opcode == 0x1 and payload.startswith(b'{"type":"ping"'):
                    try:
                        ping = json.loads(payload)
                        pong = {"type": "pong", "id": ping.get("id"), "t": ping.get("t"), "phone": int(time.time() * 1000)}
                        writer.write(build_ws_frame(0x1, json.dumps(pong).encode()))
                        await writer.drain()
                        continue
                    except (ValueError, AttributeError):
                        pass
                await hub.relay(role, opcode, payload, writer)
    except (asyncio.IncompleteReadError, ConnectionResetError, BrokenPipeError):
        pass
    finally:
        hub.unregister(role, writer)


async def handle_client(reader: asyncio.StreamReader, writer: asyncio.StreamWriter, hub: RelayHub, splats=None):
    try:
        raw_head = await asyncio.wait_for(reader.readuntil(b"\r\n\r\n"), timeout=10.0)
    except Exception:
        writer.close()
        return

    lines = raw_head.decode("latin1").split("\r\n")
    if not lines or not lines[0]:
        writer.close()
        return

    parts = lines[0].split(" ")
    if len(parts) < 2:
        writer.close()
        return

    method, raw_target = parts[0], parts[1]
    headers = {}
    for line in lines[1:]:
        if ":" in line:
            k, v = line.split(":", 1)
            headers[k.strip().lower()] = v.strip()

    parsed = urlparse(raw_target)
    path = parsed.path
    query = parse_qs(parsed.query)

    if path.startswith('/api/splat/'):
        try:
            if not splats:
                code, ctype, data = 503, 'application/json', json.dumps({'enabled': False, 'error': 'Start server.py with --brush PATH to enable live splatting'}).encode()
            elif headers.get('origin') and urlparse(headers['origin']).netloc != headers.get('host'):
                code, ctype, data = 403, 'application/json', b'{"error":"same-origin requests only"}'
            else:
                length = int(headers.get('content-length', '0'))
                if not 0 <= length <= 12 * 1024 * 1024:
                    raise ValueError('request too large')
                body = await asyncio.wait_for(reader.readexactly(length), timeout=20) if length else b''
                code, ctype, data = await splats.request(method, path[len('/api/splat/'):].split('/'), body)
        except (ValueError, TypeError, KeyError, asyncio.IncompleteReadError, asyncio.TimeoutError) as e:
            code, ctype, data = 400, 'application/json', json.dumps({'error': str(e)}).encode()
        writer.write(http_response(code, 'OK' if code == 200 else 'Request Failed', ctype, data))
        await writer.drain()
        writer.close()
        return

    if path == "/ws" and headers.get("upgrade", "").lower() == "websocket":
        await handle_websocket(reader, writer, headers, query, hub)
        try:
            writer.close()
        except Exception:
            pass
        return

    if path == "/api/status":
        body = json.dumps(hub.status_dict()).encode("utf-8")
        writer.write(http_response(200, "OK", "application/json", body))
        await writer.drain()
        writer.close()
        return

    if method not in ("GET", "HEAD"):
        writer.write(http_response(405, "Method Not Allowed", "text/plain", b"Method Not Allowed"))
        await writer.drain()
        writer.close()
        return

    rel_path = "index.html" if path == "/" else path.lstrip("/")
    target = (PUBLIC_DIR / rel_path).resolve()
    if PUBLIC_DIR.resolve() not in target.parents and target != PUBLIC_DIR.resolve():
        writer.write(http_response(403, "Forbidden", "text/plain", b"Forbidden"))
        await writer.drain()
        writer.close()
        return

    if not target.is_file():
        writer.write(http_response(404, "Not Found", "text/plain", b"Not Found"))
        await writer.drain()
        writer.close()
        return

    ctype, _ = mimetypes.guess_type(str(target))
    content_type = ctype or "application/octet-stream"
    if content_type.startswith("text/") or content_type in ("application/javascript", "application/json"):
        content_type += "; charset=utf-8"

    data = target.read_bytes() if method == "GET" else b""
    writer.write(http_response(200, "OK", content_type, data))
    await writer.drain()
    writer.close()


def ensure_self_signed_cert() -> tuple[Path, Path]:
    cert_dir = PROJECT_DIR / ".certs"
    cert_dir.mkdir(exist_ok=True)
    cert_file = cert_dir / "cert.pem"
    key_file = cert_dir / "key.pem"
    if not cert_file.exists() or not key_file.exists():
        subprocess.run(
            [
                "openssl", "req", "-x509", "-newkey", "rsa:2048",
                "-keyout", str(key_file), "-out", str(cert_file),
                "-days", "365", "-nodes", "-subj", "/CN=scx30-telepresence.local",
            ],
            check=True,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
    return cert_file, key_file


async def run_server(host: str, port: int, use_https: bool, brush=None, splat_steps=400, splat_max=100000):
    hub = RelayHub()
    splats = LiveSplats(PROJECT_DIR / 'runs' / 'splats', brush, splat_steps, splat_max) if brush else None
    ssl_ctx = None
    if use_https:
        cert_file, key_file = ensure_self_signed_cert()
        ssl_ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        ssl_ctx.load_cert_chain(certfile=str(cert_file), keyfile=str(key_file))

    server = await asyncio.start_server(
        lambda r, w: handle_client(r, w, hub, splats),
        host=host,
        port=port,
        ssl=ssl_ctx,
    )
    scheme = "https" if use_https else "http"
    print(f"[SCX30 Server] Listening on {scheme}://{host}:{port} (serving {PUBLIC_DIR})")
    try:
        async with server:
            await server.serve_forever()
    finally:
        if splats:
            await splats.close()


def main():
    parser = argparse.ArgumentParser(description="SCX30 Telepresence Server & WebSocket Relay")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--https", action="store_true", help="Enable HTTPS/WSS using a local self-signed cert (needed for WebBluetooth on mobile)")
    parser.add_argument('--brush', help='Brush 0.3 executable; enables same-origin live mapping API')
    parser.add_argument('--splat-steps', type=int, default=400, help='Brush steps per live batch (default 400)')
    parser.add_argument('--splat-max', type=int, default=100000, help='Maximum live Gaussians (default 100000)')
    args = parser.parse_args()
    if args.brush and not Path(args.brush).is_file():
        parser.error('--brush must point to an existing Brush executable')
    if not 200 <= args.splat_steps <= 10000 or not 1000 <= args.splat_max <= 200000:
        parser.error('splat steps must be 200..10000; splat max must be 1000..200000')

    try:
        asyncio.run(run_server(args.host, args.port, args.https, args.brush, args.splat_steps, args.splat_max))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
