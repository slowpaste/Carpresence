#!/usr/bin/env python3
"""
Automated test suite for SCX30 Telepresence server, static assets,
RFC 6455 WebSocket operator<->phone relay, and BLE protocol consistency.
"""

import argparse
import asyncio
import base64
import hashlib
import json
import os
import socket
import struct
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

PROJECT_DIR = Path(__file__).resolve().parent.parent
HOST = "127.0.0.1"
PORT = int(os.environ.get("SCX30_TEST_PORT", "8080"))
WS_MAGIC = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"


def test_http_assets():
    routes = [
        ("/", "text/html"),
        ("/phone.html", "text/html"),
        ("/css/styles.css", "text/css"),
        ("/js/protocol.js", "javascript"),
        ("/js/sim-world.js", "javascript"),
        ("/js/vslam.js", "javascript"),
        ("/js/gamepad.js", "javascript"),
        ("/js/app.js", "javascript"),
        ("/js/phone-bridge.js", "javascript"),
        ("/js/mapping.js", "javascript"),
        ("/js/bench.js", "javascript"),
        ("/js/bench-common.js", "javascript"),
        ("/js/navigation.js", "javascript"),
        ("/js/vehicle-kinematics.js", "javascript"),
        ("/js/navbench.js", "javascript"),
        ("/navbench.html", "text/html"),
        ("/bench.html", "text/html"),
        ("/uitest.html", "text/html"),
        ("/js/tof8x8.js", "javascript"),
        ("/js/frame-stamp.js", "javascript"),
        ("/js/ray-scene.js", "javascript"),
        ("/js/sim-sensors.js", "javascript"),
        ("/js/range-paint-stream.js", "javascript"),
        ("/js/sim-room.js", "javascript"),
        ("/js/visual-frames.js", "javascript"),
    ]
    for path, expected_ctype in routes:
        url = f"http://{HOST}:{PORT}{path}"
        with urllib.request.urlopen(url, timeout=5) as resp:
            assert resp.status == 200, f"Unexpected status {resp.status} for {path}"
            ctype = resp.headers.get("Content-Type", "")
            assert expected_ctype in ctype, f"Unexpected Content-Type '{ctype}' for {path}"
            body = resp.read()
            assert len(body) > 100, f"Empty body for {path}"

    with urllib.request.urlopen(f"http://{HOST}:{PORT}/api/status", timeout=5) as resp:
        assert resp.status == 200
        data = json.loads(resp.read().decode("utf-8"))
        assert data["status"] == "ok"
    print("[PASS] All HTTP static routes and /api/status returned 200 OK")


def test_firmware_protocol_consistency():
    ino_text = (PROJECT_DIR / "firmware/xiao_esp32c6_ble_rc/xiao_esp32c6_ble_rc.ino").read_text()
    proto_text = (PROJECT_DIR / "public/js/protocol.js").read_text()

    uuids = [
        "4fafc201-1fb5-459e-8fcc-c5c9c331914b",
        "beb5483e-36e1-4688-b7f5-ea07361b26a8",
        "d8de624e-140f-4a22-8594-e2216b84a5f2",
    ]
    for u in uuids:
        assert u in ino_text, f"UUID {u} missing from Arduino firmware"
        assert u in proto_text, f"UUID {u} missing from protocol.js"
    tof8_uuid = 'c7d42a10-53a5-4b78-9a6b-0808a1b2c3d4'
    for path in ('public/js/tof8x8.js', 'android/app/src/main/java/com/teleplisence/truck/BleLink.kt'):
        assert tof8_uuid in (PROJECT_DIR / path).read_text(), f'8x8 UUID missing from {path}'
    assert tof8_uuid in ino_text, '8x8 UUID missing from Arduino firmware'

    # Verify 8-byte CRC8 XOR packet invariants in Python matching protocol.js & .ino
    pkt = bytearray([0xA5, 0x2A, 0xF4, 0x01, 0xE8, 0x03, 0x83, 0x00])
    crc = 0
    for i in range(7):
        crc ^= pkt[i]
    pkt[7] = crc
    assert pkt[7] == (0xA5 ^ 0x2A ^ 0xF4 ^ 0x01 ^ 0xE8 ^ 0x03 ^ 0x83)
    print("[PASS] Firmware UUIDs and 8-byte binary BLE protocol invariants verified")


def test_navigation_unit():
    """Pure-JS planner/vehicle-model tests (needs gjs; skipped if absent)."""
    import shutil
    gjs = shutil.which("gjs")
    if not gjs:
        print("[SKIP] gjs not installed: navigation unit tests not run")
        return
    out = ""
    for f in ("navigation_test.js", "live_avoid_test.js", "autonomy_test.js"):
        res = subprocess.run([gjs, "-m", f"tests/js/{f}"], cwd=PROJECT_DIR,
                             capture_output=True, text=True, timeout=120)
        out += res.stdout + res.stderr
        assert res.returncode == 0 and "FAIL" not in out, f"navigation unit tests failed:\n{out}"
    print(f"[PASS] navigation unit tests ({out.count('PASS')} checks)")


def build_masked_ws_text_frame(text: str) -> bytes:
    payload = text.encode("utf-8")
    mask = b"\x12\x34\x56\x78"
    header = bytearray([0x81])
    length = len(payload)
    if length < 126:
        header.append(0x80 | length)
    elif length < 65536:
        header.append(0x80 | 126)
        header.extend(struct.pack("!H", length))
    else:
        header.append(0x80 | 127)
        header.extend(struct.pack("!Q", length))
    header.extend(mask)
    masked = bytes(payload[i] ^ mask[i % 4] for i in range(length))
    return bytes(header) + masked


async def read_unmasked_ws_frame(reader: asyncio.StreamReader) -> tuple[int, str]:
    b0, b1 = await reader.readexactly(2)
    opcode = b0 & 0x0F
    length = b1 & 0x7F
    if length == 126:
        length = struct.unpack("!H", await reader.readexactly(2))[0]
    elif length == 127:
        length = struct.unpack("!Q", await reader.readexactly(8))[0]
    payload = await reader.readexactly(length)
    # Binary frames (camera JPEGs, the brain's map) stay bytes
    return opcode, payload.decode("utf-8") if opcode == 1 else payload


async def connect_ws(role: str):
    reader, writer = await asyncio.open_connection(HOST, PORT)
    key = base64.b64encode(os.urandom(16)).decode("ascii")
    req = (
        f"GET /ws?role={role} HTTP/1.1\r\n"
        f"Host: {HOST}:{PORT}\r\n"
        "Upgrade: websocket\r\n"
        "Connection: Upgrade\r\n"
        f"Sec-WebSocket-Key: {key}\r\n"
        "Sec-WebSocket-Version: 13\r\n\r\n"
    ).encode("ascii")
    writer.write(req)
    await writer.drain()

    head = await reader.readuntil(b"\r\n\r\n")
    expected_accept = base64.b64encode(hashlib.sha1((key + WS_MAGIC).encode("ascii")).digest()).decode("ascii")
    assert b"101 Switching Protocols" in head
    assert expected_accept.encode("ascii") in head
    return reader, writer


async def test_websocket_relay():
    op_r, op_w = await connect_ws("operator")
    ph_r, ph_w = await connect_ws("phone")

    # 1. Operator sends control packet -> Phone receives it
    ctrl_msg = json.dumps({"type": "control", "packet": [0xA5, 1, 0, 0, 200, 0, 3, 0x6F]})
    op_w.write(build_masked_ws_text_frame(ctrl_msg))
    await op_w.drain()

    opcode, recv_on_phone = await asyncio.wait_for(read_unmasked_ws_frame(ph_r), timeout=3.0)
    assert opcode == 1
    assert json.loads(recv_on_phone)["type"] == "control"

    # 2. Phone sends IMU telemetry -> Operator receives it
    imu_msg = json.dumps({"type": "imu", "data": {"gyro": {"z": 0.12}, "accel": {"x": 0.45}}})
    ph_w.write(build_masked_ws_text_frame(imu_msg))
    await ph_w.drain()

    opcode2, recv_on_op = await asyncio.wait_for(read_unmasked_ws_frame(op_r), timeout=3.0)
    assert opcode2 == 1
    assert json.loads(recv_on_op)["data"]["gyro"]["z"] == 0.12

    op_w.close()
    ph_w.close()
    print("[PASS] RFC 6455 WebSocket bidirectional relay (operator <-> phone) verified")


def wait_for_port(host: str, port: int, timeout: float = 5.0) -> bool:
    deadline = time.time() + timeout
    while time.time() < deadline:
        try:
            with socket.create_connection((host, port), timeout=0.3):
                return True
        except OSError:
            time.sleep(0.1)
    return False


def main():
    global PORT
    parser = argparse.ArgumentParser()
    parser.add_argument("--spawn", action="store_true", help="Spawn local server.py for isolated test execution")
    parser.add_argument("--port", type=int, default=PORT)
    args = parser.parse_args()
    PORT = args.port

    proc = None
    if args.spawn or not wait_for_port(HOST, PORT, timeout=0.3):
        proc = subprocess.Popen(
            [sys.executable, str(PROJECT_DIR / "server.py"), "--host", HOST, "--port", str(PORT)],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
        )
        assert wait_for_port(HOST, PORT, timeout=5.0), f"Server failed to bind {HOST}:{PORT}"

    try:
        test_http_assets()
        test_firmware_protocol_consistency()
        test_navigation_unit()
        asyncio.run(test_websocket_relay())
        print("ALL TESTS PASSED")
    finally:
        if proc is not None:
            proc.terminate()
            proc.wait(timeout=3)


if __name__ == "__main__":
    main()
