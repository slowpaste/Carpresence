#!/usr/bin/env python3
"""
End-to-end test of the relay's AI agent endpoint (/mcp) with a fake truck phone on /uplink.

Starts relay.py on a spare port with a temporary data folder, adds a phone user and an agent,
connects a stand-in phone that answers like the brain (brain_state, MAP2 map, JPEG frames, goals
that arrive after a second), then checks auth, every tool, people-first refusals and the dead-man
rule. Standard library only:  python3 tests/relay_agent_test.py
"""

import base64
import json
import os
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PORT = int(os.environ.get("AGENT_TEST_PORT", "18291"))
BASE = f"http://127.0.0.1:{PORT}"
FAILS = []


def check(cond, what):
    print(("  ok   " if cond else "  FAIL ") + what, flush=True)
    if not cond:
        FAILS.append(what)


# --- a tiny WebSocket client ------------------------------------------------------------------

class WS:
    def __init__(self, path, token):
        self.s = socket.create_connection(("127.0.0.1", PORT), 5)
        key = base64.b64encode(os.urandom(16)).decode()
        self.s.sendall((f"GET {path} HTTP/1.1\r\nHost: 127.0.0.1:{PORT}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                        f"Authorization: Bearer {token}\r\nSec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n").encode())
        buf = b""
        while b"\r\n\r\n" not in buf:
            d = self.s.recv(4096)
            if not d:
                break
            buf += d
        self.status = buf.split(b"\r\n", 1)[0].decode()
        self.buf = buf.split(b"\r\n\r\n", 1)[1] if b"\r\n\r\n" in buf else b""
        self.s.settimeout(None)        # quiet spells are normal (e.g. while AI mode is off)
        self.lock = threading.Lock()

    @property
    def ok(self):
        return " 101 " in self.status

    def _need(self, n):
        while len(self.buf) < n:
            d = self.s.recv(65536)
            if not d:
                raise ConnectionError
            self.buf += d
        out, self.buf = self.buf[:n], self.buf[n:]
        return out

    def recv(self):
        b0, b1 = self._need(2)
        n = b1 & 0x7F
        if n == 126:
            n = struct.unpack(">H", self._need(2))[0]
        elif n == 127:
            n = struct.unpack(">Q", self._need(8))[0]
        return b0 & 0x0F, self._need(n)

    def send(self, data, opcode=0x1):
        if isinstance(data, (dict, list)):
            data = json.dumps(data).encode()
        m = os.urandom(4)
        n = len(data)
        h = bytes([0x80 | opcode]) + (bytes([0x80 | n]) if n < 126 else bytes([0x80 | 126]) + struct.pack(">H", n)
                                      if n < 65536 else bytes([0x80 | 127]) + struct.pack(">Q", n))
        with self.lock:
            self.s.sendall(h + m + bytes(b ^ m[i % 4] for i, b in enumerate(data)))

    def close(self):
        try:
            self.s.close()
        except Exception:
            pass


# --- the stand-in phone -----------------------------------------------------------------------

def fake_map():
    """A 40×30 MAP2 grid (5 cm cells) around the origin: free inside, a wall along the top."""
    w, h, gx0, gy0 = 40, 30, 150, 150
    lo, hmm = [], []
    for gy in range(h):
        for gx in range(w):
            wall = gy >= h - 2
            lo.append(60 if wall else -40)
            hmm.append(300 if wall else 0)
    head = struct.pack("<IIffIIIIffffIIIIf", 0x3250414D, 7, 0.0, 0.0, gx0, gy0, w, h,
                       -0.5, 1.5, -0.5, 1.0, 0, 0, 0, 0, 0.0)
    assert len(head) == 68
    return head + struct.pack(f"<{w * h}b", *lo) + struct.pack(f"<{w * h}h", *hmm) + struct.pack(f"<{w * h}h", *([-32768] * w * h))


JPEG = bytes.fromhex("ffd8ffe000104a46494600010100000100010000ffd9")


class Phone:
    def __init__(self, token):
        self.ws = WS("/uplink", token)
        self.cmds = []                 # (operator id, message) from operators
        self.ops = set()
        self.pose = {"x": 0.0, "y": 0.0, "z": 0.0, "theta": 0.0, "v": 0.0}
        self.goal = None
        self.arrive_at = None
        self.result = None
        self.alive = True
        self.video_off = set()
        self.face = []                 # agent_face messages for the screen
        self.follow = None
        threading.Thread(target=self.reader, daemon=True).start()
        threading.Thread(target=self.ticker, daemon=True).start()

    def reader(self):
        try:
            while self.alive:
                op, d = self.ws.recv()
                if op != 1:
                    continue
                env = json.loads(d)
                if env.get("t") == "join":
                    self.ops.add(env["id"])
                elif env.get("t") == "leave":
                    self.ops.discard(env["id"])
                    self.cmds.append((env["id"], {"type": "_leave"}))
                elif env.get("t") == "msg":
                    m = json.loads(env["m"])
                    self.cmds.append((env["id"], m))
                    if m.get("type") == "agent_face":
                        self.face.append(m)
                        reply = None
                        if "say" in m:
                            reply = {"type": "agent_said", "id": m["id"], "spoken": True, "replaced": False, "ms": 1200}
                        elif m.get("mood") == "surprised":
                            reply = {"type": "agent_felt", "kind": "toppled"}
                        elif "listen" in m:
                            reply = {"type": "agent_heard", "id": m["listen"]["id"], "text": "hello truck"}
                        if reply:
                            self.ws.send({"to": env["id"], "m": json.dumps(reply)})
                    if m.get("type") == "video":
                        (self.video_off.discard if m.get("on", True) else self.video_off.add)(env["id"])
                    if m.get("type") == "brain_cmd" and m.get("cmd") == "goto":
                        self.goal, self.result, self.arrive_at = {"x": m["x"], "y": m["y"]}, None, time.time() + 1.0
                    elif m.get("type") == "brain_cmd" and m.get("cmd") == "clearGoal":
                        self.goal, self.arrive_at, self.follow = None, None, None
                    elif m.get("type") == "brain_cmd" and m.get("cmd") == "follow":
                        self.follow = None if self.follow else {"active": True, "state": "searching", "message": "looking for legs", "person": None}
        except Exception as e:  # noqa: BLE001
            if self.alive:
                import traceback
                print("  fake phone reader died:", repr(e), traceback.format_exc().splitlines()[-3:], flush=True)

    def ticker(self):
        n = 0
        while self.alive:
            if self.arrive_at and time.time() > self.arrive_at:
                self.pose.update(x=self.goal["x"], y=self.goal["y"])
                self.goal, self.arrive_at, self.result = None, None, "arrived"
            st = {"pose": self.pose, "goal": self.goal, "autonomyActive": self.goal is not None,
                  "navigationResult": self.result, "maneuverState": "FORWARD", "goalReached": self.result == "arrived",
                  "collisionCount": 0, "mapLost": False, "tiltDeg": 1.2, "navLimits": {"minObstacleM": 0.1, "stopTiltDeg": 62},
                  "rollover": None, "people": [[1.0, 1.0], [-2.0, 0.0]], "follow": self.follow}
            try:
                self.ws.send({"to": 0, "m": json.dumps({"type": "brain_state", "data": st})})
                if n % 5 == 0:
                    self.ws.send(struct.pack("!I", 0) + fake_map(), opcode=0x2)
                    for oid in list(self.ops - self.video_off):
                        self.ws.send(struct.pack("!I", oid) + JPEG, opcode=0x2)
                    self.ws.send({"to": -1, "m": json.dumps({"type": "phone_status", "data": {"ble": {"state": "connected"}}})})
            except Exception:
                return
            n += 1
            time.sleep(0.1)

    def close(self):
        self.alive = False
        self.ws.close()

    def got(self, cmd, since=0):
        return [m for _, m in self.cmds[since:] if m.get("type") == "brain_cmd" and m.get("cmd") == cmd]


# --- HTTP / MCP helpers -----------------------------------------------------------------------

def browser_login(user, password):
    """A cockpit login: the session cookie from POST /login."""
    import http.client
    c = http.client.HTTPConnection("127.0.0.1", PORT, timeout=10)
    c.request("POST", "/login", body=f"user={user}&password={password}&next=/",
              headers={"Content-Type": "application/x-www-form-urlencoded"})
    r = c.getresponse()
    r.read()
    ck = r.getheader("Set-Cookie") or ""
    return ck.split(";", 1)[0] if ck.startswith("cp_session=") else None


def ai_api(cookie, data=None, origin=None):
    req = urllib.request.Request(BASE + "/api/ai", data=json.dumps(data).encode() if data is not None else None,
                                 method="POST" if data is not None else "GET")
    req.add_header("Content-Type", "application/json")
    req.add_header("Cookie", cookie)
    if origin:
        req.add_header("Origin", origin)
    try:
        with urllib.request.urlopen(req, timeout=10) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, e.read()


def http(path, data=None, token=None, method=None):
    req = urllib.request.Request(BASE + path, data=json.dumps(data).encode() if data is not None else None,
                                 method=method or ("POST" if data is not None else "GET"))
    req.add_header("Content-Type", "application/json")
    if token:
        req.add_header("Authorization", f"Bearer {token}")
    try:
        with urllib.request.urlopen(req, timeout=30) as r:
            body = r.read()
            return r.status, json.loads(body) if body else None
    except urllib.error.HTTPError as e:
        body = e.read()
        try:
            return e.code, json.loads(body)
        except Exception:
            return e.code, body


_id = [0]


def rpc(token, method, params=None):
    _id[0] += 1
    code, body = http("/mcp", {"jsonrpc": "2.0", "id": _id[0], "method": method, "params": params or {}}, token)
    assert code == 200, (code, body)
    return body


def call(token, tool, **args):
    r = rpc(token, "tools/call", {"name": tool, "arguments": args})["result"]
    return r, " ".join(c.get("text", "") for c in r["content"] if c["type"] == "text")


# --- the test ---------------------------------------------------------------------------------

def main():
    data = tempfile.mkdtemp(prefix="relay-agent-")
    env = dict(os.environ, RELAY_DATA=data, RELAY_PORT=str(PORT), RELAY_AGENT_IDLE_S="3", PYTHONUNBUFFERED="1")
    relay = [sys.executable, str(ROOT / "relay" / "relay.py")]
    subprocess.run(relay + ["user", "add", "truck", "--password-stdin"], input="truck-password-1\n", text=True, env=env, check=True, capture_output=True)
    out = subprocess.run(relay + ["agent", "add", "tester"], text=True, env=env, check=True, capture_output=True).stdout
    agent = out.strip().splitlines()[-1]
    log = open(Path(data) / "relay.log", "w")
    srv = subprocess.Popen(relay + ["serve", "--host", "127.0.0.1", "--port", str(PORT)], env=env, stdout=log, stderr=subprocess.STDOUT)
    phone = None
    try:
        for _ in range(50):
            try:
                urllib.request.urlopen(BASE + "/healthz", timeout=1)
                break
            except Exception:
                time.sleep(0.1)

        print("auth")
        check(http("/mcp", {"jsonrpc": "2.0", "id": 1, "method": "ping"})[0] == 401, "no token → 401")
        code, body = http("/api/login", {"user": "truck", "password": "truck-password-1"})
        device = body["token"]
        check(http("/mcp", {"jsonrpc": "2.0", "id": 1, "method": "ping"}, device)[0] == 401, "phone token can't use /mcp")
        check(http("/api/status", token=agent)[0] == 401, "agent token can't read /api/status")
        check(not WS("/ws", agent).ok, "agent token can't open the operator socket")
        check(not WS("/uplink", agent).ok, "agent token can't open the phone uplink")
        check(http("/api/login", {"user": "agent:tester", "password": "x" * 12})[0] == 401, "no password login as an agent")
        check(http("/mcp", token=agent)[0] == 405, "GET /mcp → 405")

        print("protocol")
        init = rpc(agent, "initialize", {"protocolVersion": "2025-06-18", "capabilities": {}, "clientInfo": {"name": "t", "version": "0"}})
        check(init["result"]["protocolVersion"] == "2025-06-18" and "tools" in init["result"]["capabilities"], "initialize")
        check(http("/mcp", {"jsonrpc": "2.0", "method": "notifications/initialized"}, agent)[0] == 202, "notification → 202")
        names = [t["name"] for t in rpc(agent, "tools/list")["result"]["tools"]]
        check(names == ["get_status", "get_camera_frame", "get_map", "go_to", "go_relative", "follow_person", "stop", "wait_for_arrival", "honk",
                       "say", "think", "set_mood", "listen"], f"tools/list {names}")
        check(rpc(agent, "nope").get("error", {}).get("code") == -32601, "unknown method → -32601")

        print("AI mode (cockpit switch)")
        r, txt = call(agent, "get_status")
        check(r["isError"] and "AI mode is off" in txt, "tools refused while AI mode is off")
        cookie = browser_login("truck", "truck-password-1")
        check(bool(cookie), "cockpit login")
        code, st = ai_api(cookie)
        check(code == 200 and st["enabled"] is False and "tester" in st["agents"], f"AI mode starts off, agents listed {st}")
        check(ai_api(cookie, {"enabled": True}, origin="https://evil.example")[0] == 403, "cross-site switch refused")
        check(ai_api(f"cp_session={device}", {"enabled": True})[0] == 403, "phone token can't switch AI mode")
        code, st = ai_api(cookie, {"enabled": True}, origin=f"http://127.0.0.1:{PORT}")
        check(code == 200 and st["enabled"] is True, "a logged-in person turns AI mode on")
        code, st = ai_api(cookie, {"newToken": "cockpit-made"})
        made = st.get("token") if code == 200 else None
        check(bool(made) and "cockpit-made" in st["agents"], "token issued from the cockpit")
        check(rpc(made, "tools/list")["result"]["tools"], "cockpit-made token works on /mcp")
        code, st = ai_api(cookie, {"remove": "cockpit-made"})
        check(code == 200 and "cockpit-made" not in st["agents"] and http("/mcp", {"jsonrpc": "2.0", "id": 5, "method": "ping"}, made)[0] == 401,
              "token removed from the cockpit stops working")

        print("truck offline")
        r, txt = call(agent, "get_status")
        check(r["isError"] and "offline" in txt, "get_status says offline")

        phone = Phone(device)
        check(phone.ws.ok, "fake phone connected")
        time.sleep(0.5)

        print("tools")
        r, txt = call(agent, "get_status")
        st = json.loads(txt) if not r["isError"] else {}
        check(not r["isError"] and st.get("pose", {}).get("x") == 0.0 and st.get("truckLink") == "connected", f"get_status {txt[:120]}")
        ppl = st.get("peopleSeen") or []
        check(len(ppl) == 2 and ppl[0]["distanceM"] == 1.41 and ppl[0]["bearingDeg"] == 45 and ppl[0]["side"] == "left"
              and ppl[1]["side"] == "behind", f"people in status {ppl}")
        check(any(m.get("cmd") == "config" and m.get("crawl") is True for _, m in phone.cmds), "agent joining sets crawl")
        check(len(phone.video_off) == 1, "agent turns its video stream off")
        r, txt = call(agent, "get_camera_frame")
        img = [c for c in r["content"] if c["type"] == "image"]
        check(img and img[0]["mimeType"] == "image/jpeg" and base64.b64decode(img[0]["data"])[:2] == b"\xff\xd8", "camera frame is a JPEG")
        time.sleep(0.2)
        check(len(phone.video_off) == 1, "video off again after the frame")
        r, txt = call(agent, "get_map")
        img = [c for c in r["content"] if c["type"] == "image"]
        png = base64.b64decode(img[0]["data"]) if img else b""
        wpx, hpx = struct.unpack(">II", png[16:24]) if len(png) > 24 else (0, 0)
        meta = json.loads(txt)
        check(png[:8] == b"\x89PNG\r\n\x1a\n" and [wpx, hpx] == meta["imageSize"] and meta["pixelsPerMetre"] == 160, f"map image {wpx}×{hpx} {meta}")
        r, txt = call(agent, "get_map", format="json", cell_m=0.1)
        mj = json.loads(txt)
        rows = mj["rowsTopToBottom"]
        check(mj["width"] == 20 and mj["height"] == 15 and set(rows[0]) == {"#"} and set(rows[-1]) == {"."}, f"map json {mj['width']}×{mj['height']}, top {rows[0][:5]!r}, bottom {rows[-1][:5]!r}")
        check(abs(mj["bottomLeftCellCentre"]["x"] - (-0.45)) < 1e-6, f"map json origin {mj['bottomLeftCellCentre']}")
        check(len(mj.get("people", [])) == 2 and len(meta.get("people", [])) == 2, "people in both map formats")

        print("driving")
        n0 = len(phone.cmds)
        r, txt = call(agent, "go_to", x=0.5, y=0.25)
        time.sleep(0.2)
        check(not r["isError"] and phone.got("goto", n0) == [{"type": "brain_cmd", "cmd": "goto", "x": 0.5, "y": 0.25}], f"go_to → brain goto ({txt})")
        r, txt = call(agent, "wait_for_arrival", timeout_s=5)
        res = json.loads(txt)
        check(res["finished"] and res["autonomy"]["result"] == "arrived" and res["pose"]["x"] == 0.5, "wait_for_arrival → arrived")
        n0 = len(phone.cmds)
        r, txt = call(agent, "go_relative", forward_m=1.0, left_m=0.5)
        time.sleep(0.2)
        g = phone.got("goto", n0)
        check(g and abs(g[0]["x"] - 1.5) < 1e-6 and abs(g[0]["y"] - 0.75) < 1e-6, f"go_relative → goto {g}")
        r, txt = call(agent, "go_relative", forward_m=9)
        check(r["isError"], "go_relative over 5 m refused")
        n0 = len(phone.cmds)
        r, txt = call(agent, "follow_person")
        time.sleep(0.4)
        r2, txt2 = call(agent, "get_status")
        check(not r["isError"] and phone.got("follow", n0) and json.loads(txt2)["following"]["active"], f"follow_person on ({txt})")
        r, txt = call(agent, "follow_person")
        check("Already" in txt and len(phone.got("follow", n0)) == 1, "follow_person doesn't toggle it off by accident")
        r, txt = call(agent, "follow_person", on=False)
        check("Stopped" in txt, "follow_person off")
        n0 = len(phone.cmds)
        call(agent, "stop")
        time.sleep(0.2)
        check(phone.got("clearGoal", n0), "stop → clearGoal")
        n0 = len(phone.cmds)
        call(agent, "honk")
        time.sleep(0.2)
        check(any(m.get("type") == "honk" for _, m in phone.cmds[n0:]), "honk")

        print("face, voice and ears")
        check(any(m.get("presence") is True and m.get("name") == "tester" for m in phone.face), "screen told the agent is here")
        r, txt = call(agent, "say", text="Hello! Mind your toes.", mood="happy")
        sent = [m for m in phone.face if "say" in m]
        check(not r["isError"] and "said aloud" in txt.lower() and sent and sent[-1]["mood"] == "happy", f"say → spoken ({txt})")
        r, txt = call(agent, "think", text="Where did the cat go?")
        time.sleep(0.2)
        check(not r["isError"] and any(m.get("think") == "Where did the cat go?" for m in phone.face), "think → thought bubble")
        r, txt = call(agent, "set_mood", mood="curious")
        time.sleep(0.2)
        check(not r["isError"] and phone.face[-1].get("mood") == "curious", "set_mood")
        call(agent, "set_mood", mood="surprised")
        time.sleep(0.3)
        r, txt = call(agent, "get_status")
        felt = json.loads(txt).get("feltRecently")
        check(felt and felt[-1]["what"] == "toppled", f"what the dot felt shows in status {felt}")
        r, txt = call(agent, "set_mood", mood="angry")
        check(r["isError"], "unknown mood refused")
        r, txt = call(agent, "say", text="x" * 201)
        check(r["isError"] and "200" in txt, "say over 200 characters refused")
        r, txt = call(agent, "listen", timeout_s=3)
        check(not r["isError"] and json.loads(txt) == {"heard": "hello truck"}, f"listen → words ({txt})")
        for i in range(8):
            r, txt = call(agent, "think", text=f"spam {i}")
        check(r["isError"] and "Refused" in txt, "talking is rate limited")

        print("people come first")
        human = WS("/ws?role=operator", device)
        check(human.ok, "a person joins")
        human.send({"type": "drive", "v": 0.3, "k": 0, "steering": 0, "crawl": False, "t": int(time.time() * 1000)})
        time.sleep(0.3)
        r, txt = call(agent, "go_to", x=0.1, y=0.1)
        check(r["isError"] and "person is driving" in txt, f"motion refused while a person drives ({txt})")
        r, txt = call(agent, "get_status")
        check(not r["isError"] and json.loads(txt)["people"]["drivingNow"], "status shows the person driving")
        pkt = bytearray([0xA5, 1, 0, 0, 0, 0, 0x04, 0])
        human.send({"type": "control", "packet": list(pkt)})
        time.sleep(0.3)
        r, txt = call(agent, "honk")
        check(not r["isError"], "non-motion tools still work")
        human.close()

        print("AI mode off ends sessions")
        call(agent, "honk")
        time.sleep(0.3)
        n0 = len(phone.cmds)
        code, st = ai_api(cookie, {"enabled": False})
        time.sleep(0.4)
        check(code == 200 and any(m.get("type") == "_leave" for _, m in phone.cmds[n0:]), "switching AI mode off disconnects the agent")
        r, txt = call(agent, "honk")
        check(r["isError"] and "AI mode is off" in txt, "and refuses its tools")
        ai_api(cookie, {"enabled": True})

        print("dead-man rule")
        time.sleep(5.5)          # let the person's priority lapse; agent idle too → disconnected
        check(any(m.get("type") == "_leave" for _, m in phone.cmds), "idle agent's operator left the phone")
        check(any(m.get("presence") is False for m in phone.face), "idle agent's face leaves the screen")
        n0 = len(phone.cmds)
        r, txt = call(agent, "go_to", x=0.2, y=0.0)
        check(not r["isError"], f"agent can drive again after people stop ({txt})")
        time.sleep(4.5)          # no calls: idle 3 s
        tail = phone.cmds[n0:]
        check(any(m.get("cmd") == "clearGoal" for _, m in tail) and any(m.get("type") == "_leave" for _, m in tail),
              f"idle agent: goal cancelled and operator left {[m.get('cmd') or m.get('type') for _, m in tail]}")

        print("revoking")
        subprocess.run(relay + ["agent", "remove", "tester"], text=True, env=env, check=True, capture_output=True)
        check(http("/mcp", {"jsonrpc": "2.0", "id": 9, "method": "ping"}, agent)[0] == 401, "removed agent's token stops working")
    finally:
        if phone:
            phone.close()
        srv.terminate()
        srv.wait(5)
        log.close()
    if FAILS:
        print(f"\n{len(FAILS)} FAILED; relay log: {Path(data) / 'relay.log'}")
        sys.exit(1)
    print("\nALL AGENT TESTS PASSED")


if __name__ == "__main__":
    main()
