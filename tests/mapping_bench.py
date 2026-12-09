#!/usr/bin/env python3
"""
Headless mapping benchmark runner.

Spawns server.py, opens /bench.html in headless Firefox, and waits for the page to post its
{type: 'bench_result'} message through the WebSocket relay (we connect as role=listener).

Usage:
  python3 tests/mapping_bench.py [--port 18090] [--seconds 260] [--camera] [--no-noise]
  python3 tests/mapping_bench.py --assert   # fail if map/pose quality regresses below thresholds
"""

import argparse
import asyncio
import json
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_suite as ts  # noqa: E402

PROJECT_DIR = Path(__file__).resolve().parent.parent

THRESHOLDS = {
    "poseRmseCm": ("<=", 6.0),
    "final.precision": (">=", 0.85),
    "final.recall": (">=", 0.80),
    "final.ghostFrac": ("<=", 0.05),
}


def lookup(result, dotted):
    cur = result
    for part in dotted.split("."):
        cur = cur[part]
    return cur


async def wait_for_result(timeout):
    # A passive listener: hears operators like a phone but isn't one (simulator sharing stays on)
    reader, writer = await ts.connect_ws("listener")
    chunks = {}
    try:
        while True:
            opcode, text = await asyncio.wait_for(ts.read_unmasked_ws_frame(reader), timeout=timeout)
            if opcode != 1:
                continue
            msg = json.loads(text)
            if msg.get("type") == "bench_progress":
                print("[PROGRESS] " + json.dumps(msg.get("data")), flush=True)
                continue
            if msg.get("type") == "bench_capture_chunk":
                chunks[msg["i"]] = msg["data"]
                continue
            if msg.get("type") == "bench_result":
                if chunks:
                    msg["capture"] = "".join(chunks[i] for i in sorted(chunks))
                return msg
    finally:
        writer.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=18090)
    ap.add_argument("--seconds", type=float, default=260)
    ap.add_argument("--camera", action="store_true")
    ap.add_argument("--no-noise", action="store_true")
    ap.add_argument("--trace", action="store_true")
    ap.add_argument("--extra", default="", help="extra query string, e.g. odomScale=1.0")
    ap.add_argument("--page", default="bench.html", help="page to open (bench.html or uitest.html)")
    ap.add_argument("--save-shots", default="", help="directory to write PNG snapshots posted by the page")
    ap.add_argument("--save-capture", default="", help="write the splat dataset posted by the page (capture=1) to this .zip")
    ap.add_argument("--window", default="1500,960", help="headless window size W,H")
    ap.add_argument("--gpu", action="store_true", help="ask Firefox for hardware WebGL (else headless WebGL may run on the CPU)")
    ap.add_argument("--timeout", type=float, default=600)
    ap.add_argument("--assert", dest="do_assert", action="store_true")
    ap.add_argument("--adb", nargs="?", const="adb", default="",
                    help="run the page in Chrome on a USB-connected Android phone (optional adb path)")
    args = ap.parse_args()

    ts.PORT = args.port
    firefox = shutil.which("firefox")
    if args.adb:
        firefox = "adb"
    elif not firefox:
        print("[SKIP] firefox not found; mapping benchmark needs a headless browser")
        return 0

    server = subprocess.Popen(
        [sys.executable, str(PROJECT_DIR / "server.py"), "--port", str(args.port), "--host", ts.HOST],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    profile = tempfile.mkdtemp(prefix="scx30-bench-ff-")
    if args.gpu:
        with open(os.path.join(profile, "user.js"), "w") as f:
            for k, v in (("webgl.force-enabled", "true"), ("webgl.disable-fail-if-major-performance-caveat", "true"),
                         ("layers.acceleration.force-enabled", "true"), ("gfx.webrender.software", "false"),
                         ("webgl.out-of-process", "false")):
                f.write(f'user_pref("{k}", {v});\n')
    browser = None
    try:
        assert ts.wait_for_port(ts.HOST, args.port, timeout=5.0), "server failed to start"
        qs = f"seconds={args.seconds}&camera={'1' if args.camera else '0'}&noise={'0' if args.no_noise else '1'}&trace={'1' if args.trace else '0'}"
        if args.extra:
            qs += "&" + args.extra
        url = f"http://{ts.HOST}:{args.port}/{args.page}?{qs}"

        async def runner():
            nonlocal browser
            fut = asyncio.ensure_future(wait_for_result(args.timeout))
            await asyncio.sleep(0.3)
            if args.adb:
                # Phone reaches the laptop's server through a reverse port forward
                subprocess.run([args.adb, "reverse", f"tcp:{args.port}", f"tcp:{args.port}"], check=True)
                subprocess.run([args.adb, "shell", "am", "start", "-a", "android.intent.action.VIEW",
                                "-n", "com.android.chrome/com.google.android.apps.chrome.Main",
                                "-d", url.replace(ts.HOST, "localhost")], check=True, stdout=subprocess.DEVNULL)
                return await fut
            browser = subprocess.Popen(
                [firefox, "--headless", "--no-remote", "--profile", profile, "--window-size", args.window, url],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                env={**os.environ, "MOZ_HEADLESS": "1"},
            )
            return await fut

        msg = asyncio.run(runner())
    finally:
        if browser:
            browser.terminate()
            try:
                browser.wait(timeout=5)
            except subprocess.TimeoutExpired:
                browser.kill()
        server.terminate()
        shutil.rmtree(profile, ignore_errors=True)

    if "error" in msg:
        print("[FAIL] bench page error:\n" + msg["error"])
        return 1
    result = msg["result"]
    shots = msg.get("shots") or {}
    if shots and args.save_shots:
        import base64
        out = Path(args.save_shots)
        out.mkdir(parents=True, exist_ok=True)
        for name, data_url in shots.items():
            ext = "jpg" if data_url.startswith("data:image/jpeg") else "png"
            (out / f"{name}.{ext}").write_bytes(base64.b64decode(data_url.split(",", 1)[1]))
        print(f"[INFO] saved {len(shots)} snapshots to {out}")
    if msg.get("capture") and args.save_capture:
        import base64
        Path(args.save_capture).write_bytes(base64.b64decode(msg["capture"]))
        print(f"[INFO] saved splat dataset to {args.save_capture}")
    trace = result.pop("trace", None)
    print(json.dumps(result, indent=2))
    if trace:
        print("t  errCm headDeg score inlier odomScale KFs")
        for row in trace:
            print(" ".join(str(v) for v in row))

    if args.do_assert:
        failed = []
        for key, (op, limit) in THRESHOLDS.items():
            val = lookup(result, key)
            ok = val <= limit if op == "<=" else val >= limit
            if not ok:
                failed.append(f"{key}={val} (want {op} {limit})")
        if not result.get("routeCompleted"):
            failed.append("route not completed")
        if failed:
            print("[FAIL] mapping benchmark: " + "; ".join(failed))
            return 1
        print("[PASS] mapping benchmark within thresholds")
    return 0


if __name__ == "__main__":
    sys.exit(main())
