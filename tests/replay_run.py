#!/usr/bin/env python3
"""
Replays a recorded run (runs/<name>.zip, downloaded from the phone) through the brain's SLAM in
headless Firefox with one or more settings, and prints each one's map-consistency scores
(public/js/replay.js). Lower crossCm / cross90Cm / wallCells and higher crossIn5 = a sharper,
more consistent map.

  python3 tests/replay_run.py runs/run-20261122-025325.zip
  python3 tests/replay_run.py runs/run-….zip --end 480 --configs '[{}, {"prep": false}, {"lidarShiftMs": 20}]'
  python3 tests/replay_run.py runs/run-….zip --save-shots /tmp/maps     # map images, one per setting

Settings (each a JSON object; {} = as the brain runs now): prep (false = raw turns), deskew,
ghosts, strays, minIntensity, lidarShiftMs (lidar time vs. IMU), yawDeg (lidar mounting yaw
added), matchEven (false = the old matching), matchCellM, camera (false = no visual odometry).
"""
import argparse, gzip, json, subprocess, sys, urllib.parse, zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def unpack(zip_path: Path) -> str:
    z = zipfile.ZipFile(zip_path)
    name = z.namelist()[0].split("/")[0]
    out = ROOT / "public" / "replays" / name
    if not (out / "events.jsonl").exists():
        (out / "frames").mkdir(parents=True, exist_ok=True)
        for n in z.namelist():
            rel = n[len(name) + 1:]
            if rel == "events.jsonl.gz":
                (out / "events.jsonl").write_bytes(gzip.decompress(z.read(n)))
            elif rel and not n.endswith("/"):
                (out / rel).write_bytes(z.read(n))
    return name


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("zip")
    ap.add_argument("--configs", default="[{}]")
    ap.add_argument("--start", type=float, default=0)
    ap.add_argument("--end", type=float, default=0, help="stop at this many seconds into the run (0 = the end)")
    ap.add_argument("--port", type=int, default=18990)
    ap.add_argument("--save-shots", default="")
    ap.add_argument("--dump", default="", help="write the full result JSON here")
    ap.add_argument("--timeout", type=float, default=3000)
    a = ap.parse_args()
    name = unpack(Path(a.zip))
    json.loads(a.configs)  # fail early on a typo
    extra = f"run={name}&startS={a.start}&endS={a.end}&configs={urllib.parse.quote(a.configs)}"
    cmd = [sys.executable, str(ROOT / "tests" / "mapping_bench.py"), "--page", "replay.html", "--port", str(a.port),
           "--extra", extra, "--timeout", str(a.timeout)]
    if a.save_shots:
        cmd += ["--save-shots", a.save_shots]
    p = subprocess.run(cmd, capture_output=True, text=True)
    t = p.stdout
    try:
        i = 0 if t.startswith("{") else t.index("\n{") + 1
        r, _ = json.JSONDecoder().raw_decode(t, i)
    except Exception:
        print(t[-3000:], p.stderr[-2000:]); sys.exit(1)
    r = r.get("result", r)
    keys = ["gridOcc", "gridLone", "crossCm", "cross90Cm", "crossIn5", "wallCells", "matchOk", "matchScore", "loops", "keyframes", "slamMs", "wallS"]
    print("setting".ljust(34) + "".join(k.rjust(11) for k in keys))
    for row in r.get("results", []):
        print(json.dumps(row["cfg"])[:33].ljust(34) + "".join(str(row.get(k)).rjust(11) for k in keys))
    for row in r.get("results", []):
        print(json.dumps(row["cfg"]), "perTurn", row.get("perTurn"), "final", row.get("finalPose"))
    if a.dump:
        Path(a.dump).write_text(json.dumps(r))


if __name__ == "__main__":
    main()
