#!/usr/bin/env python3
"""
Navigation benchmark driver: splits the navbench tasks over parallel headless-Firefox workers
(each with its own server and mapping lap), merges the per-task results and prints a table.

  python3 tests/nav_bench.py                # all tasks, 4 workers
  python3 tests/nav_bench.py --assert       # fail on regression thresholds
  python3 tests/nav_bench.py --tasks doorway,home --extra "crawl=0"
  python3 tests/nav_bench.py --json out.json
"""
import argparse
import concurrent.futures as cf
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
ALL_TASKS = [
    "south-corridor", "behind-narrow", "between-rocks", "doorway", "annex-far", "back-through-door",
    "corner-pocket", "out-of-corner", "rock-gap", "precise-ne", "home",
]

THRESHOLDS = {  # used by --assert
    "successRate": 1.0,      # >=
    "collisions": 0,         # <=
    "meanFinalErrCm": 6.0,   # <=
}


def run_worker(i, tasks, args):
    qs = f"tasks={','.join(tasks)}"
    if args.extra:
        qs += "&" + args.extra
    cmd = [sys.executable, str(ROOT / "tests/mapping_bench.py"), "--page", "navbench.html",
           "--port", str(args.base_port + i), "--timeout", str(args.timeout), "--extra", qs]
    p = subprocess.run(cmd, capture_output=True, text=True, timeout=args.timeout + 60)
    out = p.stdout
    done, last_hb = [], None
    for line in out.splitlines():
        if line.startswith("[PROGRESS] "):
            d = json.loads(line[len("[PROGRESS] "):])
            if "task" in d:
                done.append(d["task"])
            else:
                last_hb = d
    if len(done) < len(tasks):
        missing = [t for t in tasks if t not in {r["id"] for r in done}]
        print(f"[WARN] worker {i} incomplete; missing {missing}; last heartbeat {last_hb}", file=sys.stderr)
        for t in missing:
            done.append({"id": t, "ok": False, "timeS": -1, "finalErrCm": 999, "collisions": 0, "contactS": 0,
                         "minClearCm": 0, "drivenM": 0, "refM": 0, "efficiency": 0, "dirChanges": 0,
                         "maxCmdMs": 0, "incomplete": True, "lastHeartbeat": last_hb})
    return {"results": done}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--tasks", default=",".join(ALL_TASKS))
    ap.add_argument("--extra", default="")
    ap.add_argument("--timeout", type=int, default=900)
    ap.add_argument("--base-port", type=int, default=18110)
    ap.add_argument("--json", default="")
    ap.add_argument("--assert", dest="do_assert", action="store_true")
    args = ap.parse_args()

    tasks = [t for t in args.tasks.split(",") if t]
    groups = [tasks[i::args.workers] for i in range(args.workers)]
    groups = [g for g in groups if g]
    results = []
    with cf.ThreadPoolExecutor(len(groups)) as ex:
        for j in ex.map(lambda ig: run_worker(ig[0], ig[1], args), enumerate(groups)):
            results.extend(j["results"])
    order = {t: i for i, t in enumerate(tasks)}
    results.sort(key=lambda r: order.get(r["id"], 99))

    n = len(results)
    ok = [r for r in results if r["ok"]]
    summary = {
        "tasks": n,
        "success": len(ok),
        "successRate": round(len(ok) / max(1, n), 2),
        "totalTimeS": round(sum(r["timeS"] for r in results), 1),
        "collisions": sum(r["collisions"] for r in results),
        "contactS": round(sum(r["contactS"] for r in results), 2),
        "meanEfficiency": round(sum(r["efficiency"] or 0 for r in results) / max(1, n), 2),
        "dirChanges": sum(r["dirChanges"] for r in results),
        "meanFinalErrCm": round(sum(r["finalErrCm"] for r in results) / max(1, n), 1),
        "meanCtrlErrCm": round(sum(r.get("ctrlErrCm", 0) for r in results) / max(1, n), 1),
        "meanSlamErrCm": round(sum(r.get("slamErrCm", 0) for r in results) / max(1, n), 1),
        "worstMinClearCm": min(r["minClearCm"] for r in results),
        "maxCmdMs": max(r["maxCmdMs"] for r in results),
    }
    hdr = f"{'task':18} {'ok':>3} {'time':>6} {'err':>6} {'ctrl':>5} {'slam':>5} {'coll':>4} {'contact':>7} {'clear':>6} {'drive':>6} {'ref':>5} {'eff':>5} {'gear':>4}"
    print(hdr)
    for r in results:
        print(f"{r['id']:18} {'✓' if r['ok'] else '✗':>3} {r['timeS']:6.1f} {r['finalErrCm']:6.1f} {r.get('ctrlErrCm', 0):5.1f} {r.get('slamErrCm', 0):5.1f} {r['collisions']:4d} "
              f"{r['contactS']:7.2f} {r['minClearCm']:6.1f} {r['drivenM']:6.2f} {r['refM'] or 0:5.2f} {r['efficiency'] or 0:5.2f} {r['dirChanges']:4d}")
    print(json.dumps(summary))
    if args.json:
        Path(args.json).write_text(json.dumps({"summary": summary, "results": results}, indent=1))

    if args.do_assert:
        bad = []
        if summary["successRate"] < THRESHOLDS["successRate"]:
            bad.append(f"successRate {summary['successRate']} < {THRESHOLDS['successRate']}")
        if summary["collisions"] > THRESHOLDS["collisions"]:
            bad.append(f"collisions {summary['collisions']} > {THRESHOLDS['collisions']}")
        if summary["meanFinalErrCm"] > THRESHOLDS["meanFinalErrCm"]:
            bad.append(f"meanFinalErrCm {summary['meanFinalErrCm']} > {THRESHOLDS['meanFinalErrCm']}")
        if bad:
            print("[FAIL] " + "; ".join(bad))
            return 1
        print("[PASS] navigation benchmark within thresholds")
    return 0


if __name__ == "__main__":
    sys.exit(main())
