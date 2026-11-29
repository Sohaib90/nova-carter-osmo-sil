#!/usr/bin/env python3
"""Turn a SIL run's outputs into a Markdown report (GitHub job summary / PR comment) and a GIF.

  ci/summarize.py OUT_DIR [--baseline BASELINE_METRICS_JSON] [--gif]

Reads OUT_DIR/metrics.json (written by tests/sil/sil_runner.py). Prints Markdown to stdout.
"""
from __future__ import annotations

import argparse
import glob
import json
import os
import sys


def find(out: str, name: str) -> str | None:
    hits = glob.glob(os.path.join(out, "**", name), recursive=True)
    return hits[0] if hits else None


def make_gif(out: str, cam: str = "chase", every: int = 1) -> str | None:
    try:
        from PIL import Image
    except ImportError:
        return None
    frames = sorted(glob.glob(os.path.join(out, "**", "frames", f"periodic_{cam}_*.png"), recursive=True))[::every]
    if len(frames) < 2:
        return None
    imgs = [Image.open(f).convert("P", palette=Image.ADAPTIVE, colors=128) for f in frames]
    path = os.path.join(out, f"{cam}.gif")
    imgs[0].save(path, save_all=True, append_images=imgs[1:], duration=200, loop=0, optimize=True)
    return path


def blank_frames(out: str, threshold: float = 5.0) -> tuple[int, int] | None:
    """(blank, total) for archived frames; blank = mean luma below threshold (renderer produced nothing)."""
    try:
        from PIL import Image, ImageStat
    except ImportError:
        return None
    frames = glob.glob(os.path.join(out, "**", "frames", "*.png"), recursive=True)
    blank = sum(1 for f in frames if ImageStat.Stat(Image.open(f).convert("L")).mean[0] < threshold)
    return blank, len(frames)


def fmt(v, unit=""):
    return "–" if v is None else (f"{v:.2f}{unit}" if isinstance(v, float) else f"{v}{unit}")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--baseline", default="")
    ap.add_argument("--gif", action="store_true")
    ap.add_argument("--workflow-id", default="")
    a = ap.parse_args()

    mpath = find(a.out, "metrics.json")
    if not mpath:
        infra = find(a.out, "infra_error.txt")
        print("## 🟠 SIL gate: no verdict (infrastructure)\n")
        print(open(infra).read() if infra else "The OSMO workflow produced no metrics.json. See the job log.")
        return 0
    m = json.load(open(mpath))
    base = json.load(open(a.baseline)) if a.baseline and os.path.exists(a.baseline) else None
    run_info = find(a.out, "run_info.json")
    info = json.load(open(run_info)) if run_info else {}

    icon = "✅" if m["passed"] else "❌"
    print(f"## {icon} Nova Carter SIL gate: {'PASSED' if m['passed'] else 'FAILED'}\n")
    wf = a.workflow_id or info.get("workflow_id", "")
    print(f"OSMO workflow `{wf}` · commit `{info.get('git_sha', '?')[:10]}` · Isaac Sim 6.2.0 / PhysX · "
          f"sim startup {m.get('startup_wall_s')} s · scenarios {m.get('scenario_wall_s')} s wall · {m.get('frames')} frames\n")
    print("| Scenario | Result | Check | Detail |\n|---|---|---|---|")
    for name, r in m["scenarios"].items():
        for i, c in enumerate(r["checks"]):
            res = ("✅" if r["passed"] else "❌") if i == 0 else ""
            print(f"| {name if i == 0 else ''} | {res} | {'✔' if c['passed'] else '✖'} {c['name']} | {c['detail']} |")
    print()
    kpi = m.get("kpi", {}).get("route_time_s")
    line = f"**KPI (non-blocking): pick-route cycle time = {fmt(kpi, ' s')}**"
    if base and base.get("kpi", {}).get("route_time_s") and kpi:
        b = base["kpi"]["route_time_s"]
        line += f" (main: {b:.2f} s, {100 * (kpi - b) / b:+.1f} %)"
    print(line + "\n")
    stop = m["scenarios"].get("obstacle_stop")
    if stop:
        print(f"obstacle_stop: max speed {fmt(stop.get('max_speed_mps'), ' m/s')}, closest approach "
              f"{fmt(stop.get('min_clearance_m'), ' m')}, collision = {stop.get('collision')}, "
              f"first safety event {stop.get('safety_events', [None])[0] if stop.get('safety_events') else '–'}\n")
    bf = blank_frames(a.out)
    if bf:
        print(f"Frames: {bf[1]} archived, {bf[0]} blank" + (" ⚠️ renderer produced empty frames" if bf[0] else "") + "\n")
    if a.gif:
        g = make_gif(a.out)
        if g:
            print(f"Chase-camera GIF: `{os.path.relpath(g, a.out)}` (in the `sil-evidence` artifact)\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
