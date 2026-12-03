#!/usr/bin/env python3
"""
Sweep the wall-following PID gains and plot how smooth the trajectory is.

    python3 tools/pid_sweep.py
    python3 tools/pid_sweep.py --settle 8 --metric tv
    python3 tools/pid_sweep.py --kp 0 0.2 0.4 --ki 0 0.1 0.2 --kd 0 0.2 0.5
    python3 tools/pid_sweep.py --start 200 --duration 30 --jobs 8
    python3 tools/pid_sweep.py --show

Each (Kp, Ki, Kd) combination is compiled and run with tools/sim.py, mission 4
in the mur scene. The three axes are Kp, Ki and Kd. The colour is the roughness
of the trajectory measured after --settle seconds: the lower, the smoother.

By default the roughness is the standard deviation of clearance_mm after the
settling time (in mm). A trajectory that oscillates around the wall gets a high
value; a trajectory that stays calmly at the target gets a value close to 0.

Other metrics:

    --metric std       standard deviation of clearance_mm (mm, default)
    --metric tv        mean absolute change of clearance per second (mm/s)
    --metric heading   standard deviation of heading_deg (deg)

A run that ends before it has --min-window seconds of data after --settle is
drawn as a grey cross: there is no steady-state trajectory to measure. A run
that survives to the end is a circle, a run that crashes after settling is a
triangle; both are coloured by roughness.

The gains are passed to Robot.h as -D WALL_KP=..., -D WALL_KI=... and
-D WALL_KD=..., so Robot.h must use those macros in followWallPID().
"""

import argparse
import csv
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path

import matplotlib

# --show needs an interactive backend; without it, Agg works headless.
if "--show" not in sys.argv:
    matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import cm, colors
from matplotlib.lines import Line2D

REPO = Path(__file__).resolve().parent.parent
SIM = REPO / "tools" / "sim.py"
END_RE = re.compile(r"^end\s+.*?\sat\s+([\d.]+)\s+s", re.MULTILINE)

METRICS = {
    "std": ("mm", "std of clearance after settling"),
    "tv": ("mm/s", "clearance variation per second"),
    "heading": ("deg", "std of heading after settling"),
}


def parse_float_list(values):
    return [float(v) for v in values]


def classify(text):
    """Return (seconds, outcome) from a simulator log.

    outcome is "crash" (wall or obstacle), "stuck" (wheels stopped),
    "survived" (time up) or "error".
    """
    match = END_RE.search(text)
    seconds = float(match.group(1)) if match else None
    if "HIT THE WALL" in text or "HIT THE OBSTACLE" in text:
        return (seconds if seconds is not None else float("nan")), "crash"
    if "wheels have not turned" in text or text.lstrip().startswith("stuck"):
        return (seconds if seconds is not None else float("nan")), "stuck"
    if "time up" in text:
        return (seconds if seconds is not None else float("nan")), "survived"
    return (seconds if seconds is not None else float("nan")), "error"


def roughness(csv_path, settle_s, min_window_s, metric):
    """Roughness of the trajectory after settle_s seconds.

    Returns (value, samples). value is nan when the run stopped too early or
    when the CSV cannot be read.
    """
    try:
        with open(csv_path, newline="") as f:
            rows = list(csv.DictReader(f))
    except OSError:
        return float("nan"), 0

    ts, clearance, heading = [], [], []
    for row in rows:
        try:
            t = float(row["t_ms"]) / 1000.0
            c = float(row["clearance_mm"])
            h = float(row["heading_deg"])
        except (KeyError, ValueError):
            continue
        if t < settle_s or not math.isfinite(c) or not math.isfinite(h):
            continue
        ts.append(t)
        clearance.append(c)
        heading.append(h)

    if len(ts) < 5 or ts[-1] - ts[0] < min_window_s:
        return float("nan"), len(ts)

    if metric == "heading":
        values = heading
    else:
        values = clearance

    if metric == "tv":
        span = ts[-1] - ts[0]
        if span <= 0:
            return float("nan"), len(ts)
        total = sum(abs(values[i] - values[i - 1]) for i in range(1, len(values)))
        return total / span, len(ts)

    mean = sum(values) / len(values)
    variance = sum((v - mean) ** 2 for v in values) / len(values)
    return math.sqrt(variance), len(ts)


def run_one(kp, ki, kd, args, workdir):
    """Compile and run one gain combination.

    Returns (kp, ki, kd, seconds, outcome, roughness, samples, text).
    """
    name = f"kp{kp:g}_ki{ki:g}_kd{kd:g}".replace("-", "m").replace(".", "p")
    out = str(Path(workdir) / name)
    cmd = [
        sys.executable, str(SIM),
        "--scene", args.scene,
        "--mission", str(args.mission),
        "--duration", str(args.duration),
        "--out", out,
        "-D", f"WALL_KP={kp}",
        "-D", f"WALL_KI={ki}",
        "-D", f"WALL_KD={kd}",
    ]
    if args.start is not None:
        cmd += ["--start", str(args.start)]
    try:
        proc = subprocess.run(cmd, cwd=REPO, capture_output=True, text=True,
                              timeout=args.timeout)
    except subprocess.TimeoutExpired:
        return kp, ki, kd, float("nan"), "error", float("nan"), 0, "timed out"
    text = proc.stdout + proc.stderr
    seconds, outcome = classify(text)
    value, samples = roughness(out + ".csv", args.settle, args.min_window,
                               args.metric)
    return kp, ki, kd, seconds, outcome, value, samples, text


def main():
    parser = argparse.ArgumentParser(
        description="Sweep Kp, Ki, Kd and plot the trajectory roughness.")
    parser.add_argument("--kp", nargs="+", default=["0", "0.2", "0.4", "0.6"],
                        help="Kp values (default: 0 0.2 0.4 0.6)")
    parser.add_argument("--ki", nargs="+", default=["0", "0.1", "0.2", "0.4"],
                        help="Ki values (default: 0 0.1 0.2 0.4)")
    parser.add_argument("--kd", nargs="+", default=["0", "0.2", "0.5", "1"],
                        help="Kd values (default: 0 0.2 0.5 1)")
    parser.add_argument("--scene", default="mur", help="scene name (default: mur)")
    parser.add_argument("--mission", type=int, default=4,
                        help="mission number (default: 4, followWallPID)")
    parser.add_argument("--start", type=float, default=None,
                        help="initial gap in mm, as tools/sim.py --start")
    parser.add_argument("--duration", type=float, default=30,
                        help="maximum simulated time per run, in seconds (default: 30)")
    parser.add_argument("--settle", type=float, default=10,
                        help="ignore the first N seconds, the approach phase "
                             "(default: 10)")
    parser.add_argument("--min-window", type=float, default=2,
                        help="need at least N seconds of data after --settle "
                             "(default: 2)")
    parser.add_argument("--metric", choices=sorted(METRICS), default="std",
                        help="roughness metric (default: std)")
    parser.add_argument("--jobs", type=int, default=min(16, os.cpu_count() or 4),
                        help="runs in parallel (default: number of CPUs, at most 16)")
    parser.add_argument("--timeout", type=float, default=180,
                        help="timeout per run, in seconds (default: 180)")
    parser.add_argument("--vmin", type=float, default=None,
                        help="lower bound of the colour scale (default: data minimum)")
    parser.add_argument("--vmax", type=float, default=None,
                        help="upper bound of the colour scale (default: data maximum)")
    parser.add_argument("--out", default="sim/pid_sweep.png",
                        help="plot file (default: sim/pid_sweep.png)")
    parser.add_argument("--csv", default="sim/pid_sweep.csv",
                        help="results file (default: sim/pid_sweep.csv)")
    parser.add_argument("--show", action="store_true", help="also open the plot window")
    args = parser.parse_args()

    kps = parse_float_list(args.kp)
    kis = parse_float_list(args.ki)
    kds = parse_float_list(args.kd)
    combos = [(kp, ki, kd) for kp in kps for ki in kis for kd in kds]

    unit, description = METRICS[args.metric]
    print(f"{len(combos)} runs, {args.jobs} at a time, "
          f"{args.duration:g} s maximum each, roughness = {description}")

    workdir = tempfile.mkdtemp(prefix="pid-sweep-")
    results = []
    try:
        with ThreadPoolExecutor(max_workers=args.jobs) as pool:
            futures = {pool.submit(run_one, kp, ki, kd, args, workdir): (kp, ki, kd)
                       for kp, ki, kd in combos}
            done = 0
            for future in as_completed(futures):
                kp, ki, kd, seconds, outcome, value, samples, text = future.result()
                results.append((kp, ki, kd, seconds, outcome, value, samples))
                done += 1
                if math.isfinite(value):
                    state = f"{value:6.2f} {unit} ({samples} pts, {outcome})"
                elif outcome == "error":
                    state = "error"
                else:
                    state = f"no data after {args.settle:g} s ({outcome})"
                print(f"[{done:3d}/{len(combos)}] Kp={kp:<5g} Ki={ki:<5g} "
                      f"Kd={kd:<5g} -> {state}")
                if outcome == "error":
                    print(text[-500:])
    finally:
        shutil.rmtree(workdir, ignore_errors=True)

    results.sort(key=lambda r: (r[0], r[1], r[2]))

    if args.csv:
        path = Path(args.csv)
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["kp", "ki", "kd", "time_s", "outcome",
                             f"roughness_{args.metric}", "samples",
                             "settle_s", "metric"])
            for kp, ki, kd, seconds, outcome, value, samples in results:
                writer.writerow([kp, ki, kd, f"{seconds:.3f}", outcome,
                                 f"{value:.4f}" if math.isfinite(value) else "",
                                 samples, args.settle, args.metric])
        print(f"wrote {path}")

    valid = [r for r in results if math.isfinite(r[5])]
    invalid = [r for r in results if not math.isfinite(r[5])]
    survived = [r for r in valid if r[4] == "survived"]
    crashed = [r for r in valid if r[4] != "survived"]

    if valid:
        values = [r[5] for r in valid]
        vmin = args.vmin if args.vmin is not None else min(values)
        vmax = args.vmax if args.vmax is not None else max(values)
        if vmax <= vmin:
            vmax = vmin + 1.0
        norm = colors.Normalize(vmin=vmin, vmax=vmax)
    else:
        norm = colors.Normalize(vmin=0, vmax=1)
    cmap = cm.coolwarm

    fig = plt.figure(figsize=(10, 8))
    ax = fig.add_subplot(111, projection="3d")

    if survived:
        ax.scatter([r[0] for r in survived], [r[1] for r in survived],
                   [r[2] for r in survived], c=[r[5] for r in survived],
                   cmap=cmap, norm=norm, s=55, depthshade=False,
                   label="survived to the end")
    if crashed:
        ax.scatter([r[0] for r in crashed], [r[1] for r in crashed],
                   [r[2] for r in crashed], c=[r[5] for r in crashed],
                   cmap=cmap, norm=norm, s=55, marker="^", depthshade=False,
                   label="crashed after settling")
    if invalid:
        ax.scatter([r[0] for r in invalid], [r[1] for r in invalid],
                   [r[2] for r in invalid], c="lightgray", s=35, marker="x",
                   depthshade=False,
                   label=f"no data after {args.settle:g} s")

    ax.set_xlabel("Kp")
    ax.set_ylabel("Ki")
    ax.set_zlabel("Kd")
    ax.set_title(f"Trajectory roughness after {args.settle:g} s, by PID gains")
    ax.view_init(elev=22, azim=-55)

    handles = []
    if survived:
        handles.append(Line2D([0], [0], linestyle="", marker="o",
                              markerfacecolor="0.55", markeredgecolor="0.55",
                              markersize=8, label="survived to the end"))
    if crashed:
        handles.append(Line2D([0], [0], linestyle="", marker="^",
                              markerfacecolor="0.55", markeredgecolor="0.55",
                              markersize=8, label="crashed after settling"))
    if invalid:
        handles.append(Line2D([0], [0], linestyle="", marker="x",
                              color="0.7", markersize=8,
                              label=f"no data after {args.settle:g} s"))
    if handles:
        ax.legend(handles=handles, loc="upper left")

    mappable = cm.ScalarMappable(norm=norm, cmap=cmap)
    mappable.set_array([])
    cbar = fig.colorbar(mappable, ax=ax, pad=0.1, shrink=0.75)
    cbar.set_label(f"roughness ({unit}), lower = smoother")

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=150, bbox_inches="tight")
    print(f"wrote {out}")

    if args.show:
        plt.show()


if __name__ == "__main__":
    main()
