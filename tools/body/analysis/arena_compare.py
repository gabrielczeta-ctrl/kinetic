"""Compare arena bench runs (arena_bench.ps1): guard means and the player, per measure.

    python tools/body/analysis/arena_compare.py base-s7 base-s7b fix-s7 [...]
"""
import json
import os
import sys

ROOT = os.path.join("build", "overnight", "arena-bench", "runs")
MEASURES = [
    ("stance drift p95 (u)", "drift_p95_u", "{:.1f}"),
    ("stances drifting > 4 u", "drift_over_4u_share", "{:.0%}"),
    ("worst stance drift (u)", "drift_max_u", "{:.0f}"),
    ("same foot again", "same_foot_share", "{:.0%}"),
    ("longest same-foot run", "longest_same_run", "{:.0f}"),
    ("backwards p99 (u/s)", "back_p99_u", "{:.0f}"),
    ("time backwards > 105", "back_over_105_share", "{:.1%}"),
    ("asked max (u/s)", "asked_max_u", "{:.0f}"),
    ("moving, pelvis low", "low_moving_share", "{:.0%}"),
    ("pelvis p10 moving", "hip_p10_L", "{:.2f}"),
    ("knee down / min", "knee_down_episodes", "{:.1f}"),
    ("steps", "steps", "{:.0f}"),
]


def mean(values):
    values = [v for v in values if v is not None]
    return sum(values) / len(values) if values else None


def main(runs):
    data = {}
    for run in runs:
        with open(os.path.join(ROOT, run, "metrics.json"), encoding="utf-8") as f:
            bodies = json.load(f)["bodies"]
        guards = [b for name, b in bodies.items() if not name.startswith("player") and b["seconds"] > 20]
        player = next((b for name, b in bodies.items() if name.startswith("player")), None)
        data[run] = (guards, player)
    head = f"{'measure':26}" + "".join(f"{r[:12]:>13}" for r in runs) + "  | player " + " ".join(f"{r[:9]:>9}" for r in runs)
    print(head)
    for label, key, fmt in MEASURES:
        cells = []
        for run in runs:
            guards, _ = data[run]
            vals = [g.get(key) for g in guards]
            if key == "knee_down_episodes":
                vals = [g[key] / (g["seconds"] / 60) for g in guards]
            m = mean(vals)
            cells.append(fmt.format(m) if m is not None else "-")
        pcells = []
        for run in runs:
            _, p = data[run]
            v = p.get(key) if p else None
            pcells.append(fmt.format(v) if v is not None else "-")
        print(f"{label:26}" + "".join(f"{c:>13}" for c in cells) + "  | " + " ".join(f"{c:>9}" for c in pcells))


if __name__ == "__main__":
    main(sys.argv[1:])
