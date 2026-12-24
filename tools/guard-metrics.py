"""Guard-movement metrics from KINETIC play logs (the guard-movement fix's
before/after table, docs/ragdoll/GUARD-MOVEMENT-PLAN.md).

    python tools/guard-metrics.py LOG [LOG ...] [--actors REGEX] [--json]

Per log, for the actors whose id matches --actors (default: "guard"):
  fight_s            seconds from the first to the last line naming a matched actor
  duel_switches      RAGDOLL_DUEL_PATH mode flips, and per actor-minute
  stagger_plans      RAGDOLL_STAGGER_PLAN, and per actor-minute
  hold_gap           RAGDOLL_RXN2_HOLD_GAP (absorbed / raised)
  lean_mean/max      RAGDOLL_STAGGER_PLAN_END lean (rad)
  cap_gap_mean/max   capsule to centre of mass during plans (STAGGER_STEP /
                     _LANDED / PLAN_END "com=" vs "capsule=", horizontal units)
  legs_on            RAGDOLL_LEGS_LEAD on-spells: count, mean s, share >= 0.1 s
  play_metrics       RAGDOLL_PLAY_METRICS lines (actor, legs_lead share, air,
                     long_flights) when the line names the actor
  air_events         RAGDOLL_FALL_GRAB
  deaths, knockdowns, hits_on, hits_by  (FALL_DECIDED death, KNOCKDOWN down=1,
                     RAGDOLL_DEFENSE/CONTACT_OUTCOME involving the actors)
"""

import argparse
import json
import math
import re
import statistics
import sys
from collections import defaultdict

LINE = re.compile(r"^\[(\d\d):(\d\d):(\d\d\.\d+) .\] (RAGDOLL_\w+)(.*)$")
FIELD = re.compile(r'(\w+)=("[^"]*"|\S+)')


def fields(rest):
    out = {}
    for k, v in FIELD.findall(rest.replace('""', '"')):
        out[k] = v.strip('"')
    return out


def xy(text):
    try:
        parts = [float(p) for p in text.split(",")[:2]]
        return parts if len(parts) == 2 else None
    except (ValueError, AttributeError):
        return None


def analyse(path, actor_re):
    match = re.compile(actor_re, re.I)
    first = last = None
    actors = set()
    duel = stagger = 0
    hold = defaultdict(int)
    leans, gaps = [], []
    legs_on = {}
    legs_spells = []
    play = []
    air = deaths = downs = hits_on = hits_by = 0
    last_mode = {}
    day = 0.0
    prev_t = None
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            m = LINE.match(line.rstrip("\n"))
            if not m:
                continue
            h, mi, s, tag, rest = m.groups()
            t = int(h) * 3600 + int(mi) * 60 + float(s) + day
            if prev_t is not None and t < prev_t - 3600:
                day += 86400
                t += 86400
            prev_t = t
            fl = fields(rest)
            actor = fl.get("actor") or fl.get("reporter") or ""
            short = tag[len("RAGDOLL_"):]
            involved = bool(match.search(actor)) or any(
                match.search(fl.get(k, "")) for k in ("victim", "defender", "attacker", "struck", "other"))
            if involved:
                first = t if first is None else first
                last = t
            if match.search(actor):
                actors.add(actor)
            if short == "DUEL_PATH" and match.search(actor):
                mode = fl.get("mode")
                if last_mode.get(actor) is not None and last_mode[actor] != mode:
                    duel += 1
                elif last_mode.get(actor) is None:
                    duel += 1  # the first switch away from the default duel
                last_mode[actor] = mode
            elif short == "STAGGER_PLAN" and match.search(actor):
                stagger += 1
            elif short == "RXN2_HOLD_GAP" and match.search(actor):
                hold[fl.get("action", "?")] += 1
            elif short in ("STAGGER_STEP", "STAGGER_STEP_LANDED", "STAGGER_PLAN_END") and match.search(actor):
                com, cap = xy(fl.get("com")), xy(fl.get("capsule"))
                if com and cap:
                    gaps.append(math.hypot(com[0] - cap[0], com[1] - cap[1]))
                if short == "STAGGER_PLAN_END":
                    try:
                        leans.append(float(fl.get("lean", "nan")))
                    except ValueError:
                        pass
            elif short == "LEGS_LEAD" and match.search(actor):
                if fl.get("on") == "1":
                    legs_on[actor] = t
                elif actor in legs_on:
                    legs_spells.append(t - legs_on.pop(actor))
            elif short == "PLAY_METRICS":
                if not fl.get("actor") or match.search(fl.get("actor", "")):
                    play.append(fl)
            elif short == "FALL_GRAB" and match.search(actor):
                air += 1
            elif short == "FALL_DECIDED" and match.search(actor) and fl.get("cause") == "death":
                deaths += 1
            elif short == "KNOCKDOWN" and match.search(actor) and fl.get("down") == "1":
                downs += 1
            elif short == "CONTACT_OUTCOME":
                if match.search(fl.get("victim", "")):
                    hits_on += 1
                if match.search(fl.get("attacker", "")):
                    hits_by += 1
    # PLAY_METRICS (per actor once the engine names it): weighted by time.
    def num(d, k):
        try:
            return float(d.get(k, "nan"))
        except ValueError:
            return float("nan")
    # Only fighting bodies (combat=1) once the engine logs it: the town's own
    # guards walking their rounds match the actor pattern too.
    named = [p for p in play if p.get("actor") and p.get("combat", "1") == "1"]
    move = sum(num(p, "move_s") for p in named if math.isfinite(num(p, "move_s")))
    run = sum(num(p, "run_s") for p in named if math.isfinite(num(p, "run_s")))
    legs = sum(num(p, "legs_lead") * num(p, "move_s") for p in named
               if math.isfinite(num(p, "legs_lead")) and math.isfinite(num(p, "move_s")))
    air_time = sum(num(p, "air") * num(p, "run_s") for p in named
                   if math.isfinite(num(p, "air")) and math.isfinite(num(p, "run_s")))
    flights = sum(int(num(p, "long_flights")) for p in named if math.isfinite(num(p, "long_flights")))
    fight = (last - first) if first is not None else 0.0
    n = max(1, len(actors))
    per_min = lambda c: c / (fight / 60.0) / n if fight > 0 else float("nan")
    lean = [x for x in leans if math.isfinite(x)]
    return {
        "log": path,
        "actors": sorted(actors),
        "fight_s": round(fight, 1),
        "duel_switches": duel,
        "duel_switches_per_actor_min": round(per_min(duel), 2),
        "stagger_plans": stagger,
        "stagger_per_actor_min": round(per_min(stagger), 2),
        "hold_gap": dict(hold),
        "lean_mean": round(statistics.mean(lean), 3) if lean else None,
        "lean_max": round(max(lean), 3) if lean else None,
        "cap_gap_mean": round(statistics.mean(gaps), 1) if gaps else None,
        "cap_gap_max": round(max(gaps), 1) if gaps else None,
        "legs_on_spells": len(legs_spells),
        "legs_on_mean_s": round(statistics.mean(legs_spells), 3) if legs_spells else None,
        "legs_on_share_engaged": round(sum(1 for x in legs_spells if x >= 0.1) / len(legs_spells), 2) if legs_spells else None,
        "play_metrics": play,
        "pm_lines": len(named),
        "pm_move_s": round(move, 1),
        "pm_legs_lead": round(legs / move, 3) if move > 0 else None,
        "pm_run_s": round(run, 1),
        "pm_air": round(air_time / run, 3) if run > 0 else None,
        "pm_long_flights": flights,
        "pm_long_flights_per_run_min": round(flights / (run / 60.0), 2) if run > 0 else None,
        "air_events": air,
        "deaths": deaths,
        "knockdowns": downs,
        "hits_on": hits_on,
        "hits_by": hits_by,
        "hits_on_per_actor_min": round(per_min(hits_on), 2),
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("logs", nargs="+")
    ap.add_argument("--actors", default="guard")
    ap.add_argument("--json", action="store_true")
    ap.add_argument("--verbose", action="store_true", help="print every PLAY_METRICS line")
    ap.add_argument("--table", action="store_true", help="a markdown table, runs grouped by name less -N")
    args = ap.parse_args()
    verbose = args.verbose
    results = [analyse(p, args.actors) for p in args.logs]
    if args.table:
        # Group runs by their file name less a trailing "-N" (sn-on-1, sn-on-2 -> sn-on),
        # leave out runs where no blow landed (the fight never started), mean per group.
        import os
        groups = defaultdict(list)
        for r in results:
            name = re.sub(r"-\d+$", "", os.path.splitext(os.path.basename(r["log"]))[0])
            groups[name].append(r)
        cols = ["duel_switches_per_actor_min", "stagger_per_actor_min", "lean_mean", "lean_max", "cap_gap_mean",
                "cap_gap_max", "pm_legs_lead", "pm_air", "pm_long_flights_per_run_min", "air_events",
                "hits_on_per_actor_min", "knockdowns", "deaths"]
        print("| group | runs (fought/all) | " + " | ".join(cols) + " |")
        print("|---|---|" + "---|" * len(cols))
        for name, rs in groups.items():
            fought = [r for r in rs if r["hits_on"] > 0]
            cells = []
            for c in cols:
                vals = [r[c] for r in fought if isinstance(r[c], (int, float)) and math.isfinite(r[c])]
                if not vals:
                    cells.append("-")
                elif c in ("lean_max", "cap_gap_max"):
                    cells.append(f"{max(vals):.3g}")
                else:
                    cells.append(f"{statistics.mean(vals):.3g}")
            print(f"| {name} | {len(fought)}/{len(rs)} | " + " | ".join(cells) + " |")
        return
    if args.json:
        json.dump(results, sys.stdout, indent=1)
        return
    keys = ["fight_s", "duel_switches", "duel_switches_per_actor_min", "stagger_plans", "stagger_per_actor_min",
            "hold_gap", "lean_mean", "lean_max", "cap_gap_mean", "cap_gap_max", "legs_on_spells", "legs_on_mean_s",
            "legs_on_share_engaged", "air_events", "deaths", "knockdowns", "hits_on", "hits_by", "hits_on_per_actor_min",
            "pm_lines", "pm_move_s", "pm_legs_lead", "pm_run_s", "pm_air", "pm_long_flights",
            "pm_long_flights_per_run_min"]
    for r in results:
        print(f"== {r['log']}  actors={len(r['actors'])} {r['actors'][:4]}")
        for k in keys:
            print(f"  {k:30s} {r[k]}")
        if verbose:
            for p in r["play_metrics"]:
                print("  play_metrics", " ".join(f"{k}={v}" for k, v in p.items()))


if __name__ == "__main__":
    main()
