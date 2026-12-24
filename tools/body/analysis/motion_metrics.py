"""Movement scorecard from a motion recording (OPENMW_RAGDOLL_MOTION_RECORD), beside the references.

    python tools/body/analysis/motion_metrics.py motion_20261127_203241.csv
        [--refs build/reference-motion/ref_all.json] [--video "OpenMW 2026-11-27 20-32-41.mp4"]
        [--player] [--json out.json]

Per body (NPCs; the player too with --player; a calm NPC drawn as the game's animation is left
out while it is - K2_CALM's draw column): the same measures as reference_metrics.py
runs on the motion-capture clips (docs/ragdoll/MOVEMENT-TARGET.html), in game units
(leg L = 77 u):
  - stance drift: how far a foot moves over one stance (contact, not swinging, within
    0.06 L of the local ground), its first and last 0.05 s left out (the foot body's centre: its heel-toe roll adds 1-3 u);
  - same foot: of the steps chained within 0.8 s, how many reuse the foot that just stepped;
  - settled stance width: feet apart while both are down and the pelvis is still for 0.5 s;
  - pelvis speed, backwards speed (against the capsule's facing), speed asked;
  - lean: pelvis to head, from vertical;
  - knee down: a shin within 0.06 L of the floor under the feet for 0.2 s or more, upright
    (not toppled, pelvis over 0.4 L);
  - moving low: of the time the pelvis moves over 0.5 L/s, the share with the pelvis under
    0.8 of the body's own standing height (a body sinking while it is towed along).
With --video (the capture's file name, for its start time) it lists the worst moments in
video time, to look at in the review viewer.
"""
import argparse
import csv
import json
import math
import os
import re
import statistics as st
from collections import defaultdict

L = 77.0


def load(path):
    """Rows per body: name, plus #n where several bodies share a name (the id column,
    the reference's own number; recordings before it had none)."""
    by_id = defaultdict(list)
    with open(path, newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            by_id[(r["actor"].strip('"'), r.get("id", ""))].append(r)
    names = defaultdict(list)
    for name, ident in by_id:
        names[name].append(ident)
    rows = {}
    for (name, ident), rs in by_id.items():
        label = name if len(names[name]) == 1 else f"{name}#{sorted(names[name]).index(ident) + 1}"
        rows[label] = rs
    return rows


def num(r, k):
    v = r.get(k, "")
    return float(v) if v not in ("", None) else math.nan


def visible(r):
    """The physical body is what is drawn: K2_CALM draws a calm NPC as the game's animation
    (the draw column, recordings from 28 Nov on; older ones have none and count as visible)."""
    v = r.get("draw", "")
    return v in ("", None) or float(v) < 0.5


def segments(flags, min_len):
    out, start = [], None
    for i, v in enumerate(list(flags) + [False]):
        if v and start is None:
            start = i
        elif not v and start is not None:
            if i - start >= min_len:
                out.append((start, i))
            start = None
    return out


def pct(values, p):
    v = sorted(x for x in values if not math.isnan(x))
    if not v:
        return math.nan
    return v[min(len(v) - 1, int(p * (len(v) - 1) + 0.5))]


def analyse(rows):
    t = [num(r, "sod") for r in rows]
    # a body can be rebuilt or leave range: split where the clock jumps
    n = len(rows)
    dt = st.median([b - a for a, b in zip(t, t[1:]) if 0 < b - a < 0.2] or [1 / 60])
    fps = 1.0 / dt
    # the local ground: the lower foot's lowest point within +-1 s (the arena is flat; a town is not)
    low_foot = [min(num(r, "l_z"), num(r, "r_z")) for r in rows]
    span = max(1, int(round(fps)))
    ground = []
    for i in range(n):
        window = [z for z in low_foot[max(0, i - span):i + span + 1] if not math.isnan(z)]
        ground.append(min(window) if window else math.nan)
    feet = {}
    for side, p in (("Left", "l"), ("Right", "r")):
        xy = [(num(r, p + "_x"), num(r, p + "_y")) for r in rows]
        z = [num(r, p + "_z") for r in rows]
        swing = [r[p + "_swing"] == "1" for r in rows]
        # down = the support estimate says so and Footfall is not swinging it (a swing
        # can skim the floor and still read as support)
        # ... on a standing, powered body (a body lying down or let go is not standing on its feet)
        # ... and near the local ground: the walk animation's feet can read as support across a
        # whole stride, so a lifted foot (over 0.06 L up) ends the stance whatever the flag says
        contact = [r[p + "_contact"] == "1" and not sw and r["powered"] == "1" and r["toppled"] == "0"
                   and num(r, p + "_z") - g < 0.06 * L and visible(r) for r, sw, g in zip(rows, swing, ground)]
        feet[side] = (xy, z, contact, swing)
    floor = pct([z for s in feet.values() for z in s[1]], 0.03)
    pel = [(num(r, "pelvis_x"), num(r, "pelvis_y"), num(r, "pelvis_z")) for r in rows]
    head = [(num(r, "head_x"), num(r, "head_y"), num(r, "head_z")) for r in rows]
    yaw = [num(r, "yaw") for r in rows]
    asked = [math.hypot(num(r, "asked_x"), num(r, "asked_y")) for r in rows]
    w = max(1, int(round(0.1 * fps)))
    speed, back = [], []
    for i in range(n):
        j = min(n - 1, i + w)
        if t[j] - t[i] <= 0 or t[j] - t[i] > 0.5:
            speed.append(math.nan); back.append(math.nan); continue
        vx = (pel[j][0] - pel[i][0]) / (t[j] - t[i])
        vy = (pel[j][1] - pel[i][1]) / (t[j] - t[i])
        if not (visible(rows[i]) and visible(rows[j])):
            speed.append(math.nan); back.append(math.nan); continue
        speed.append(math.hypot(vx, vy))
        back.append(-(vx * math.sin(yaw[i]) + vy * math.cos(yaw[i])))
    # stance drift
    edge = max(1, int(round(0.05 * fps)))
    drifts = []
    worst_drift = []
    for side, (xy, z, contact, swing) in feet.items():
        for a, b in segments(contact, max(1, int(0.2 * fps))):
            c0, c1 = a + edge, b - 1 - edge
            if c1 <= c0 or t[c1] - t[c0] > 10:
                continue
            d = math.dist(xy[c0], xy[c1])
            drifts.append(d)
            worst_drift.append((d, t[a], t[b - 1], side))
    # steps
    steps = []
    for side, (xy, z, contact, swing) in feet.items():
        segs = segments(contact, max(1, int(0.06 * fps)))
        for a, b in zip(segs, segs[1:]):
            if t[b[0]] - t[a[1] - 1] < 0.1:
                continue
            travel = math.dist(xy[a[1] - 1], xy[b[0]])
            if travel > 0.15 * L:
                steps.append((t[b[0]], side, travel))
    steps.sort()
    chained = same = 0
    run = longest = 1
    runs = []
    for p, q in zip(steps, steps[1:]):
        if q[0] - p[0] < 0.8:
            chained += 1
            if q[1] == p[1]:
                same += 1; run += 1
                if run >= 3:
                    runs.append((run, q[0], q[1]))
                longest = max(longest, run)
            else:
                run = 1
        else:
            run = 1
    # settled width
    still = [feet["Left"][2][i] and feet["Right"][2][i] and not math.isnan(speed[i]) and speed[i] < 0.12 * L
             for i in range(n)]
    widths = []
    for a, b in segments(still, int(0.5 * fps)):
        widths.append(st.median(math.dist(feet["Left"][0][i], feet["Right"][0][i]) for i in range(a, b)))
    # lean
    lean = []
    for r, p, h in zip(rows, pel, head):
        if r["powered"] != "1" or r["toppled"] != "0" or not visible(r):
            continue
        dx, dy, dz = h[0] - p[0], h[1] - p[1], h[2] - p[2]
        m = math.sqrt(dx * dx + dy * dy + dz * dz)
        if m > 0 and not math.isnan(m):
            lean.append(math.degrees(math.acos(max(-1, min(1, dz / m)))))
    # knee down
    kneel = []
    # pelvis height over the local ground (L when standing straight)
    hip_h = [p[2] - g for p, g in zip(pel, ground)]
    for k in ("lshin_z", "rshin_z"):
        # upright only: not toppled, and the pelvis off the ground (a body lying down, or a corpse,
        # has its shins on the floor too)
        low = [num(r, k) - g < 0.06 * L and r["toppled"] == "0" and h > 0.4 * L and visible(r)
               for r, g, h in zip(rows, ground, hip_h)]
        for a, b in segments(low, int(0.2 * fps)):
            kneel.append((t[a], t[b - 1], k[0]))
    # moving while sunk low: the pelvis under 0.8 of this body's own standing height (its 90th
    # percentile while still) while it moves over 0.5 L/s, upright (the foot body's centre sits
    # higher than a toe marker, so heights are compared as shares of standing, not in L)
    stand = pct([h for h, v in zip(hip_h, speed) if not math.isnan(v) and v < 0.12 * L and h > 0.4 * L], 0.9)
    if math.isnan(stand):
        stand = pct(hip_h, 0.9)
    moving = [not math.isnan(v) and v > 0.5 * L and h > 0.4 * L for v, h in zip(speed, hip_h)]
    low_moving = sum(1 for m, h in zip(moving, hip_h) if m and h < 0.8 * stand)
    # moving while sunk low: the pelvis under 0.8 of this body's own standing height (its 90th
    # percentile while still) while it moves over 0.5 L/s, upright (the foot body's centre sits
    # higher than a toe marker, so heights are compared as shares of standing, not in L)
    stand = pct([h for h, v in zip(hip_h, speed) if not math.isnan(v) and v < 0.12 * L and h > 0.4 * L], 0.9)
    if math.isnan(stand):
        stand = pct(hip_h, 0.9)
    moving = [not math.isnan(v) and v > 0.5 * L and h > 0.4 * L for v, h in zip(speed, hip_h)]
    low_moving = sum(1 for m, h in zip(moving, hip_h) if m and h < 0.8 * stand)
    secs = sum(min(b - a, 0.2) for a, b in zip(t, t[1:]) if b > a)
    return {
        "seconds": round(secs, 1), "fps": round(fps),
        "stances": len(drifts), "drift_p50_u": round(pct(drifts, 0.5), 2), "drift_p95_u": round(pct(drifts, 0.95), 2),
        "drift_over_4u_share": round(sum(d > 4 for d in drifts) / len(drifts), 3) if drifts else None,
        "drift_max_u": round(max(drifts), 1) if drifts else None,
        "steps": len(steps), "chained": chained, "same_foot": same,
        "same_foot_share": round(same / chained, 3) if chained else None, "longest_same_run": longest if chained else None,
        "settled_width_u": [round(x, 1) for x in widths],
        "speed_p95_u": round(pct(speed, 0.95), 1), "speed_max_u": round(pct(speed, 1.0), 1),
        "back_p99_u": round(pct(back, 0.99), 1), "back_max_u": round(pct(back, 1.0), 1),
        "back_over_105_share": round(sum(b > 105 for b in back if not math.isnan(b)) / max(1, sum(not math.isnan(b) for b in back)), 3),
        "asked_max_u": round(max(asked), 1), "asked_over_250_s": round(sum(a > 250 for a in asked) * dt, 1),
        "lean_p50": round(pct(lean, 0.5), 1), "lean_p95": round(pct(lean, 0.95), 1),
        "knee_down_episodes": len(kneel),
        "low_moving_share": round(low_moving / max(1, sum(moving)), 3),
        "hip_p10_L": round(pct([h / stand for h, m in zip(hip_h, moving) if m], 0.10), 2),
        "_worst_drift": sorted(worst_drift, reverse=True)[:5], "_same_runs": sorted(runs, reverse=True)[:5],
        "_kneel": kneel[:10],
    }


REF_GROUPS = {
    "push & stumble": lambda c: c.startswith(("pushAndStumble", "push1")),
    "fight": lambda c: c.startswith("fight"),
    "boxing": lambda c: c[:5] in ("13_17", "13_18", "14_01", "14_02", "14_03", "15_13", "17_10"),
    "walk": lambda c: c.startswith("walk"),
}


def ref_summary(path):
    refs = json.load(open(path, encoding="utf-8"))
    out = {}
    for name, f in REF_GROUPS.items():
        rs = [r for r in refs if f(r["clip"])]
        if not rs:
            continue
        ch = sum(r["chained"] for r in rs)
        w = [x for r in rs for x in r["settled_width_u"]]
        secs = sum(r["seconds"] for r in rs)
        out[name] = {
            "drift_p95_u": st.median(r["drift_p95_u"] for r in rs),
            "drift_over_4u_share": st.median(r["drift_over_4u_share"] for r in rs),
            "same_foot_share": sum(r["same_foot"] for r in rs) / ch if ch else None,
            "longest_same_run": max(r["longest_same_run"] or 0 for r in rs),
            "settled_width_p50_u": pct(w, 0.5) if w else None,
            "back_p99_u": st.median(r["back_p99_u"] for r in rs),
            "back_over_105_share": sum(r["back_over_105_share"] * r["seconds"] for r in rs) / secs,
            "lean_p50": st.median(r["lean_p50"] for r in rs),
            "knee_per_min": sum(r["knee_down_episodes"] for r in rs) / (secs / 60),
            "low_moving_share": (sum(r.get("low_moving_share", 0) * r["seconds"] for r in rs) / secs
                                 if all("low_moving_share" in r for r in rs) else None),
            "hip_p10_L": st.median(r["hip_p10_L"] for r in rs) if all("hip_p10_L" in r for r in rs) else None,
        }
    return out


def video_start(name):
    m = re.search(r"(\d{4})-(\d\d)-(\d\d) (\d\d)-(\d\d)-(\d\d)", name or "")
    return int(m[4]) * 3600 + int(m[5]) * 60 + int(m[6]) if m else None


def fmt_t(sod, v0):
    if v0 is None:
        return f"{int(sod // 3600):02d}:{int(sod % 3600 // 60):02d}:{sod % 60:04.1f}"
    s = sod - v0
    return f"{int(s // 60)}:{s % 60:04.1f}"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv")
    ap.add_argument("--refs", default=os.path.join("build", "reference-motion", "ref_all.json"))
    ap.add_argument("--video")
    ap.add_argument("--player", action="store_true")
    ap.add_argument("--json")
    a = ap.parse_args()
    v0 = video_start(a.video)
    bodies = load(a.csv)
    results = {}
    for actor, rows in sorted(bodies.items()):
        if actor.split("#")[0] == "player" and not a.player:
            continue
        if len(rows) < 60:
            continue
        results[actor] = analyse(rows)
    refs = ref_summary(a.refs) if os.path.exists(a.refs) else {}
    print(f"{'measure':28}" + "".join(f"{k[:14]:>15}" for k in results) + "".join(f"{('ref ' + k)[:16]:>17}" for k in refs))

    def line(label, key, rkey=None, f="{:.2f}"):
        cells = "".join(f"{(f.format(r[key]) if r.get(key) is not None else '-'):>15}" for r in results.values())
        rcells = "".join(f"{(f.format(r[rkey or key]) if r.get(rkey or key) is not None else '-'):>17}" for r in refs.values())
        print(f"{label:28}{cells}{rcells}")

    print(f"{'seconds recorded':28}" + "".join(f"{r['seconds']:>15.0f}" for r in results.values()))
    line("stance drift p95 (u)", "drift_p95_u")
    line("stances drifting > 4 u", "drift_over_4u_share", f="{:.1%}")
    print(f"{'worst stance drift (u)':28}" + "".join(f"{(r['drift_max_u'] or 0):>15.0f}" for r in results.values()))
    line("same foot again", "same_foot_share", f="{:.1%}")
    line("longest same-foot run", "longest_same_run", f="{:.0f}")
    for r in results.values():
        r["settled_width_p50_u"] = pct(r["settled_width_u"], 0.5) if r["settled_width_u"] else None
    line("settled feet apart p50 (u)", "settled_width_p50_u", f="{:.0f}")
    line("backwards speed p99 (u/s)", "back_p99_u", f="{:.0f}")
    line("time backwards > 105 u/s", "back_over_105_share", f="{:.1%}")
    print(f"{'speed asked max (u/s)':28}" + "".join(f"{r['asked_max_u']:>15.0f}" for r in results.values()))
    line("lean p50 (deg)", "lean_p50", f="{:.0f}")
    for r in results.values():
        r["knee_per_min"] = r["knee_down_episodes"] / max(r["seconds"] / 60, 1e-6)
    line("knee down per minute", "knee_per_min")
    line("moving, pelvis < 0.8 standing", "low_moving_share", f="{:.1%}")
    line("pelvis p10 moving (x standing)", "hip_p10_L")
    print()
    print("Where to look" + (" (video time)" if v0 is not None else " (time of day)") + ":")
    for actor, r in results.items():
        for d, ta, tb, side in r["_worst_drift"][:3]:
            if d > 10:
                print(f"  {actor}: {side.lower()} foot slid {d:.0f} u while down, {fmt_t(ta, v0)}-{fmt_t(tb, v0)}")
        for run, tq, side in r["_same_runs"][:3]:
            print(f"  {actor}: {run} {side.lower()} steps in a row, ending {fmt_t(tq, v0)}")
        for ta, tb, k in r["_kneel"][:5]:
            print(f"  {actor}: {'left' if k == 'l' else 'right'} knee down {fmt_t(ta, v0)}-{fmt_t(tb, v0)}")
    if a.json:
        clean = {k: {x: y for x, y in r.items() if not x.startswith("_")} for k, r in results.items()}
        json.dump({"bodies": clean, "refs": refs}, open(a.json, "w", encoding="utf-8", newline="\n"), indent=1)


if __name__ == "__main__":
    main()
