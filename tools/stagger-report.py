"""Where every stagger plan in a play log ended up: the feet, the lean, the balance.

    python tools/stagger-report.py <openmw.log> [--video-start HH:MM:SS] [--actor TEXT]

Reads RAGDOLL_STAGGER_PLAN / RAGDOLL_STAGGER_PLAN_END pairs. With --video-start
(a capture's start time, from its file name) the times are the video's, m:ss;
without it they are the log's clock. The last lines are the summary a fix is
judged by:

    ended caught    the capture point back between the feet when the plan ended
    feet together   the feet under 18 units apart at the end (a stance is 25-40)
    one foot up     one foot 6+ units higher than the other at the end, of the plans
                    ending under 60 u/s (R3, research falls.md 6: a body ending its plan
                    at run speed has a foot up because it runs; "(all N%)" counts every plan)
    hard lean       the plan's largest lean 0.7 or more (0.7 = 35 degrees)

Baseline, play of 2026-11-24 09:26 (commit 1d46a7b):
    NPCs   125 plans: ended caught 10%, feet together 32%, one foot up 21%, hard lean 5
    player  42 plans: ended caught  5%, feet together 52%, one foot up 38%, hard lean 9
"""
import math
import re
import sys

args = sys.argv[1:]
video_start = None
only = None
if "--video-start" in args:
    i = args.index("--video-start")
    h, m, s = args[i + 1].split(":")
    video_start = int(h) * 3600 + int(m) * 60 + float(s)
    del args[i:i + 2]
if "--actor" in args:
    i = args.index("--actor")
    only = args[i + 1].lower()
    del args[i:i + 2]
if len(args) != 1:
    sys.exit(__doc__)


def stamp(seconds):
    if seconds is None:
        return "?"
    if video_start is None:
        return "%02d:%02d:%04.1f" % (seconds // 3600, seconds % 3600 // 60, seconds % 60)
    t = seconds - video_start
    return "%s%d:%04.1f" % ("-" if t < 0 else "", abs(t) // 60, abs(t) % 60)


def vec(text):
    return [float(x) for x in text.split(",")]


line_re = re.compile(r"^\[(\d\d):(\d\d):(\d\d\.\d+) .\] (RAGDOLL_STAGGER_PLAN(?:_END)?) (.*)$")
kv_re = re.compile(r'(\w+)=("[^"]*"|\S+)')
starts = {}
rows = []
for raw in open(args[0], encoding="utf-8", errors="replace"):
    m = line_re.match(raw.rstrip())
    if not m:
        continue
    t = int(m.group(1)) * 3600 + int(m.group(2)) * 60 + float(m.group(3))
    kv = dict((k, v.strip('"')) for k, v in kv_re.findall(m.group(5)))
    actor = kv.get("actor", "")
    if m.group(4) == "RAGDOLL_STAGGER_PLAN":
        starts[actor] = (t, kv)
        continue
    if only and only not in actor.lower():
        continue
    start = starts.pop(actor, (None, {}))
    left, right, com, cap = vec(kv["l"]), vec(kv["r"]), vec(kv["com"]), vec(kv["cap"])
    mid = [(left[0] + right[0]) / 2, (left[1] + right[1]) / 2]
    rows.append({
        "start": start[0], "end": t, "actor": actor, "cause": start[1].get("cause", "?"),
        "tier": start[1].get("tier", "?"), "dv": float(start[1].get("dv", 0)), "planned": start[1].get("steps", "?"),
        "steps": kv["steps"], "outside": kv["capture_outside"] == "1", "speed": float(kv["speed"]),
        "off": float(kv["capture_off"]), "lean": float(kv["lean"]), "gave_up": kv["gave_up"],
        "sep": math.hypot(left[0] - right[0], left[1] - right[1]), "dz": right[2] - left[2],
        "com_feet": math.hypot(com[0] - mid[0], com[1] - mid[1]),
        "cap_feet": math.hypot(cap[0] - mid[0], cap[1] - mid[1]), "contact": kv.get("contact", "?"),
    })

print("start    end      actor             cause  tier     dv plan took out speed  off  lean gave   feet r-l_z com-feet contact")
for r in rows:
    flags = (" TOGETHER" if r["sep"] < 18 else "") + (" ONE-UP" if abs(r["dz"]) > 6 else "") \
        + (" HARD-LEAN" if r["lean"] >= 0.7 else "")
    print("%-8s %-8s %-17s %-6s %-7s %4.0f %4s %4s %3d %5.0f %4.0f  %.2f %-5s %5.1f %5.1f %8.1f %-7s%s" % (
        stamp(r["start"]), stamp(r["end"]), r["actor"][:17], r["cause"][:6], r["tier"], r["dv"], r["planned"],
        r["steps"], r["outside"], r["speed"], r["off"], r["lean"], r["gave_up"], r["sep"], r["dz"], r["com_feet"],
        r["contact"], flags))


def summary(label, group):
    n = len(group)
    if not n:
        return
    caught = sum(1 for r in group if not r["outside"])
    together = sum(1 for r in group if r["sep"] < 18)
    up_all = sum(1 for r in group if abs(r["dz"]) > 6)
    slow = [r for r in group if r["speed"] < 60.0]
    up = sum(1 for r in slow if abs(r["dz"]) > 6)
    lean = sum(1 for r in group if r["lean"] >= 0.7)
    gave = sum(1 for r in group if r["gave_up"] != "-")
    print("%-8s %3d plans: ended caught %d%%, feet together %d%%, one foot up %d%% of %d ending slow (all %d%%), hard lean %d, gave up %d" % (
        label, n, round(100.0 * caught / n), round(100.0 * together / n),
        round(100.0 * up / len(slow)) if slow else 0, len(slow), round(100.0 * up_all / n), lean, gave))


print()
summary("NPCs", [r for r in rows if r["actor"] != "player"])
summary("player", [r for r in rows if r["actor"] == "player"])

# Round 2 A: the per-step trace (RAGDOLL_STAGGER_STEP_LANDED, on by default
# from 1a27a65): how far each step came down from its plan, the feet apart
# at the touchdown, and whether the capture point was still past the landed
# foot (a step that landed short).
step_re = re.compile(r"^\[(\d\d):(\d\d):(\d\d\.\d+) .\] RAGDOLL_STAGGER_STEP_LANDED (.*)$")
landed = []
for raw in open(args[0], encoding="utf-8", errors="replace"):
    m = step_re.match(raw.rstrip())
    if not m:
        continue
    kv = dict((k, v.strip('"')) for k, v in kv_re.findall(m.group(4)))
    if only and only not in kv.get("actor", "").lower():
        continue
    at, cap = vec(kv["at"]), vec(kv["cap"])
    landed.append({"actor": kv.get("actor", ""), "miss": float(kv["miss"]), "apart": float(kv["apart"]),
                   "past": math.hypot(cap[0] - at[0], cap[1] - at[1])})


def step_summary(label, group):
    n = len(group)
    if not n:
        return
    misses = sorted(r["miss"] for r in group)
    print("%-8s %3d steps: median miss %.1f u, feet under 18 u apart at touchdown %d%%, capture point 15+ u past the landed foot %d%%" % (
        label, n, misses[n // 2], round(100.0 * sum(1 for r in group if r["apart"] < 18) / n),
        round(100.0 * sum(1 for r in group if r["past"] > 15) / n)))


if landed:
    step_summary("NPC steps", [r for r in landed if r["actor"] != "player"])
    step_summary("player", [r for r in landed if r["actor"] == "player"])
