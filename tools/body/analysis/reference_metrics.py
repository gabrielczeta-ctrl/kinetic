"""Scorecard metrics on reference motion capture (BVH), in game units.

    python -I tools/body/analysis/reference_metrics.py build/reference-motion/ref_all.json         build/reference-motion/lafan1/*.bvh build/reference-motion/cmu/*.bvh

The clips (LaFAN1, CMU; build/reference-motion, git-ignored) and what each measure means:
docs/ragdoll/MOVEMENT-TARGET.html. motion_metrics.py runs the same measures on the game's
motion recordings (OPENMW_RAGDOLL_MOTION_RECORD).

Everything is measured in leg lengths L (thigh + shin from the skeleton offsets), then
scaled to the game's guard (L = 77 u). Y is up in both LaFAN1 (cm) and the CMU/Hahne BVH.
"""
import json, math, os, sys
import numpy as np

GAME_L = 77.0


def parse_bvh(path):
    toks = open(path, encoding="utf-8", errors="replace").read().split()
    i = 0
    joints = []  # (name, parent, offset, channels)
    stack = []
    while toks[i] != "MOTION":
        t = toks[i]
        if t in ("ROOT", "JOINT"):
            joints.append([toks[i + 1], stack[-1] if stack else -1, None, []])
            i += 2
        elif t == "End":
            joints.append([None, stack[-1], None, []])
            i += 2
        elif t == "{":
            stack.append(len(joints) - 1)
            i += 1
        elif t == "}":
            stack.pop()
            i += 1
        elif t == "OFFSET":
            joints[stack[-1]][2] = np.array([float(x) for x in toks[i + 1:i + 4]])
            i += 4
        elif t == "CHANNELS":
            n = int(toks[i + 1])
            joints[stack[-1]][3] = toks[i + 2:i + 2 + n]
            i += 2 + n
        else:
            i += 1
    nframes = int(toks[i + 2])
    ftime = float(toks[i + 5])
    data = np.array(toks[i + 6:i + 6 + nframes * sum(len(j[3]) for j in joints)], dtype=float)
    data = data.reshape(nframes, -1)
    return joints, data, ftime


def rot(axis, deg):
    a = np.radians(deg)
    c, s = np.cos(a), np.sin(a)
    n = len(a)
    m = np.zeros((n, 3, 3))
    if axis == "X":
        m[:, 0, 0] = 1; m[:, 1, 1] = c; m[:, 1, 2] = -s; m[:, 2, 1] = s; m[:, 2, 2] = c
    elif axis == "Y":
        m[:, 1, 1] = 1; m[:, 0, 0] = c; m[:, 0, 2] = s; m[:, 2, 0] = -s; m[:, 2, 2] = c
    else:
        m[:, 2, 2] = 1; m[:, 0, 0] = c; m[:, 0, 1] = -s; m[:, 1, 0] = s; m[:, 1, 1] = c
    return m


def fk(joints, data):
    n = data.shape[0]
    pos = {}
    rots = []
    col = 0
    for idx, (name, parent, off, ch) in enumerate(joints):
        local_r = np.tile(np.eye(3), (n, 1, 1))
        local_t = np.tile(off, (n, 1))
        for c in ch:
            v = data[:, col]; col += 1
            if c.endswith("position"):
                local_t[:, "XYZ".index(c[0])] = v
            else:
                local_r = local_r @ rot(c[0], v)
        if parent < 0:
            R, T = local_r, local_t
        else:
            pR, pT = rots[parent]
            R = pR @ local_r
            T = pT + np.einsum("nij,nj->ni", pR, local_t)
        rots.append((R, T))
        if name:
            pos[name] = T
    return pos


def pick(pos, *names):
    for n in names:
        if n in pos:
            return pos[n]
    raise KeyError(names)


def segments(mask, min_len):
    out, start = [], None
    for k, v in enumerate(list(mask) + [False]):
        if v and start is None:
            start = k
        elif not v and start is not None:
            if k - start >= min_len:
                out.append((start, k))
            start = None
    return out


def analyse(path):
    joints, data, dt = parse_bvh(path)
    pos = fk(joints, data)
    names = [j[0] for j in joints if j[0]]
    off = {j[0]: j[2] for j in joints if j[0]}
    upl = "LeftUpLeg"
    L = np.linalg.norm(off["LeftLeg"]) + np.linalg.norm(off["LeftFoot"])
    k = GAME_L / L  # game units per reference unit
    fps = 1.0 / dt
    hips = pos["Hips"]
    lh, rh = pos["LeftUpLeg"], pos["RightUpLeg"]
    neck = pick(pos, "Neck", "Neck1", "Spine2", "Spine1")
    feet = {}
    for side in ("Left", "Right"):
        ankle = pos[side + "Foot"]
        toe = pick(pos, side + "Toe", side + "ToeBase")
        low = np.where((ankle[:, 1] < toe[:, 1])[:, None], ankle, toe)
        feet[side] = (ankle, toe, low, pos[side + "Leg"])
    floor = np.percentile(np.concatenate([feet[s][2][:, 1] for s in feet]), 2)
    # facing: horizontal perpendicular of the hip line (right -> left) with Y up
    across = lh - rh
    fwd = np.stack([-across[:, 2], np.zeros(len(across)), across[:, 0]], 1)
    fwd /= np.linalg.norm(fwd, axis=1, keepdims=True) + 1e-9
    # make forward point the way the toes point, on average
    toe_dir = (feet["Left"][1] + feet["Right"][1] - feet["Left"][0] - feet["Right"][0]) / 2
    if np.mean(np.sum(toe_dir[:, [0, 2]] * fwd[:, [0, 2]], 1)) < 0:
        fwd = -fwd
    # smooth pelvis velocity over ~0.1 s
    w = max(1, int(round(0.1 * fps)))
    hp = hips[:, [0, 2]]
    vel = (hp[w:] - hp[:-w]) / (w * dt)
    vel = np.vstack([vel, np.repeat(vel[-1:], w, 0)])
    speed = np.linalg.norm(vel, axis=1)
    along = np.sum(vel * fwd[:, [0, 2]], 1)
    # contacts: the heel (ankle joint) or the toe down, each against its own resting height
    sw = max(1, int(round(0.05 * fps)))  # speeds over 0.05 s, so 120 fps jitter doesn't read as sliding

    def hspeed(p):
        v = np.linalg.norm(p[sw:, [0, 2]] - p[:-sw, [0, 2]], axis=1) / (sw * dt)
        return np.append(v, np.repeat(v[-1:], sw))

    contact, fspeed, mid = {}, {}, {}
    for s, (ankle, toe, low, knee) in feet.items():
        a_rest = np.percentile(ankle[:, 1], 3)
        t_rest = np.percentile(toe[:, 1], 3)
        va, vt = hspeed(ankle), hspeed(toe)
        # down = low AND nearly still (a swinging toe skims the floor, so height alone is not contact)
        a_down = (ankle[:, 1] - a_rest < 0.05 * L) & (va < 0.5 * L)
        t_down = (toe[:, 1] - t_rest < 0.05 * L) & (vt < 0.5 * L)
        contact[s] = a_down | t_down
        # the part that is down is the part that should not slide (heel strike: heel; toe-off: toe)
        fspeed[s] = np.where(a_down & t_down, np.minimum(va, vt), np.where(a_down, va, vt))
        mid[s] = (ankle + toe) / 2
    # skate: contact frames whose planted part moves faster than 0.2 m/s (0.22 L/s)
    cframes = np.concatenate([fspeed[s][contact[s]] for s in feet])
    skate = float(np.mean(cframes > 0.22 * L)) if len(cframes) else float("nan")
    flat = np.concatenate([fspeed[s][contact[s]] for s in feet])
    skate_flat = float(np.mean(flat > 0.5 * L)) if len(flat) else float("nan")  # gross sliding, > 0.45 m/s
    # stance drift: for each stance of 0.2 s or more, how far the planted part travels over its
    # core (first and last 0.05 s left out); the smaller of heel and toe travel
    drifts = []
    edge = int(round(0.05 * fps))
    for s, (ankle, toe, low, knee) in feet.items():
        for a, b in segments(contact[s], max(1, int(0.2 * fps))):
            c0, c1 = a + edge, b - 1 - edge
            if c1 <= c0:
                continue
            da = np.linalg.norm(ankle[c1, [0, 2]] - ankle[c0, [0, 2]])
            dtoe = np.linalg.norm(toe[c1, [0, 2]] - toe[c0, [0, 2]])
            drifts.append(min(da, dtoe) * k)
    drifts = np.array(drifts) if drifts else np.array([np.nan])
    # steps: touchdowns after a real swing (contact lost >= 0.1 s) that moved the foot > 0.15 L
    steps = []
    minlen = max(1, int(0.06 * fps))
    for s, (ankle, toe, low, knee) in feet.items():
        segs = segments(contact[s], minlen)
        for a, b in zip(segs, segs[1:]):
            if (b[0] - a[1]) * dt < 0.1:
                continue
            travel = np.linalg.norm(mid[s][b[0], [0, 2]] - mid[s][a[1] - 1, [0, 2]])
            if travel > 0.15 * L:
                steps.append((b[0] * dt, s, travel))
    steps.sort()
    chained = same = 0
    run = longest = 1
    for p, q in zip(steps, steps[1:]):
        if q[0] - p[0] < 0.8:
            chained += 1
            if q[1] == p[1]:
                same += 1; run += 1; longest = max(longest, run)
            else:
                run = 1
        else:
            run = 1
    # settled stance: both feet down, pelvis slow for >= 0.5 s
    still = contact["Left"] & contact["Right"] & (speed < 0.12 * L)
    widths = []
    for a, b in segments(still, int(0.5 * fps)):
        d = np.linalg.norm(feet["Left"][0][a:b, [0, 2]] - feet["Right"][0][a:b, [0, 2]], axis=1)
        widths.append(float(np.median(d)))
    # lean: trunk from hips to neck, angle from vertical
    trunk = neck - hips
    lean = np.degrees(np.arccos(np.clip(trunk[:, 1] / np.linalg.norm(trunk, axis=1), -1, 1)))
    running = speed > 2.5 * L
    # recoveries: pelvis goes from < 0.3 L/s to > 0.8 L/s and back under 0.2 L/s for 0.3 s
    rec = []
    t = 0
    n = len(speed)
    while t < n - 1:
        if speed[t] < 0.3 * L and t + 1 < n and speed[t + 1] >= 0.3 * L:
            u = t + 1
            peak = speed[u]
            while u < n and speed[u] >= 0.3 * L:
                peak = max(peak, speed[u]); u += 1
            if peak > 0.8 * L:
                # settle: first point after which speed stays < 0.2 L for 0.3 s
                v = u
                hold = int(0.3 * fps)
                while v < n - hold and not np.all(speed[v:v + hold] < 0.2 * L):
                    v += 1
                if v < n - hold:
                    t0, t1 = t * dt, v * dt
                    nst = sum(1 for st in steps if t0 <= st[0] <= t1)
                    rec.append({"t": round(t0, 2), "dur": round(t1 - t0, 2), "steps": nst,
                                "peak": round(float(peak * k), 1)})
            t = u
        else:
            t += 1
    # knees near the floor
    kneel = 0
    for s in feet:
        kh = feet[s][3][:, 1] - floor
        kneel += len(segments(kh < 0.18 * L, int(0.2 * fps)))
    back = -along
    # moving while sunk low (motion_metrics.py's measure): hips under 0.8 of their own standing
    # height (90th percentile while still) while they move over 0.5 L/s, hips over 0.4 L
    hip_h = (hips[:, 1] - floor) / L
    slow = (speed < 0.12 * L) & (hip_h > 0.4)
    stand = float(np.percentile(hip_h[slow], 90)) if slow.any() else float(np.percentile(hip_h, 90))
    moving = (speed > 0.5 * L) & (hip_h > 0.4)
    low_moving = float(np.mean(hip_h[moving] < 0.8 * stand)) if moving.any() else float("nan")
    hip_p10 = float(np.percentile(hip_h[moving], 10)) / stand if moving.any() else float("nan")
    return {
        "clip": os.path.basename(path), "seconds": round(n * dt, 1), "fps": round(fps), "L_ref": round(float(L), 2),
        "stances": int(np.sum(~np.isnan(drifts))), "drift_p50_u": round(float(np.nanmedian(drifts)), 2),
        "drift_p95_u": round(float(np.nanpercentile(drifts, 95)), 2),
        "drift_over_4u_share": round(float(np.nanmean(drifts > 4.0)), 3),
        "steps": len(steps), "chained": chained, "same_foot": same, "same_foot_share": round(same / chained, 3) if chained else None,
        "longest_same_run": longest if chained else None,
        "settled_width_u": [round(x * k, 1) for x in widths],
        "speed_p50_u": round(float(np.percentile(speed, 50) * k), 1), "speed_p95_u": round(float(np.percentile(speed, 95) * k), 1),
        "speed_max_u": round(float(speed.max() * k), 1),
        "back_p99_u": round(float(np.percentile(back, 99) * k), 1), "back_max_u": round(float(back.max() * k), 1),
        "back_over_105_share": round(float(np.mean(back * k > 105)), 3),
        "lean_p50": round(float(np.median(lean)), 1), "lean_p95": round(float(np.percentile(lean, 95)), 1),
        "lean_running_p50": round(float(np.median(lean[running])), 1) if running.any() else None,
        "recoveries": rec, "knee_down_episodes": kneel,
        "low_moving_share": round(low_moving, 3), "hip_p10_L": round(hip_p10, 2),
        "step_len_p50_u": round(float(np.median([s[2] for s in steps]) * k), 1) if steps else None,
    }


if __name__ == "__main__":
    out = [analyse(p) for p in sys.argv[2:]]
    json.dump(out, open(sys.argv[1], "w", encoding="utf-8", newline="\n"), indent=1)
    for r in out:
        print(r["clip"], {x: r[x] for x in ("seconds", "stances", "drift_p50_u", "drift_p95_u", "drift_over_4u_share", "steps", "same_foot_share",
              "longest_same_run", "speed_p95_u", "back_max_u", "lean_p50", "knee_down_episodes")})
