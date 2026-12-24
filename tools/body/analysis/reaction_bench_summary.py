"""Reaction bench summary: the four faults the user saw, flagged per cell, from
one gallery run's cells.txt (tools/body/analysis/reaction_bench.py).

  plank  the body tips as one piece: at 0.1 or 0.3 s the legs (feet-to-pelvis,
         from the hip shift over a 65 u leg) lean the same way as the trunk by
         at least 60% of the trunk's bend, with a bend of 6 deg or more
  late   first step down after 0.5 s, or off after 0.25 s (engine lines; the
         bench's foot test where there was no plan)
  arms   both upper arms raised 40 deg or more
  wobble the sword tip against the chest reverses 40+ times or travels 250+ u
         after 0.3 s (a standing tap: about 20 reversals, 90 u of sway)
  RBENCH-10 (Balance V3), on every cell that has the measures:
  narrow  the stance width across the facing at the settle under 18 u
  crossed the feet crossed (the left foot right of the right) at any time
  outside the capture point's margin at the settle below 0 (the engine's
          RAGDOLL_BAL3 margin when logged, else the bench's own estimate)

usage: python tools/body/analysis/reaction_bench_summary.py RUN_DIR [--cells] [--balance]
  --balance  one line per cell: stance width at settle / minimum, crossed and
             for how long, steps, dv, steps per dv, margin at settle, fell, flags
"""
import collections
import math
import re
import sys
from pathlib import Path

KV = re.compile(r'(\w+)=(\S+)')


def num(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def flags(c):
    out = []
    bends = [num(x) for x in c.get('bend_s', '').split(',')]
    hips = [num(x) for x in c.get('hip_s', '').split(',')]
    for b, h in list(zip(bends, hips))[:2]:
        if b is None or h is None or abs(b) < 6:
            continue
        leg = math.degrees(math.atan2(h, 65))
        if leg * b > 0 and abs(leg) >= 0.6 * abs(b):
            out.append('plank')
            break
    off = num(c.get('foot_off', c.get('foot_off_b')))
    down = num(c.get('foot_down', c.get('foot_down_b')))
    if (down is not None and down > 0.5) or (off is not None and off > 0.25):
        out.append('late')
    if (num(c.get('arm_l')) or 0) >= 40 and (num(c.get('arm_r')) or 0) >= 40:
        out.append('arms')
    if (num(c.get('tip_rev')) or 0) >= 40 or (num(c.get('tip_path')) or 0) >= 250:
        out.append('wobble')
    width = num(c.get('width_settle'))
    if width is not None and width < 18:
        out.append('narrow')
    if c.get('crossed') == 'true' or c.get('bal3_crossed') in ('1', 'true'):
        out.append('crossed')
    margin, _ = settle_margin(c)
    if margin is not None and margin < 0:
        out.append('outside')
    return out


def settle_margin(c):
    """The capture point's margin at the settle: RAGDOLL_BAL3's, else the bench's."""
    m = num(c.get('bal3_margin'))
    if m is not None:
        return m, 'bal3'
    return num(c.get('margin_settle')), 'bench'


def balance_line(c):
    margin, src = settle_margin(c)
    steps = c.get('steps_e', '0') if (num(c.get('steps_e')) or 0) > 0 else c.get('steps_b', '0')
    extra = ''
    if c.get('rehit_gap') or c.get('rehit_t'):
        extra += f" rehit_gap={c.get('rehit_gap', 'none')} first_end={c.get('first_plan_end', 'none')}"
    if c.get('kd_roll') or c.get('kd_damage_b'):
        extra += (f" kd_down={c.get('kd_rolled_down', '-')} roll={c.get('kd_roll', '-')}"
                  f" odds={c.get('kd_odds', c.get('kd_odds_b', '-'))} dmg={c.get('kd_damage', c.get('kd_damage_b', '-'))}"
                  f"/{c.get('kd_threshold', c.get('kd_threshold_b', '-'))}")
    if c.get('feet_width'):
        extra += f" set={c.get('feet_width')}"
    return (f"{c['id']:34} width={c.get('width_settle', '-')}/{c.get('width_min', '-')} "
            f"crossed={c.get('crossed', '-')}({c.get('crossed_t', '-')}s) steps={steps} dv={c.get('dv', '-')} "
            f"steps/dv={c.get('steps_per_dv', '-')} margin={'%.1f' % margin if margin is not None else '-'}({src}) "
            f"settle={c.get('settle', '-')} fell={c.get('fell', '-')} tier={c.get('tier', '-')}{extra} "
            f"[{' '.join(flags(c))}]")


def main():
    run = Path(sys.argv[1])
    cells = [dict(KV.findall(line)) for line in open(run / 'cells.txt', encoding='utf-8')]
    table = collections.defaultdict(collections.Counter)
    for c in cells:
        key = (c['state'], c['strength'])
        table[key]['cells'] += 1
        table[key]['fell'] += c.get('fell') == 'true'
        table[key]['stepped'] += (num(c.get('steps_e')) or 0) > 0
        table[key]['tier:' + c.get('tier', '?')] += 1
        for f in flags(c):
            table[key][f] += 1
        if '--cells' in sys.argv:
            print(c['id'], ' '.join(flags(c)))
        if '--balance' in sys.argv:
            print(balance_line(c))
    print('state     strength  cells tiers                          stepped fell plank late arms wobble narrow crossed outside')
    for (state, strength), t in sorted(table.items()):
        tiers = ' '.join(f"{k[5:]}:{v}" for k, v in sorted(t.items()) if k.startswith('tier:'))
        print(f"{state:9} {strength:9} {t['cells']:5} {tiers:30} {t['stepped']:7} {t['fell']:4} {t['plank']:5} "
              f"{t['late']:4} {t['arms']:4} {t['wobble']:6} {t['narrow']:6} {t['crossed']:7} {t['outside']:7}")


if __name__ == '__main__':
    main()
