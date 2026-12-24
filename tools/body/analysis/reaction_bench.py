"""Reaction bench report (round four, 25 Nov): turns one bench run's game log
and screenshots into a gallery run.

Reads the RBENCH lines of scripts/data/integration_tests/test_reaction_bench
(one per cell, the measures of build/overnight/ROUND4.md "Definitions"), adds
the engine's own lines for the same blow (RAGDOLL_RXN2_BLOW tier and dv,
RAGDOLL_STAGGER_PLAN, the first RAGDOLL_STAGGER_STEP / _LANDED timed by the
bench's RBT frame ticks, stumble catch, fall), and cuts each cell's eight
screenshots into one small JPEG strip.

RBENCH-10 (Balance V3) adds per cell: the feet as set (feet_width), the first
blow's plan end and the re-hit's real gap after it (first_plan_end, rehit_gap),
the knockdown roll (kd_roll, kd_odds, kd_rolled_down), every plan end in the
window (plan_end_t, plan_end, plan_ends), steps_per_dv, and RAGDOLL_BAL3 at the
settle when the engine logs it (bal3_margin, bal3_pmargin, bal3_width,
bal3_crossed, bal3_want, bal3_margin_min, bal3_crossed_n, bal3_want_step).
`--plan-end` prints the first cell's plan end and stops (reaction_bench.ps1's probe).

Writes OUT/runs/RUN/cells.txt (one key=value line per cell), cells.js (the
same for the gallery page) and strips/*.jpg, and adds RUN to OUT/runs.js.

usage: python tools/body/analysis/reaction_bench.py WORKDIR RUN [--out DIR] [--note TEXT]
"""
import argparse
import gzip
import json
import os
import re
import sys
from pathlib import Path

from PIL import Image

KV = re.compile(r'(\w+)=(\S+)')
CROP = (145, 20, 495, 420)  # of a 640x480 shot: the victim, with room to travel
FRAME = (140, 160)


def log_lines(work):
    logs = sorted(Path(work).glob('*.log.gz')) + sorted(Path(work).glob('*/openmw.log'))
    if not logs:
        sys.exit(f'no game log under {work}')
    for log in logs:
        opener = gzip.open if log.suffix == '.gz' else open
        with opener(log, 'rt', encoding='utf-8', errors='replace') as f:
            yield from f


def fields(line, tag):
    return dict(KV.findall(line.split(tag, 1)[1]))


def refid(text):
    return (text or '').strip('"').lower()


def bal3_settle(eng, by_actor, victim, settle):
    """RBENCH-10: the engine's own balance estimate (RAGDOLL_BAL3, Balance V3
    stage >= 1) at the settle: the last line at or before the settle's end
    (settle + its 0.3 s hold), or the window's last line when it never settled.
    The victim's lines by its record id; if the id spelling does not match, the
    actor with the most lines (the attacker of a guard cell is unpowered)."""
    bal3 = by_actor.get(victim) or (max(by_actor.values(), key=len) if by_actor else [])
    if not bal3:
        return
    end = settle + 0.3 if settle is not None else float('inf')
    before = [b for b in bal3 if b[0] <= end + 1e-6] or bal3[:1]
    t, f = before[-1]
    margins = [num(b[1].get('margin')) for b in bal3]
    margins = [m for m in margins if m is not None]
    eng.update(bal3_n=str(len(bal3)), bal3_t='%.3f' % t, bal3_margin=f.get('margin', '?'),
               bal3_pmargin=f.get('pmargin', '?'), bal3_width=f.get('width', '?'), bal3_crossed=f.get('crossed', '?'),
               bal3_want=f.get('want', '?'), bal3_margin_min='%.1f' % min(margins) if margins else 'none',
               bal3_crossed_n=str(sum(1 for b in bal3 if b[1].get('crossed') in ('1', 'true'))),
               bal3_want_step=str(sum(1 for b in bal3 if b[1].get('want', 'none') not in ('none', '-', '0'))))


def num(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def parse(work):
    cells, shots = [], []
    cell = None
    now = 0.0
    strike = None  # the dummy's own last strike start before the blow (attacking victim)
    # RBENCH-10: lines printed before the measured blow (feet set, knockdown
    # odds, the first blow of a re-hit and its plan's end, timed by RBP ticks).
    pre, pre_now = {}, 0.0
    bal3 = {}
    for line in log_lines(work):
        if 'RBENCH_FEET_SET ' in line:
            f = fields(line, 'RBENCH_FEET_SET ')
            pre.update(feet_kind=f.get('kind', '?'), feet_width=f.get('width', '?'), feet_miss=f.get('miss', '?'))
            continue
        if 'RBENCH_KD ' in line:
            f = fields(line, 'RBENCH_KD ')
            pre.update(kd_agility=f.get('agility', '?'), kd_threshold_b=f.get('threshold', '?'),
                       kd_odds_b=f.get('odds', '?'), kd_damage_b=f.get('damage', '?'))
            continue
        if 'RBENCH_FIRST ' in line:
            pre_now = 0.0
            pre['first'] = True
            continue
        if 'RBP ' in line:
            parts = line.split('RBP ', 1)[1].split()
            if len(parts) >= 2:
                pre_now = float(parts[1])
            continue
        if 'RBENCH_REHIT ' in line:
            f = fields(line, 'RBENCH_REHIT ')
            pre.update(rehit_t=f.get('t', '?'), rehit_plan_end=f.get('plan_end', '?'), rehit_want=f.get('want_gap', '?'))
            if 'first_plan_end' in pre and num(f.get('t')) is not None:
                pre['rehit_gap'] = '%.3f' % (float(f['t']) - float(pre['first_plan_end']))
            continue
        if 'RBENCH_RETRY ' in line:
            # A knockdown attempt the dice did not fell: its shots are dropped.
            if cell:
                shots = [('__discard' if s[0] == cell['id'] else s[0], s[1], s[2]) for s in shots]
            cell, pre, bal3 = None, {}, {}
            continue
        if 'RBENCH_KD_DOWN ' in line and cell:
            cell['eng']['kd_down_t'] = fields(line, 'RBENCH_KD_DOWN ').get('t', '?')
            continue
        if not cell and pre.get('first') and 'RAGDOLL_STAGGER_PLAN_END ' in line and 'first_plan_end' not in pre:
            f = fields(line, 'RAGDOLL_STAGGER_PLAN_END ')
            pre.update(first_plan_end='%.3f' % pre_now, first_plan_end_reason=f.get('end', '?'),
                       first_plan_steps=f.get('steps', '?'))
            continue
        if 'RAGDOLL_STRIKE_START ' in line and 'actor="player"' not in line:
            if cell:
                cell['eng'].setdefault('strike_after', '%.3f' % now)
            else:
                strike = fields(line, 'RAGDOLL_STRIKE_START ').get('type', '?')
            continue
        if 'RBT ' in line:
            parts = line.split('RBT ', 1)[1].split()
            if len(parts) >= 3:
                now = float(parts[2])
            continue
        if 'RBENCH_BLOW ' in line:
            f = fields(line, 'RBENCH_BLOW ')
            cell = {'id': f"{f['state']}-{f['region']}-{f['dir']}-{f['strength']}", 'eng': {},
                    'actor': refid(f.get('actor'))}
            if strike:
                cell['eng']['strike_before'] = strike
            pre.pop('first', None)
            cell['eng'].update(pre)
            pre, bal3 = {}, {}
            strike = None
            now = 0.0
            continue
        if 'RBENCH_SHOT ' in line and cell:
            shots.append((cell['id'], int(fields(line, 'RBENCH_SHOT ')['n']), float(fields(line, 'RBENCH_SHOT ')['t'])))
            continue
        if 'RBENCH ' in line and cell and 'cell=' in line:
            f = fields(line, 'RBENCH ')
            bal3_settle(cell["eng"], bal3, cell["actor"], num(f.get("settle")))
            f.update(cell['eng'])
            f['id'] = cell['id']
            f.setdefault('steps_e', '0')
            # RBENCH-10: steps per unit of the body's dv (engine plan steps, else the bench's foot count).
            dv = num(f.get('dv'))
            steps = num(f.get('steps_e')) or num(f.get('steps_b')) or 0
            if dv and dv > 0:
                f['steps_per_dv'] = '%.4f' % (steps / dv)
            cells.append(f)
            cell = None
            strike = None
            bal3 = {}
            continue
        if not cell or 'RAGDOLL_' not in line or 'actor=player ' in line:
            continue
        eng = cell['eng']
        if 'RAGDOLL_BAL3 ' in line:
            f = fields(line, 'RAGDOLL_BAL3 ')
            bal3.setdefault(refid(f.get('actor')), []).append((now, f))
            continue
        if 'RAGDOLL_STAGGER_PLAN_END ' in line:
            f = fields(line, 'RAGDOLL_STAGGER_PLAN_END ')
            eng.setdefault('plan_end_t', '%.3f' % now)
            eng.setdefault('plan_end', f.get('end', '?'))
            eng['plan_ends'] = str(int(eng.get('plan_ends', '0')) + 1)
            continue
        if 'RAGDOLL_KNOCKDOWN ' in line:
            f = fields(line, 'RAGDOLL_KNOCKDOWN ')
            eng.update(kd_damage=f.get('damage', '?'), kd_threshold=f.get('threshold', '?'), kd_odds=f.get('odds', '?'),
                       kd_roll=f.get('roll', '?'), kd_rolled_down=f.get('down', '?'))
            if f.get('down') == '1':
                eng.setdefault('fall_t', '%.3f' % now)
            continue
        if 'RAGDOLL_RXN2_BLOW ' in line and 'tier' not in eng:
            f = fields(line, 'RAGDOLL_RXN2_BLOW ')
            eng.update(tier=f.get('tier', '?'), dv=f.get('dv', '?'), part_dv=f.get('part_dv', '?'),
                       balance=f.get('balance', '?'), local_sev=f.get('local', '?'))
        elif 'RAGDOLL_STAGGER_PLAN ' in line and 'plan_tier' not in eng:
            f = fields(line, 'RAGDOLL_STAGGER_PLAN ')
            eng.update(plan_tier=f.get('tier', '?'), plan_dv=f.get('dv', '?'), plan_steps=f.get('steps', '?'),
                       plan_t='%.3f' % now)
        elif 'RAGDOLL_STAGGER_STEP_LANDED ' in line:
            eng.setdefault('foot_down', '%.3f' % now)
        elif 'RAGDOLL_STAGGER_STEP ' in line:
            eng.setdefault('foot_off', '%.3f' % now)
            eng['steps_e'] = str(int(eng.get('steps_e', '0')) + 1)
        elif 'RAGDOLL_STUMBLE_CATCH ' in line:
            eng.setdefault('catch_t', '%.3f' % now)
        elif 'RAGDOLL_FALL_DECIDED ' in line:
            # (RAGDOLL_KNOCKDOWN is logged for every roll, down=0 too: handled above.)
            eng.setdefault('fall_t', '%.3f' % now)
    return cells, shots


def screenshots(work):
    files = list(Path(work).glob('*/userdata/screenshots/screenshot*.*'))
    number = lambda p: int(re.sub(r'\D', '', p.stem) or 0)
    return sorted(files, key=number)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('work')
    parser.add_argument('run', nargs='?', default='')
    parser.add_argument('--out', default='build/overnight/round4/gallery')
    parser.add_argument('--note', default='')
    parser.add_argument('--merge', action='store_true', help='add to an existing run instead of replacing it')
    parser.add_argument('--frame', default='', help='frame size WxH (default 140x160)')
    parser.add_argument('--plan-end', action='store_true',
                        help='RBENCH-10 probe: print the first cell RAGDOLL_STAGGER_PLAN_END time after its blow, and stop')
    args = parser.parse_args()
    if args.plan_end:
        cells, _ = parse(args.work)
        ends = [c['plan_end_t'] for c in cells if c.get('plan_end_t')]
        if not ends:
            sys.exit('no RAGDOLL_STAGGER_PLAN_END in the probe cell')
        print(ends[0])
        return
    if not args.run:
        parser.error('RUN is required')
    out = Path(args.out)
    run_dir = out / 'runs' / args.run
    strips = run_dir / 'strips'
    strips.mkdir(parents=True, exist_ok=True)
    frame = tuple(int(v) for v in args.frame.lower().split('x')) if args.frame else FRAME
    cells, shots = parse(args.work)
    files = screenshots(args.work)
    if len(files) != len(shots):
        print(f'warning: {len(shots)} shots logged, {len(files)} screenshot files; mapped in order', file=sys.stderr)
    by_cell = {}
    for (cid, n, t), path in zip(shots, files):
        by_cell.setdefault(cid, []).append((n, t, path))
    by_cell.pop('__discard', None)  # a knockdown attempt that did not fell (RBENCH_RETRY)
    for cid, frames in by_cell.items():
        strip = Image.new('RGB', (frame[0] * 8, frame[1]), (32, 32, 32))
        for n, t, path in frames:
            try:
                with Image.open(path) as im:
                    im = im.convert('RGB')
                    w, h = im.size
                    box = tuple(int(v * s) for v, s in zip(CROP, (w / 640, h / 480, w / 640, h / 480)))
                    strip.paste(im.crop(box).resize(frame, Image.LANCZOS), ((n - 1) * frame[0], 0))
            except OSError as error:
                print(f'warning: {path}: {error}', file=sys.stderr)
        strip.save(strips / f'{cid}.jpg', quality=70, optimize=True)
    for c in cells:
        c['strip'] = c['id'] in by_cell
        c['shot_t'] = ','.join('%.3f' % t for _, t, _ in by_cell.get(c['id'], []))
    # --merge: keep an earlier slice's cells in the same run (same id: the new one wins).
    old_js = run_dir / 'cells.js'
    if args.merge and old_js.exists():
        text = old_js.read_text(encoding='utf-8')
        old = json.loads(text.split(' = ', 1)[1].rstrip().rstrip(';'))['cells']
        new_ids = {c['id'] for c in cells}
        cells = [c for c in old if c['id'] not in new_ids] + cells
    order = ['id', 'state', 'region', 'dir', 'strength']
    with open(run_dir / 'cells.txt', 'w', encoding='utf-8', newline='\n') as f:
        for c in cells:
            keys = order + sorted(k for k in c if k not in order)
            f.write(' '.join(f'{k}={c[k]}' for k in keys) + '\n')
    with open(run_dir / 'cells.js', 'w', encoding='utf-8', newline='\n') as f:
        f.write('BENCH_RUNS[%s] = %s;\n' % (json.dumps(args.run), json.dumps({'note': args.note, 'cells': cells})))
    # The manifest: every run folder that has cells.js, newest last.
    runs = sorted((p.parent.name for p in (out / 'runs').glob('*/cells.js')),
                  key=lambda name: os.path.getmtime(out / 'runs' / name / 'cells.js'))
    with open(out / 'runs.js', 'w', encoding='utf-8', newline='\n') as f:
        f.write('var BENCH_RUNS = {};\nvar BENCH_RUN_NAMES = %s;\n' % json.dumps(runs))
    print(f'{len(cells)} cells, {len(by_cell)} strips -> {run_dir}')


if __name__ == '__main__':
    main()
