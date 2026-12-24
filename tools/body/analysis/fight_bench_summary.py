"""Fight bench report (Balance V3 overnight, 26 Nov): FIGHT-01's game log
(scripts/data/integration_tests/test_arena_fight) turned into the measures of
the guard - the AI fighter the Balance V3 stages change - per run.

  python fight_bench_summary.py --work WORK --out RUN_DIR [--stage N] [--note TEXT]
      reads WORK's game log and screenshots, writes RUN_DIR/summary.txt,
      summary.json, ft.tsv, strip.jpg and fight.log.gz (fight_bench.ps1 does this)
  python fight_bench_summary.py RUN [RUN ...]
      prints the runs side by side (names under build/overnight/balance-v3/fight,
      or paths) with each measure's range across them: list the repeats of one
      stage to see what is noise.

Measures (the guard only; the player is the scripted opponent):
  gap_*        the guard's whole-body centre of mass, flat, from its actor
               position (the capsule), u: mean, p95, max, share of samples
               over 10 u (the stage-4 harm line); gap_moving_* over the
               approach, circle and back-off phases only.
  capsule_jumps  RAGDOLL_CAPSULE_JUMP lines.
  dist_*       guard pelvis to player pelvis, flat, u; reach_share: share of
               the exchange, circle and hold time within 125 u (the player's
               swing reach); close_s: per round, seconds from the start of the
               hold (the player stands still after backing off) until the
               guard is within 160 u (5 = never; the stage-2 guard settles in
               its RAGDOLL_DUEL "measure" at about 140-145 u and waits there),
               averaged over the rounds; hold_end_dist: the mean distance in
               the hold's last second (where the guard settled).
  guard_swings / guard_landed   RAGDOLL_STRIKE_START by the guard / its
               RAGDOLL_DAMAGE lines on the player with final > 0 (one swing can
               log more than one damaging contact).
  player_attacks / player_landed  the scripted swings / those that did damage.
  falls        RAGDOLL_FALL_DECIDED of the guard; knockdowns: RAGDOLL_KNOCKDOWN
               down=1; down_share: share of samples in a fall or get-up mode.
  legs_lead_flips  RAGDOLL_LEGS_LEAD lines of the guard (each is a change).
  width_*      the guard's right foot from its left across its facing (u):
               mean, p10, min; crossed_share: share below 0. bal3_*: the same
               from RAGDOLL_BAL3 (stage >= 1; rate-capped engine lines).
"""
import argparse
import gzip
import json
import re
import shutil
import statistics
import sys
from pathlib import Path

KV = re.compile(r'(\w+)=(\S+)')
ROOT = Path(__file__).resolve().parents[3] / 'build' / 'overnight' / 'balance-v3' / 'fight'
REACH = 125.0
CLOSE = 160.0
HOLD = 5.0
DOWN = {'falling', 'fallen', 'gettingUp', 'getting_up', 'gettingup'}
MOVING = {'approach', 'circle', 'backoff'}


def fields(line, tag):
    return dict(KV.findall(line.split(tag, 1)[1]))


def refid(text):
    return (text or '').strip('"').lower()


def num(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def logs_of(work):
    logs = sorted(Path(work).glob('*.log.gz')) + sorted(Path(work).glob('*/openmw.log'))
    if not logs:
        sys.exit(f'no game log under {work}')
    return logs


def log_lines(paths):
    for log in paths:
        opener = gzip.open if log.suffix == '.gz' else open
        with opener(log, 'rt', encoding='utf-8', errors='replace') as f:
            yield from f


def pct(values, q):
    if not values:
        return None
    s = sorted(values)
    return s[min(len(s) - 1, max(0, int(round(q * (len(s) - 1)))))]


def mean(values):
    return statistics.fmean(values) if values else None


def parse(paths):
    guard = None
    ft = []          # (t, phase, round, dist, gap, width, mode)
    phases = []      # (t, round, phase)
    now, phase = 0.0, 'setup'
    m = dict(capsule_jumps=0, guard_swings=0, guard_landed=0, player_attacks=0, player_landed=0,
             falls=0, knockdowns=0, legs_lead_flips=0, guard_stagger_steps=0, ended=0)
    bal3 = []
    events = []
    for line in log_lines(paths):
        if 'FIGHT_BEGIN ' in line:
            guard = refid(fields(line, 'FIGHT_BEGIN ').get('guard'))
            continue
        if guard is None:
            continue
        if 'FT t=' in line:
            f = fields(line, 'FT ')
            now, phase = float(f['t']), f.get('phase', '?')
            ft.append((now, phase, int(f.get('round', 0)), num(f.get('dist')), num(f.get('gap')),
                       num(f.get('width')), f.get('mode', '?')))
            continue
        if 'FIGHT_PHASE ' in line:
            f = fields(line, 'FIGHT_PHASE ')
            phases.append((float(f['t']), int(f['round']), f['phase']))
            continue
        if 'FIGHT_ATTACK ' in line:
            m['player_attacks'] += 1
            continue
        if 'FIGHT_END ' in line:
            m['ended'] = 1
            continue
        if 'RAGDOLL_' not in line:
            continue
        tag = re.search(r'(RAGDOLL_[A-Z0-9_]+) ', line)
        if not tag:
            continue
        tag = tag.group(1)
        f = fields(line, tag + ' ')
        actor = refid(f.get('actor'))
        if tag == 'RAGDOLL_DAMAGE':
            if (num(f.get('final')) or 0) > 0:
                if refid(f.get('attacker')) == guard:
                    m['guard_landed'] += 1
                elif refid(f.get('victim')) == guard:
                    m['player_landed'] += 1
            continue
        if actor != guard:
            continue
        if tag == 'RAGDOLL_CAPSULE_JUMP':
            m['capsule_jumps'] += 1
            events.append((now, phase, 'capsule_jump gap=' + f.get('gap', '?')))
        elif tag == 'RAGDOLL_STRIKE_START':
            m['guard_swings'] += 1
        elif tag == 'RAGDOLL_FALL_DECIDED':
            m['falls'] += 1
            events.append((now, phase, 'fall cause=' + f.get('cause', '?')))
        elif tag == 'RAGDOLL_KNOCKDOWN' and f.get('down') == '1':
            m['knockdowns'] += 1
            events.append((now, phase, 'knockdown'))
        elif tag == 'RAGDOLL_LEGS_LEAD':
            m['legs_lead_flips'] += 1
        elif tag == 'RAGDOLL_STAGGER_STEP':
            m['guard_stagger_steps'] += 1
        elif tag == 'RAGDOLL_BAL3':
            bal3.append((num(f.get('width')), f.get('crossed'), num(f.get('margin'))))
    if guard is None:
        sys.exit('no FIGHT_BEGIN in the log (the fight did not start)')

    gaps = [r[4] for r in ft if r[4] is not None]
    moving = [r[4] for r in ft if r[4] is not None and r[1] in MOVING]
    widths = [r[5] for r in ft if r[5] is not None and r[6] not in DOWN]
    m.update(samples=len(ft), seconds=ft[-1][0] if ft else 0,
             gap_mean=mean(gaps), gap_p95=pct(gaps, 0.95), gap_max=max(gaps) if gaps else None,
             gap_over10_share=sum(g > 10 for g in gaps) / len(gaps) if gaps else None,
             gap_moving_mean=mean(moving), gap_moving_p95=pct(moving, 0.95),
             width_mean=mean(widths), width_p10=pct(widths, 0.10), width_min=min(widths) if widths else None,
             crossed_share=sum(w < 0 for w in widths) / len(widths) if widths else None,
             down_share=sum(r[6] in DOWN for r in ft) / len(ft) if ft else None)
    exch = [r[3] for r in ft if r[1] == 'exchange' and r[3] is not None]
    hold = [r[3] for r in ft if r[1] == 'hold' and r[3] is not None]
    fight = [r[3] for r in ft if r[1] in ('exchange', 'circle', 'hold') and r[3] is not None]
    m.update(dist_exchange_mean=mean(exch), dist_hold_mean=mean(hold),
             reach_share=sum(d <= REACH for d in fight) / len(fight) if fight else None)
    closes = []
    for t0, rnd, name in phases:
        if name != 'hold':
            continue
        hit = next((r[0] - t0 for r in ft if r[2] == rnd and r[1] == 'hold' and r[3] is not None
                    and r[3] <= CLOSE), None)
        closes.append(hit if hit is not None else HOLD)
    m['close_s'] = mean(closes)
    ends = [r[3] for r in ft if r[1] == 'hold' and r[3] is not None
            and any(p[2] == 'hold' and p[1] == r[2] and r[0] >= p[0] + HOLD - 1.0 for p in phases)]
    m['hold_end_dist'] = mean(ends)
    m['close_s_rounds'] = ','.join('%.2f' % c for c in closes)
    bw = [b[0] for b in bal3 if b[0] is not None]
    bm = [b[2] for b in bal3 if b[2] is not None]
    m.update(bal3_lines=len(bal3), bal3_width_mean=mean(bw), bal3_width_p10=pct(bw, 0.10),
             bal3_crossed_share=sum(b[1] in ('1', 'true') for b in bal3) / len(bal3) if bal3 else None,
             bal3_margin_min=min(bm) if bm else None)
    m['guard'] = guard
    return m, ft, events


def strip(work, ft, out):
    try:
        from PIL import Image, ImageDraw
    except ImportError:
        return False
    shots = sorted(Path(work).glob('*/userdata/screenshots/screenshot*.*'),
                   key=lambda p: int(re.sub(r'\D', '', p.stem) or 0))
    if not shots:
        return False
    w, h, cols = 240, 180, 8
    rows = (len(shots) + cols - 1) // cols
    sheet = Image.new('RGB', (cols * w, rows * h), (20, 20, 20))
    draw = ImageDraw.Draw(sheet)
    for i, path in enumerate(shots):
        with Image.open(path) as im:
            sheet.paste(im.convert('RGB').resize((w, h)), ((i % cols) * w, (i // cols) * h))
        # The i-th shot is at t = i + 1 s (FIGHT_SHOT); label it with that sample's phase.
        row = next((r for r in ft if r[0] >= i + 1 - 1e-3), ft[-1] if ft else None)
        label = '%ds %s' % (i + 1, row[1] if row else '')
        draw.text(((i % cols) * w + 4, (i // cols) * h + 3), label, fill=(255, 255, 0))
    sheet.save(out, quality=85)
    return True


ORDER = ['seconds', 'gap_mean', 'gap_p95', 'gap_max', 'gap_over10_share', 'gap_moving_mean', 'gap_moving_p95',
         'capsule_jumps', 'dist_exchange_mean', 'dist_hold_mean', 'reach_share', 'close_s', 'close_s_rounds', 'hold_end_dist',
         'guard_swings', 'guard_landed', 'player_attacks', 'player_landed', 'falls', 'knockdowns', 'down_share',
         'guard_stagger_steps', 'legs_lead_flips', 'width_mean', 'width_p10', 'width_min', 'crossed_share',
         'bal3_lines', 'bal3_width_mean', 'bal3_width_p10', 'bal3_crossed_share', 'bal3_margin_min', 'ended']


def fmt(v):
    if v is None:
        return '-'
    if isinstance(v, float):
        return '%.2f' % v
    return str(v)


def write_run(args):
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    paths = logs_of(args.work)
    m, ft, events = parse(paths)
    m['stage'] = args.stage
    m['note'] = args.note
    with open(out / 'ft.tsv', 'w', encoding='utf-8', newline='\n') as f:
        f.write('t\tphase\tround\tdist\tgap\twidth\tmode\n')
        for r in ft:
            f.write('\t'.join(fmt(x) for x in r) + '\n')
    gz = [p for p in paths if p.suffix == '.gz']
    # (--work RUN_DIR re-reads a saved run: its log is already there.)
    if gz and gz[0].resolve() != (out / 'fight.log.gz').resolve():
        shutil.copyfile(gz[0], out / 'fight.log.gz')
    has_strip = strip(args.work, ft, out / 'strip.jpg') or (out / 'strip.jpg').exists()
    (out / 'summary.json').write_text(json.dumps(m, indent=1), encoding='utf-8', newline='\n')
    lines = [f'fight bench run {out.name}  stage={args.stage}  guard={m["guard"]}  {args.note}'.rstrip()]
    lines += ['%-22s %s' % (k, fmt(m.get(k))) for k in ORDER]
    lines.append('events (t phase what):')
    lines += ['  %6.2f %-9s %s' % e for e in events] or ['  none']
    if has_strip:
        lines.append('strip.jpg: one frame a second, fixed camera')
    text = '\n'.join(lines) + '\n'
    (out / 'summary.txt').write_text(text, encoding='utf-8', newline='\n')
    print(text)
    if not m['ended']:
        sys.exit('the fight did not reach FIGHT_END')


def compare(runs):
    data = []
    for run in runs:
        p = Path(run)
        if not p.exists():
            p = ROOT / run
        data.append((p.name, json.loads((p / 'summary.json').read_text(encoding='utf-8'))))
    width = max(10, max(len(n) for n, _ in data) + 1)
    print('%-22s' % 'measure' + ''.join('%*s' % (width, n) for n, _ in data) + '%*s' % (width, 'range'))
    print('%-22s' % 'stage' + ''.join('%*s' % (width, d.get('stage', '?')) for _, d in data))
    for k in ORDER:
        vals = [d.get(k) for _, d in data]
        nums = [v for v in vals if isinstance(v, (int, float))]
        rng = fmt(float(max(nums) - min(nums))) if len(nums) == len(vals) and nums else ''
        print('%-22s' % k + ''.join('%*s' % (width, fmt(v)) for v in vals) + '%*s' % (width, rng))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('runs', nargs='*')
    parser.add_argument('--work')
    parser.add_argument('--out')
    parser.add_argument('--stage', default='?')
    parser.add_argument('--note', default='')
    args = parser.parse_args()
    if args.work:
        if not args.out:
            sys.exit('--work needs --out')
        write_run(args)
    elif args.runs:
        compare(args.runs)
    else:
        parser.print_help()


if __name__ == '__main__':
    main()
