"""Split apps/openmw/mwphysics/passiveragdollentry.inl into parts by area (item 11, 11-24).

Purely textual: the parts, in order, are the original file's lines; the original
file becomes the list of their #includes, at the same place (physicssystem.cpp
includes it inside namespace MWPhysics). Each part gets one comment line naming
its area; nothing else is added or changed.

Cut points are found by anchor lines (a member's signature, unique in the file)
so they survive edits elsewhere; a cut moves up over the comment block right
above its anchor, so a member keeps its comment.

    python tools/split-passiveragdollentry.py plan    # print the cuts, write nothing
    python tools/split-passiveragdollentry.py split   # write the parts and the include list
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DIR = os.path.join(ROOT, 'apps', 'openmw', 'mwphysics')
FILE = os.path.join(DIR, 'passiveragdollentry.inl')
SUB = 'passiveragdollentry'

# (part file, area, anchor: a line's text without its indentation; None = the file's start)
PARTS = [
    ('contacts.inl', 'the entry\'s bodies, contact settings and contact callbacks', None),
    ('balance.inl', 'balance measurement, intent, behaviours and play metrics',
        'static bool balanceMeasurementEnabled()'),
    ('rollanddodge.inl', 'the drop roll and the dodge', 'bool rollOwnsBody() const'),
    ('footfall.inl', 'the steps ahead of the catches, Footfall\'s inputs, legs lead and the swing spring',
        'std::optional<RagdollCore::StepSource> stepAheadOfCatches(const RagdollCore::FootfallInput& input)'),
    ('reactions.inl', 'event transfer, reactions, the stumble catch and the stagger plan',
        'bool hasPhysicalFollowThrough() const'),
    ('poweredpose.inl', 'the powered target pose and the powered root', 'bool capturePoweredTarget(std::uint64_t nextPhysicsStep)'),
    ('hits.inl', 'guard, wounds, blows, daze and hit give', 'static const char* guardZoneName(GuardZone zone)'),
    ('root.inl', 'STEP-01, heading, the soft root and updateKinematicRoot', 'static const Step01& step01Settings()'),
    ('armdrive.inl', 'leg feed-forward, the arms\' and weapon\'s drive, fists and hand drive',
        'void applyLegFeedForward(float duration)'),
    ('strikes.inl', 'the tip frame, clashes, grips, half-sword and jabs', 'TipFrame tipFrame() const'),
    ('armsupport.inl', 'the swing wheel, the support grip and the first-person weapon',
        'bool stepK2Wheel(float duration, const RagdollCore::WeaponSwingProfile& profile,'),
    ('falls.inl', 'arm joint trace, fall catch and grab, the HUD daze, mantle, kick and settling',
        'void traceArmJoints(const RagdollCore::RagdollProfile& profile)'),
]


def cuts(lines):
    text = [l.decode('utf-8').rstrip('\r\n') for l in lines]
    result = [0]
    for name, _, anchor in PARTS[1:]:
        hits = [i for i, t in enumerate(text) if t.strip() == anchor]
        if len(hits) != 1:
            sys.exit(f'{name}: anchor found {len(hits)} times: {anchor}')
        i = hits[0]
        while i > 0 and text[i - 1].strip().startswith('//'):
            i -= 1
        if i <= result[-1]:
            sys.exit(f'{name}: out of order')
        result.append(i)
    return result


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else 'plan'
    data = open(FILE, 'rb').read()
    lines = data.splitlines(keepends=True)
    eol = b'\r\n' if data.count(b'\r\n') > len(lines) // 2 else b'\n'
    at = cuts(lines) + [len(lines)]
    pieces = [lines[at[k]:at[k + 1]] for k in range(len(PARTS))]
    assert b''.join(b''.join(p) for p in pieces) == data
    for (name, area, _), start, piece in zip(PARTS, at, pieces):
        first = piece[0].decode('utf-8').strip()[:70] if piece else ''
        print(f'{name:18} from line {start + 1:6} {len(piece):6} lines  | {first}')
    if mode != 'split':
        print_line_pairs(lines, at)
        return
    os.makedirs(os.path.join(DIR, SUB), exist_ok=True)
    includes = []
    for (name, area, _), piece in zip(PARTS, pieces):
        head = f'// PassiveRagdollEntry, part {len(includes) + 1} of {len(PARTS)}: {area}.'.encode() + eol
        open(os.path.join(DIR, SUB, name), 'wb').write(head + b''.join(piece))
        includes.append(f'#include "{SUB}/{name}"'.encode() + eol)
    index = [
        b'// The powered/passive ragdoll entry of one actor, split by area into the',
        b'// parts below (in order; together they are one struct). Included once,',
        b'// inside namespace MWPhysics, by physicssystem.cpp; not a standalone header.',
        b'',
    ]
    open(FILE, 'wb').write(eol.join(index) + eol + b''.join(includes))
    # The parts, without their one comment line, are the original file.
    joined = b''.join(open(os.path.join(DIR, SUB, n), 'rb').read().split(eol, 1)[1] for n, _, _ in PARTS)
    assert joined == data, 'the parts are not the original file'
    print('split: the parts joined are byte-identical to the original')
    print_line_pairs(lines, at)


def print_line_pairs(lines, at):
    # __LINE__ moves with the split: its old and new values, for the .text comparison.
    pairs = []
    for k in range(len(PARTS)):
        for i in range(at[k], at[k + 1]):
            if b'__LINE__' in lines[i]:
                pairs.append(f'{i + 1}:{i - at[k] + 2}')
    print('__LINE__ old:new ' + ' '.join(pairs))


main()
