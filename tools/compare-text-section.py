"""Compare the .text section of two PE files (item 11's proof, 11-24).

    python tools/compare-text-section.py save build/Release/openmw.exe before.bin
    python tools/compare-text-section.py diff before.bin build/Release/openmw.exe [old:new ...]

`diff` reports whether the code is byte-identical; if not, each differing run of
bytes. Optional old:new pairs (e.g. __LINE__ values that moved with a textual
split) are allowed: a difference that is exactly a 32-bit little-endian `old`
replaced by `new` counts as expected.
"""
import struct
import sys


def text_section(path):
    data = open(path, 'rb').read()
    pe = struct.unpack_from('<I', data, 0x3C)[0]
    assert data[pe:pe + 4] == b'PE\0\0'
    sections = struct.unpack_from('<H', data, pe + 6)[0]
    optional = struct.unpack_from('<H', data, pe + 20)[0]
    table = pe + 24 + optional
    for k in range(sections):
        entry = table + 40 * k
        name = data[entry:entry + 8].rstrip(b'\0')
        if name == b'.text':
            virtual_size, _, raw_size, raw = struct.unpack_from('<IIII', data, entry + 8)
            return data[raw:raw + min(virtual_size, raw_size)]
    sys.exit('no .text section')


def main():
    if sys.argv[1] == 'save':
        open(sys.argv[3], 'wb').write(text_section(sys.argv[2]))
        return
    before = open(sys.argv[2], 'rb').read()
    after = text_section(sys.argv[3])
    pairs = {}
    for pair in sys.argv[4:]:
        old, new = (int(v) for v in pair.split(':'))
        pairs[struct.pack('<I', old)] = struct.pack('<I', new)
    print(f'.text before {len(before)} bytes, after {len(after)} bytes')
    if len(before) != len(after):
        sys.exit('NOT IDENTICAL: the code size differs')
    runs, i = [], 0
    while i < len(before):
        if before[i] != after[i]:
            j = i
            while j < len(before) and before[j] != after[j]:
                j += 1
            runs.append((i, j))
            i = j
        else:
            i += 1
    unexpected = 0
    for start, end in runs:
        ok = False
        for old, new in pairs.items():
            for s in range(max(0, end - 4), start + 1):
                if before[s:s + 4] == old and after[s:s + 4] == new and s <= start and end <= s + 4:
                    ok = True
        if not ok:
            unexpected += 1
        if len(runs) <= 40 or not ok:
            print(f'  0x{start:08x}-0x{end:08x} {before[start:end].hex()} -> {after[start:end].hex()}'
                  f' {"expected" if ok else "UNEXPECTED"}')
    print(f'{len(runs)} differing runs, {unexpected} unexpected')
    print('IDENTICAL' if not runs else 'IDENTICAL BUT FOR THE GIVEN CONSTANTS' if not unexpected else 'NOT IDENTICAL')


main()
