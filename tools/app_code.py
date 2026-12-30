"""Shrink an app program before pasting it into app.ohstem.vn: drop comments, docstrings and blank lines.

The app sends the program text to the robot over BLE at about 1 KB/s (22/12/2026: a 20 KB lf_map.py waited
~25 s after Run before the robot moved, a 1 KB test ~3 s). Comments in Vietnamese take 2-3 bytes per letter.

  python3 tools/app_code.py examples/line_follow/lf_map.py > /dev/shm/lf_map_app.py
  python3 tools/app_code.py examples/line_follow/lf_map.py --set EYE=16.1 > /dev/shm/lf_map_app.py
"""
import argparse
import io
import re
import sys
import tokenize


def strip(src):
    out = []
    prev = tokenize.INDENT
    last_line = -1
    last_col = 0
    toks = tokenize.generate_tokens(io.StringIO(src).readline)
    for tok in toks:
        kind, text, (sl, sc), (el, ec), _ = tok
        if kind == tokenize.COMMENT:
            continue
        if kind == tokenize.STRING and prev in (tokenize.INDENT, tokenize.NEWLINE, tokenize.DEDENT):
            prev = kind
            continue   # docstring or bare string statement
        if sl > last_line:
            last_col = 0
        if sc > last_col:
            out.append(' ' * (sc - last_col) if last_col else ' ' * sc)
        out.append(text)
        prev = kind
        last_line = el
        last_col = ec
    text = ''.join(out)
    lines = [l.rstrip() for l in text.splitlines() if l.strip()]
    # one space per indent level (only lines that start a statement; continuation lines keep their spaces)
    res = []
    stack = [0]
    depth = 0
    for l in lines:
        w = len(l) - len(l.lstrip(' '))
        if depth == 0:
            while w < stack[-1]:
                stack.pop()
            if w > stack[-1]:
                stack.append(w)
            l = ' ' * (len(stack) - 1) + l.lstrip(' ')
        res.append(l)
        depth += sum(l.count(c) for c in '([{') - sum(l.count(c) for c in ')]}')
    return '\n'.join(res) + '\n'


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('program')
    ap.add_argument('--set', action='append', default=[], help='NAME=value: change a constant first')
    a = ap.parse_args()
    src = open(a.program, encoding='utf-8').read()
    for kv in a.set:
        k, v = kv.split('=', 1)
        src, n = re.subn(r'^(%s)\s*=\s*[^#\n]*' % re.escape(k), r'\g<1> = %s ' % v, src, count=1, flags=re.M)
        if not n:
            sys.exit('no constant %s' % k)
    small = strip(src)
    compile(small, a.program, 'exec')
    sys.stdout.write(small)
    print('%s: %d -> %d bytes' % (a.program, len(src.encode()), len(small.encode())), file=sys.stderr)


if __name__ == '__main__':
    main()
