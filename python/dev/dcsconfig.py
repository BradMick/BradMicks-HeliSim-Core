"""Ports a pack's bmkhs_config into a DCS aircraft's HeliSim/bmkhs_config.

docs/DLL_PORT_PLAN.md 3.16: the DCS config is the pack's whole, with the panels and the simple
rotors' pivots moved into the DCS model's frame. Every panel corner (fuselage and wings) takes
--panels, every simple rotor pivot[] takes --pivots. Nothing else changes. Written with CRLF,
as Core checks out.

Run it:  python python/dev/dcsconfig.py --pack <pack>\\addons\\helisim\\config\\bmkhs_config
                --out dcs\\AH-6J\\HeliSim\\bmkhs_config --name AH-6J
                --panels 0.000 -0.740 -1.810 --pivots 0.003 -0.814 0.555
"""
import argparse
import os
import re

TRIPLE = re.compile(r'\{\s*(-?\d+(?:\.\d+)?)\s*,\s*(-?\d+(?:\.\d+)?)\s*,\s*(-?\d+(?:\.\d+)?)\s*\}')
PANELS = re.compile(r'panels\[\]\s*=\s*\{.*?\};', re.S)
PIVOT = re.compile(r'(pivot\[\]\s*=\s*)\{([^}]*)\}')


def shifted(vals, d):
    out = []
    for v, dv in zip(vals, d):
        r = round(float(v) + dv, 3)
        out.append(0.0 if r == 0 else r)
    return out


def move_panels(text, d):
    count = 0

    def corner(m):
        nonlocal count
        count += 1
        return '{' + ','.join('%6.3f' % v for v in shifted(m.groups(), d)) + '}'

    text = PANELS.sub(lambda b: TRIPLE.sub(corner, b.group(0)), text)
    return text, count


def move_pivots(text, d):
    count = 0

    def pivot(m):
        nonlocal count
        count += 1
        vals = [v.strip() for v in m.group(2).split(',')]
        return m.group(1) + '{' + ', '.join('%.3f' % v for v in shifted(vals, d)) + '}'

    return PIVOT.sub(pivot, text), count


def note(what, name, d):
    return "//%s moved into the DCS %s model's frame: + {%.3f, %.3f, %.3f} m (docs/DLL_PORT_PLAN.md 3.16)" % (
        what, name, d[0], d[1], d[2])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pack', required=True, help="the pack's bmkhs_config folder")
    ap.add_argument('--out', required=True, help="the DCS aircraft's HeliSim/bmkhs_config folder")
    ap.add_argument('--name', required=True, help='the DCS aircraft, for the notes')
    ap.add_argument('--panels', nargs=3, type=float, required=True, help='m, right forward up')
    ap.add_argument('--pivots', nargs=3, type=float, required=True, help='m, right forward up')
    a = ap.parse_args()

    for fn in sorted(os.listdir(a.pack)):
        if not fn.endswith('.hpp'):
            continue
        with open(os.path.join(a.pack, fn), encoding='utf-8') as f:
            text = f.read().replace('\r\n', '\n')
        said = []
        text, n = move_panels(text, a.panels)
        if n:
            lines = text.split('\n')
            at = next(i for i, l in enumerate(lines) if l.startswith('//Placement:')) + 1
            lines.insert(at, note('Panels', a.name, a.panels))
            text = '\n'.join(lines)
            said.append('%d panel corners' % n)
        text, n = move_pivots(text, a.pivots)
        if n:
            text = text.replace('    class SimpleRotors {',
                                '    ' + note('Pivots', a.name, a.pivots) + '\n    class SimpleRotors {', 1)
            said.append('%d pivots' % n)
        with open(os.path.join(a.out, fn), 'w', encoding='utf-8', newline='') as f:
            f.write(text.replace('\n', '\r\n'))
        print('%-28s %s' % (fn, ', '.join(said) if said else 'copied'))


if __name__ == '__main__':
    main()
