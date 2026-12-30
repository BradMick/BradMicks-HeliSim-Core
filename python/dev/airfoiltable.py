"""A rotor's airfoil table by angle of attack and Mach, made from a low speed one.

The baseline is a section in the pack's helisim_airfoils.hpp, its table[] {AoA, CL, CD} rows. The result is a section of its own, the
baseline left as it is for the wings and surfaces that use it:

    mach[]  = {0.3, 0.5, 0.6, 0.7, 0.8};
    table[] = {AoA, a CL for each Mach, a CD for each Mach}

It has the baseline's own angles, -180 to 180. The rows from 45 deg out are the baseline's at every Mach. Between them three corrections
are put on it, each 1 as given, 0 for none, anything between or past as needed. At Mach 0.3 and under there are none:

    --lift    the lift's rise with Mach before the stall, 1 / sqrt (1 - Mach^2) (Prandtl and Glauert)
    --stall   how much of its maximum lift it loses with Mach
    --drag    the drag's rise with Mach, which starts at a lower Mach the harder it is loaded

The last two are shaped on the SC1095's lift and drag maps (NASA CR-166309, tables 1.5.2 and 1.5.3).

Run it:  set BMKHS_CONFIG=<pack>\\config\\bmkhs_config
         python python/dev/airfoiltable.py --section "NACA 4418"
         python python/dev/airfoiltable.py --section "NACA 4418" --drag 0.8 --log <file>

Without --log it prints the table and writes nothing. With it, the section is written into the pack and logged: a new class the first
time, the same one after. The name is the baseline's with Mach after it, or --name.

It says how far the table, read between its Mach columns, is from the corrections worked at every Mach. Where that is large, the drag
turns up between two columns: move one there with --mach.
"""
import argparse
import math
import os
import re
import sys

sys.path.insert(0, os.path.dirname(__file__))
import hpp as H  # noqa: E402

FILE = 'helisim_airfoils.hpp'
MACH = [0.3, 0.5, 0.6, 0.7, 0.8]
MACH_LOW = 0.3  # no corrections up to here
MACH_TOP = 0.95  # the lift's rise has no end at 1
OUTER = 45.0  # deg, the baseline's rows from here out are kept
#The share of its maximum lift a section keeps, by Mach
MAX_LIFT = [[0.3, 1.0], [0.4, 0.94], [0.5, 0.86], [0.6, 0.80], [0.7, 0.74], [0.8, 0.69]]
#The drag's rise, 1.74 (Mach - start)^2: the Mach it starts at with no lift, how much sooner each deg from there, the most it adds a deg
DRAG_RISE, DRAG_START, DRAG_START_PER_DEG, DRAG_MOST_PER_DEG = 1.74, 0.736, 0.0385, 0.02
CHECK_MACH, CHECK_ANGLE = 0.01, 15.0  # the check's step, and how far from no lift it looks


def between(rows, x):
    """rows' second value at x, held at the ends."""
    if x <= rows[0][0]:
        return rows[0][1]
    for lo, hi in zip(rows, rows[1:]):
        if x < hi[0]:
            return lo[1] + (hi[1] - lo[1]) * (x - lo[0]) / (hi[0] - lo[0])
    return rows[-1][1]


class Section:
    """A low speed table and the three corrections on it."""

    def __init__(self, rows, lift, stall, drag):
        self.rows, self.lift, self.stall, self.drag = rows, lift, stall, drag
        inner = [r for r in rows if abs(r[0]) < OUTER]
        self.most, self.least = max(r[1] for r in inner), min(r[1] for r in inner)
        self.zero = next((a[0] - a[1] * (b[0] - a[0]) / (b[1] - a[1]) for a, b in zip(inner, inner[1:]) if a[1] <= 0.0 < b[1]), None)
        if self.zero is None:
            raise SystemExit('The section makes no lift at no angle within %.0f deg: is it a baseline?' % OUTER)

    def at(self, row, mach):
        """(CL, CD) of a baseline row at a Mach."""
        aoa, cl, cd = row[:3]
        if abs(aoa) >= OUTER or mach <= MACH_LOW:
            return cl, cd
        rise = math.sqrt((1.0 - MACH_LOW ** 2) / (1.0 - min(mach, MACH_TOP) ** 2))
        kept = 1.0 - self.stall * (1.0 - between(MAX_LIFT, mach))
        loaded = abs(aoa - self.zero)
        start = max(DRAG_START - DRAG_START_PER_DEG * loaded, MACH_LOW)
        more = min(DRAG_RISE * max(mach - start, 0.0) ** 2, DRAG_MOST_PER_DEG * max(loaded, 1.0))
        return max(self.least * kept, min(self.most * kept, cl * (1.0 + self.lift * (rise - 1.0)))), cd + self.drag * more

    def table(self, machs):
        out = []
        for r in self.rows:
            cells = [self.at(r, m) for m in machs]
            out.append([r[0]] + [c[0] for c in cells] + [c[1] for c in cells])
        return out


def misses(section, machs, table):
    """For CL and CD, (how far off read between the columns, AoA, Mach) where it is worst, up to the last column."""
    worst = [(0.0, 0.0, 0.0), (0.0, 0.0, 0.0)]
    for r, t in zip(section.rows, table):
        if abs(r[0] - section.zero) > CHECK_ANGLE:
            continue
        for i in range(int(round((machs[-1] - machs[0]) / CHECK_MACH)) + 1):
            m = machs[0] + i * CHECK_MACH
            for k, true in enumerate(section.at(r, m)):
                off = between(list(zip(machs, t[1 + k * len(machs):])), m) - true
                if abs(off) > abs(worst[k][0]):
                    worst[k] = (off, r[0], m)
    return worst


def fmts(machs):
    return ['%g'] + ['%.4f'] * len(machs) + ['%.5f'] * len(machs)


def class_body(name, machs, table):
    pad = ' ' * 12
    return '\n%sname = "%s";\n%smach[] = {%s};\n%s\n%s' % (
        pad, name, pad, ', '.join('%g' % m for m in machs), H.paste('table', table, fmts(machs)), ' ' * 8)


def write(path, name, machs, table, log, how):
    """The section put in the pack's file: its class replaced, or a new one after the last. Returns what was done."""
    text = H.read_text(path)
    if text is None:
        raise SystemExit('%s is not there' % path)
    was = H.parse_text(text)
    known = [k for k, a in was['Airfoils'].items() if a['name'] == name]
    body = class_body(name, machs, table)
    if known:
        if 'mach' not in was['Airfoils'][known[0]]:
            raise SystemExit('"%s" is a low speed section: give the new one a --name of its own' % name)
        start, end = H.class_span(text, 'name', name)
        text, done = text[:start] + body + text[end:], '%s replaced' % known[0]
    else:
        n = int(was['numAirfoils']) + 1
        opened = re.search(r'^[ \t]*class\s+Airfoils\s*\{', text, re.M)
        close = H.close_of(text, opened.end())
        at = text.rfind('\n', 0, close) + 1
        text = text[:at] + '        class Airfoil%02d {' % n + body + '};\n' + text[at:]
        text, done = H.set_field(text, 'numAirfoils', n), 'Airfoil%02d added' % n
    #Read back: the new section as made, every other as it was
    now = H.parse_text(text)
    others = lambda q: {k: a for k, a in q['Airfoils'].items() if a['name'] != name}
    made = [a for a in now['Airfoils'].values() if a['name'] == name]
    if others(now) != others(was) or len(made) != 1 or len(made[0]['table']) != len(table) or made[0]['mach'] != machs:
        raise SystemExit('NOT WRITTEN: the file reads back different')
    H.write_text(path, text)
    H._log(log, path, ('name', name), 'table[]  %d rows, Mach %s' % (len(table), ' '.join('%g' % m for m in machs)), [done, how])
    return done


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--section', required=True, help='the baseline, by its name in helisim_airfoils.hpp')
    ap.add_argument('--name', help='the new section\'s name: the baseline\'s with Mach after it')
    ap.add_argument('--mach', type=float, nargs='+', default=MACH, help='the columns, going up')
    ap.add_argument('--lift', type=float, default=1.0, help='the lift\'s rise with Mach')
    ap.add_argument('--stall', type=float, default=1.0, help='the maximum lift lost with Mach')
    ap.add_argument('--drag', type=float, default=1.0, help='the drag\'s rise with Mach')
    ap.add_argument('--log', help='write it into the pack, logged to this file')
    a = ap.parse_args()
    if not os.environ.get('BMKHS_CONFIG'):
        raise SystemExit('Set BMKHS_CONFIG to the pack\'s config\\bmkhs_config')
    if len(a.mach) < 2 or sorted(set(a.mach)) != a.mach or a.mach[0] < 0.0 or a.mach[-1] > MACH_TOP:
        raise SystemExit('--mach takes two or more, going up, to %g at the most' % MACH_TOP)
    if min(a.lift, a.stall, a.drag) < 0.0:
        raise SystemExit('A correction under 0 turns it round')
    path = os.path.join(os.environ['BMKHS_CONFIG'], FILE)
    sections = {s['name']: s for s in H.parse_hpp(path)['Airfoils'].values()}
    if a.section not in sections:
        raise SystemExit('No section "%s". There are: %s' % (a.section, ', '.join(sections)))
    if 'mach' in sections[a.section]:
        raise SystemExit('"%s" is by Mach already: give the low speed section it came from' % a.section)
    name = a.name or a.section + ' Mach'
    section = Section(sections[a.section]['table'], a.lift, a.stall, a.drag)
    table = section.table(a.mach)
    print('%s from %s: %d rows, %d columns. Lift %g, stall %g, drag %g. No lift at %.1f deg, the most %.2f\n' % (
        name, a.section, len(table), len(table[0]), a.lift, a.stall, a.drag, section.zero, section.most))
    print('   AoA | CL at Mach ' + ' '.join('%6g' % m for m in a.mach) + ' | CD at Mach ' + ' '.join('%7g' % m for m in a.mach))
    n = len(a.mach)
    for r in table:
        print('%6g |            ' % r[0] + ' '.join('%6.3f' % v for v in r[1:1 + n]) + ' |            ' + ' '.join('%7.4f' % v for v in r[1 + n:]))
    (cl, clAoa, clMach), (cd, cdAoa, cdMach) = misses(section, a.mach, table)
    print('\nBetween its columns, off by at the most: CL %+.3f at %g deg, Mach %.2f; CD %+.4f at %g deg, Mach %.2f' % (
        cl, clAoa, clMach, cd, cdAoa, cdMach))
    if a.log:
        os.makedirs(os.path.dirname(os.path.abspath(a.log)), exist_ok=True)
        done = write(path, name, a.mach, table, a.log, 'from %s, lift %g, stall %g, drag %g' % (a.section, a.lift, a.stall, a.drag))
        print('\n%s: %s, logged to %s' % (FILE, done, a.log))
    else:
        print('\nNothing written: --log <file> writes it into the pack')
