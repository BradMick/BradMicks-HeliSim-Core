"""A rotor's airfoil table by angle of attack and Mach: the two blade tables made, a table's drag set, or one made from a low speed section.

Run it:  set BMKHS_CONFIG=<pack>\\config\\bmkhs_config
         python python/dev/airfoiltable.py --blade 23012
         python python/dev/airfoiltable.py --edit "NACA 23012 Mach Table" --name "AH-64D Main Rotor Table" --rows -5 0.5 --cd-times 0.64 --draw drag.html
         python python/dev/airfoiltable.py --edit "AH-64D Main Rotor Table" --rows 7 --cd 0.036 0.039 0.042 0.062 0.205
         python python/dev/airfoiltable.py --section "NACA 4418"

Without --log it prints the table and writes nothing. With it, the section is written into the pack and logged. --draw makes a page of the
lift and drag by angle of attack, a line a Mach: what the pack has beside what was made.

THE BLADE TABLES, --blade 0012 or 23012: "NACA 0012 Mach Table", a symmetric blade, from the pack's own NACA 0012, and "NACA 23012 Mach Table", a
cambered one, from the NACA 23012 (NACA Report 530, table VIII, through this file's NACA_23012). A smooth curve through the low speed points,
and at each Mach, by formula alone:

    lift   the slope rises by Prandtl and Glauert, and the whole curve, its stall included, comes in to the share of the maximum lift
           MAX_LIFT keeps. Past its peak it drops at Mach 0.3 and levels off above
    drag   the low speed drag at the angle that came in, and Lock's 20 (M - Mcr)^4, Mcr from Korn's drag divergence Mach

Read at 13 angles between the six fixed ones, placed where the curves turn. Writing one puts back every cell, drag set by hand included.

--edit SECTION changes the drag of a section by Mach already in the pack, at the angles --rows names: --cd gives a row its value at each Mach,
--cd-times multiplies what is there. The lift and every other row stay. The drag about no lift sets the torque at flat pitch; past about 5 deg it
sets how the torque goes with the g. Fit the corrections again after it (torquefit.py). The two blade tables are the base every pack keeps as made:
--edit will not write one. --name puts the edited copy in the pack under the aircraft's own name, and its rotor's airfoil row names that.

FROM A LOW SPEED SECTION, --section. The baseline is a section in the pack's helisim_airfoils.hpp, its table[] {AoA, CL, CD} rows. The result is a section of its own, the
baseline left as it is for the wings and surfaces that use it:

    mach[]  = {0.3, 0.5, 0.6, 0.7, 0.8};
    table[] = {AoA, a CL for each Mach, a CD for each Mach}

It has the baseline's own angles, -180 to 180. The rows from 45 deg out are the baseline's at every Mach. Between them three corrections
are put on it, each 1 as given, 0 for none, anything between or past as needed. At Mach 0.3 and under there are none:

    --lift    the lift's rise with Mach before the stall, 1 / sqrt (1 - Mach^2) (Prandtl and Glauert)
    --stall   how much of its maximum lift it loses with Mach
    --drag    the drag's rise with Mach, which starts at a lower Mach the harder it is loaded

The last two are shaped on the SC1095's lift and drag maps (NASA CR-166309, tables 1.5.2 and 1.5.3).

It is a new class the first time it is written, the same one after. The name is the baseline's with Mach after it, or --name.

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


# ---------------------------------------------------------------------------------------------
# The blade tables
# ---------------------------------------------------------------------------------------------

#{AoA, CL, CD} at low speed. NACA Report 530, table VIII; -10 and -5 are on its lift's slope, nothing was measured there
NACA_23012 = [[-10, -0.88, 0.0125], [-5, -0.38, 0.0100], [-3.2, -0.2, 0.0090], [-1.2, 0.0, 0.0079], [0, 0.12, 0.0072], [0.8, 0.2, 0.0068],
              [1.8, 0.3, 0.0070], [2.8, 0.4, 0.0078], [3.8, 0.5, 0.0089], [4.9, 0.6, 0.0097], [5.9, 0.7, 0.0105], [6.9, 0.8, 0.0110],
              [7.9, 0.9, 0.0114], [8.9, 1.0, 0.0116], [9.8, 1.1, 0.0121], [10.8, 1.2, 0.0125], [11.8, 1.3, 0.0139], [13.0, 1.4, 0.0169],
              [13.9, 1.46, 0.0251], [15.4, 1.2, 0.1168], [17.1, 1.1, 0.162], [18.8, 1.0, 0.194]]
#Its name in the pack, whether it is the same both ways up, the lift it is made for, its rows between the fixed ones
BLADES = {'0012': ('NACA 0012 Mach Table', True, 0.0, [-18, -15.5, -12.5, -10, -7, -4.5, 0, 4.5, 7, 10, 12.5, 15.5, 18]),
          '23012': ('NACA 23012 Mach Table', False, 0.3, [-15.5, -12, -9.5, -7.5, -5, 0.5, 5.5, 7, 9, 10.5, 12, 14, 15.5])}
SYMMETRIC = 'NACA 0012'  # the pack's section: the symmetric blade, and what the 23012 has no point for
THICKNESS, KORN, LOCK = 0.12, 0.87, 20.0  # of the chord; drag divergence Mach = KORN - thickness - lift / 10; the rise past the critical Mach
CRITICAL_BELOW = (0.1 / 80.0) ** (1.0 / 3.0)  # the critical Mach is this much under the drag divergence Mach
PLATE = (32, 40, 50)  # deg, a flat plate's lift and drag from here
FINE, FINE_TO = 0.25, 20.0  # deg, the curve's own step and how far it goes
STALL_TO = 18.0  # deg, the peak lift is looked for up to here


def smooth(points, x):
    """The curve through points at x, never over or under them (Fritsch and Carlson)."""
    X, Y = [p[0] for p in points], [p[1] for p in points]
    h = [b - a for a, b in zip(X, X[1:])]
    d = [(b - a) / w for a, b, w in zip(Y, Y[1:], h)]
    slope = [d[0]] + [0.0] * (len(X) - 2) + [d[-1]]
    for k in range(1, len(X) - 1):
        if d[k - 1] * d[k] > 0.0:
            w1, w2 = 2.0 * h[k] + h[k - 1], h[k] + 2.0 * h[k - 1]
            slope[k] = (w1 + w2) / (w1 / d[k - 1] + w2 / d[k])
    k = next((q for q in range(len(X) - 1) if x <= X[q + 1]), len(X) - 2)
    s = (x - X[k]) / h[k]
    return (Y[k] * (1 + 2 * s) * (1 - s) ** 2 + h[k] * slope[k] * s * (1 - s) ** 2 + Y[k + 1] * s * s * (3 - 2 * s)
            + h[k] * slope[k + 1] * s * s * (s - 1))


class Blade:
    """A blade table's low speed curve, and what Mach does to it."""

    def __init__(self, symmetric, designLift, low):
        #low: the pack's symmetric section
        if symmetric:
            points = [r[:3] for r in low if 0.0 <= r[0] < 30.0]
            points = [[-a, -l, d] for a, l, d in points if a > 0.0] + points
        else:
            points = [r[:3] for r in low if -30.0 < r[0] < -12.0] + NACA_23012
        plate = lambda a: [a, math.copysign(1.05 * math.sin(math.radians(2.0 * abs(a))), a), 1.8 * math.sin(math.radians(a)) ** 2]
        points = sorted(points + [plate(a * way) for a in PLATE for way in (-1, 1)])
        self.lift, self.drag = [[p[0], p[1]] for p in points], [[p[0], p[2]] for p in points]
        self.symmetric, self.designLift = symmetric, designLift
        fine = [k / 20.0 for k in range(-440, 441)]
        self.zero = min((a for a in fine if abs(a) <= 5.0), key=lambda a: abs(smooth(self.lift, a)))
        self.up = max(fine, key=lambda a: smooth(self.lift, a)) - self.zero
        self.down = self.zero - min(fine, key=lambda a: smooth(self.lift, a))

    def at(self, aoa, mach):
        """(CL, CD) before the shaping table() does."""
        if mach <= MACH_LOW:
            return smooth(self.lift, aoa), smooth(self.drag, aoa)
        off = aoa - self.zero
        kept = between(MAX_LIFT, mach)
        #The angle comes in as the slope rises and the top falls; past the stall it moves on degree for degree
        share = kept / math.sqrt((1.0 - MACH_LOW ** 2) / (1.0 - mach * mach))
        stall = self.up if off >= 0.0 else self.down
        low = abs(off) / share if abs(off) <= share * stall else stall + abs(off) - share * stall
        there, unstalled = (self.zero + math.copysign(v, off) for v in (low, min(low, stall)))
        critical = KORN - THICKNESS - abs(kept * smooth(self.lift, unstalled) - self.designLift) / 10.0 - CRITICAL_BELOW
        return kept * smooth(self.lift, there), smooth(self.drag, there) + LOCK * max(mach - critical, 0.0) ** 4

    def table(self, machs, rows, low):
        """{AoA, a CL for each Mach, a CD for each}: rows' angles between the symmetric section's own past 30 deg."""
        n, steps = len(machs), int(round(FINE_TO / FINE))
        fine = [k * FINE for k in range(-steps, steps + 1)]
        curve = {a: [v[k] for k in (0, 1) for v in [self.at(a, m) for m in machs]] for a in fine}
        for c in range(n):
            if not self.symmetric or c == n - 1:
                self._no_dent(curve, [a for a in fine if a <= 0.0], n + c)
                if self.symmetric:
                    for a in fine:
                        if a < 0.0:
                            curve[-a][n + c] = curve[a][n + c]
            if machs[c] > MACH_LOW:
                #Level past the peak, both ways
                top = max((a for a in fine if 0.0 <= a <= STALL_TO), key=lambda a: curve[a][c])
                bottom = min((a for a in fine if -STALL_TO <= a <= 0.0), key=lambda a: curve[a][c])
                for a in fine:
                    if a > top or a < bottom:
                        curve[a][c] = curve[top if a > top else bottom][c]
        out = [[r[0]] + [r[1]] * n + [r[2]] * n for r in low if abs(r[0]) > 30.0]
        return sorted(out + [[float(a)] + curve[a] for a in rows])

    @staticmethod
    def _no_dent(curve, angles, k):
        """The drag's column k made to steepen all the way out: a straight line across any dent, touching the curve at both ends."""
        hull = []
        for a in angles:
            while len(hull) > 1 and ((curve[hull[-1]][k] - curve[hull[-2]][k]) * (a - hull[-2])
                                     >= (curve[a][k] - curve[hull[-2]][k]) * (hull[-1] - hull[-2])):
                hull.pop()
            hull.append(a)
        for i, j in zip(hull, hull[1:]):
            lo, hi = curve[i][k], curve[j][k]
            for a in angles:
                if i <= a <= j:
                    curve[a][k] = lo + (hi - lo) * (a - i) / (j - i)


def edited(table, machs, rows, cd=None, times=None):
    """table with the drag of the rows named set to cd, a value a Mach, or multiplied by times."""
    n, out = len(machs), [list(r) for r in table]
    for aoa in rows:
        row = next((r for r in out if r[0] == aoa), None)
        if row is None:
            raise SystemExit('No row at %g deg. There are: %s' % (aoa, ' '.join('%g' % r[0] for r in out)))
        #As the table is written, five places
        row[1 + n:] = [round(v, 5) for v in (cd if cd else [v * times for v in row[1 + n:]])]
    return out


# ---------------------------------------------------------------------------------------------
# The picture
# ---------------------------------------------------------------------------------------------

DRAW_TO = 18.5  # deg
LIGHT, DARK, CHANGED, INK, SOFT = '#8fbdf2', '#0b2f5c', '#f47230', '#191919', '#666666'


def draw(path, name, machs, table, was):
    """An HTML page: lift and drag by angle of attack, a line a Mach. was: the pack's own table on the left, its changed cells marked."""
    n, sides = len(machs), ([('in the pack', was, None)] if was else []) + [('made here', table, was)]
    near = lambda t: [r for r in t if abs(r[0]) <= DRAW_TO]
    shade = lambda c: '#' + ''.join('%02x' % round(int(LIGHT[i:i + 2], 16) + (int(DARK[i:i + 2], 16) - int(LIGHT[i:i + 2], 16)) * c / max(n - 1, 1))
                                    for i in (1, 3, 5))
    cells = lambda k: [v for _, t, _ in sides for r in near(t) for v in r[1 + k * n:1 + (k + 1) * n]]
    out, W, HIGH = [], 640, 380
    text = lambda x, y, s, size=12, color=SOFT, anchor='start', weight=400: out.append(
        '<text x="%.1f" y="%.1f" font-size="%d" font-weight="%d" fill="%s" text-anchor="%s">%s</text>' % (x, y, size, weight, color, anchor, s))
    for col, (label, t, before) in enumerate(sides):
        old = {r[0]: r for r in before or []}
        for k, what in enumerate(('lift coefficient, CL', 'drag coefficient, CD')):
            left, top, step = 70 + 800 * col, 120 + 500 * k, (0.5, 0.1)[k]
            lo, hi = math.floor(min(cells(k)) / step) * step if k == 0 else 0.0, math.ceil(max(cells(k)) / step) * step
            X = lambda a: left + (a + DRAW_TO) / (2 * DRAW_TO) * W
            Y = lambda v: top + HIGH - (v - lo) / (hi - lo) * HIGH
            text(left - 40, top - 30, '%s, %s' % (name, label), 15, INK, weight=600)
            text(left - 40, top - 12, what)
            for i in range(int(round((hi - lo) / step)) + 1):
                v = lo + i * step
                out.append('<line x1="%g" x2="%g" y1="%.1f" y2="%.1f" stroke="%s"/>' % (left, left + W, Y(v), Y(v), '#bbbbbb' if abs(v) < 1e-9 else '#e6e6e6'))
                text(left - 7, Y(v) + 4, '%g' % round(v, 6), anchor='end')
            for a in range(-15, 16, 5):
                text(X(a), top + HIGH + 18, a, anchor='middle')
            text(left + W / 2, top + HIGH + 36, 'angle of attack, deg', anchor='middle')
            ends = []
            for c in range(n):
                i, rows = 1 + k * n + c, near(t)
                out.append('<polyline fill="none" stroke="%s" stroke-width="2.5" stroke-linejoin="round" points="%s"/>' % (
                    shade(c), ' '.join('%.1f,%.1f' % (X(r[0]), Y(r[i])) for r in rows)))
                for r in rows:
                    new = r[0] in old and abs(old[r[0]][i] - r[i]) > 5e-6
                    out.append('<circle cx="%.1f" cy="%.1f" r="3" fill="%s"><title>%g deg, Mach %g: %g</title></circle>' % (
                        X(r[0]), Y(r[i]), CHANGED if new else INK, r[0], machs[c], r[i]))
                ends.append([Y(rows[-1][i]), 'Mach %g' % machs[c], X(rows[-1][0])])
            ends.sort()
            for i, end in enumerate(ends):
                end[0] = max(end[0], ends[i - 1][0] + 14) if i else end[0]
                text(end[2] + 8, end[0] + 4, end[1], 12, INK)
    wide = 800 * len(sides) + 20
    page = '<!DOCTYPE html><html><head><meta charset="utf-8"><title>%s</title></head><body style="margin:0;background:#fff">' % name
    page += '<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="1080" font-family="Segoe UI,Arial">' % wide
    page += '<text x="30" y="42" font-size="21" font-weight="600" fill="%s">%s%s</text>' % (INK, name, '. Orange points change' if was else '')
    with open(path, 'w', encoding='utf-8', newline='\n') as f:
        f.write(page + ''.join(out) + '</svg></body></html>\n')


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


def show(machs, table):
    n = len(machs)
    print('   AoA | CL at Mach ' + ' '.join('%6g' % m for m in machs) + ' | CD at Mach ' + ' '.join('%7g' % m for m in machs))
    for r in table:
        print('%6g |            ' % r[0] + ' '.join('%6.3f' % v for v in r[1:1 + n]) + ' |            ' + ' '.join('%7.4f' % v for v in r[1 + n:]))


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    what = ap.add_mutually_exclusive_group(required=True)
    what.add_argument('--blade', choices=sorted(BLADES), help='make one of the two blade tables')
    what.add_argument('--edit', metavar='SECTION', help='set the drag of a section by Mach already in the pack')
    what.add_argument('--section', help='make one from this low speed section, by its name in helisim_airfoils.hpp')
    ap.add_argument('--rows', type=float, nargs='+', help='with --edit: the angles, deg')
    ap.add_argument('--cd', type=float, nargs='+', help='with --edit: the drag at those angles, a value for each Mach')
    ap.add_argument('--cd-times', type=float, help='with --edit: what the drag there is multiplied by')
    ap.add_argument('--name', help='the new section\'s name: with --section the baseline\'s with Mach after it, with --edit the section itself')
    ap.add_argument('--mach', type=float, nargs='+', default=MACH, help='the columns, going up')
    ap.add_argument('--lift', type=float, default=1.0, help='with --section: the lift\'s rise with Mach')
    ap.add_argument('--stall', type=float, default=1.0, help='with --section: the maximum lift lost with Mach')
    ap.add_argument('--drag', type=float, default=1.0, help='with --section: the drag\'s rise with Mach')
    ap.add_argument('--draw', metavar='FILE', help='an HTML page of the curves')
    ap.add_argument('--log', help='write it into the pack, logged to this file')
    a = ap.parse_args()
    if not os.environ.get('BMKHS_CONFIG'):
        raise SystemExit('Set BMKHS_CONFIG to the pack\'s config\\bmkhs_config')
    if len(a.mach) < 2 or sorted(set(a.mach)) != a.mach or a.mach[0] < 0.0 or a.mach[-1] > MACH_TOP:
        raise SystemExit('--mach takes two or more, going up, to %g at the most' % MACH_TOP)
    if min(a.lift, a.stall, a.drag) < 0.0:
        raise SystemExit('A correction under 0 turns it round')
    if bool(a.edit) != bool(a.rows) or bool(a.edit) != (bool(a.cd) != (a.cd_times is not None)):
        raise SystemExit('--edit takes --rows, and one of --cd and --cd-times')
    if min((a.cd or [1.0]) + [1.0 if a.cd_times is None else a.cd_times]) <= 0.0:
        raise SystemExit('Drag is over 0')
    path = os.path.join(os.environ['BMKHS_CONFIG'], FILE)
    sections = {s['name']: s for s in H.parse_hpp(path)['Airfoils'].values()}
    asked = a.edit or a.section or SYMMETRIC
    if asked not in sections:
        raise SystemExit('No section "%s". There are: %s' % (asked, ', '.join(sections)))
    machs, base = a.mach, sections[asked]
    if a.edit:
        if 'mach' not in base:
            raise SystemExit('"%s" is a low speed section: wings and surfaces use it' % a.edit)
        name, machs = a.name or a.edit, base['mach']
        if name in [b[0] for b in BLADES.values()]:
            raise SystemExit('"%s" is a base table and stays as made: give the edited one a --name, such as "AH-6J Main Rotor Table"' % name)
        if a.cd and len(a.cd) != len(machs):
            raise SystemExit('--cd takes %d, one for Mach %s' % (len(machs), ' '.join('%g' % m for m in machs)))
        table = edited(base['table'], machs, a.rows, a.cd, a.cd_times)
        how = 'drag at %s deg %s' % (' '.join('%g' % r for r in a.rows), 'set to ' + ' '.join('%g' % v for v in a.cd) if a.cd else 'x %g' % a.cd_times)
        print('%s: %s\n' % (name, how))
    elif a.blade:
        name, symmetric, designLift, rows = BLADES[a.blade]
        table, how = Blade(symmetric, designLift, base['table']).table(machs, rows, base['table']), 'from the NACA %s' % ('0012' if symmetric else '23012')
        print('%s, %s: %d rows, %d columns\n' % (name, how, len(table), len(table[0])))
    else:
        if 'mach' in base:
            raise SystemExit('"%s" is by Mach already: give the low speed section it came from' % a.section)
        name = a.name or a.section + ' Mach'
        if name in [b[0] for b in BLADES.values()]:
            raise SystemExit('"%s" is a base table: --blade makes it' % name)
        section = Section(base['table'], a.lift, a.stall, a.drag)
        table, how = section.table(machs), 'from %s, lift %g, stall %g, drag %g' % (a.section, a.lift, a.stall, a.drag)
        print('%s %s: %d rows, %d columns. No lift at %.1f deg, the most %.2f\n' % (name, how, len(table), len(table[0]), section.zero, section.most))
    show(machs, table)
    if a.section:
        (cl, clAoa, clMach), (cd, cdAoa, cdMach) = misses(section, machs, table)
        print('\nBetween its columns, off by at the most: CL %+.3f at %g deg, Mach %.2f; CD %+.4f at %g deg, Mach %.2f' % (
            cl, clAoa, clMach, cd, cdAoa, cdMach))
    was = sections.get(name, base if a.edit else {})
    was = was['table'] if was.get('mach') == machs else None
    if was:
        n, old = len(machs), {r[0]: r for r in was}
        off = [(r[0], 'CL' if i <= n else 'CD', machs[(i - 1) % n]) for r in table for i in range(1, len(r)) if r[0] in old and abs(old[r[0]][i] - r[i]) > (6e-5 if i <= n else 6e-6)]
        print('\nThe pack\'s "%s": %s' % (name, '%d cells differ, at %s deg' % (len(off), ' '.join('%g' % v for v in sorted({o[0] for o in off}))) if off else 'the same'))
    if a.draw:
        draw(a.draw, name, machs, table, was)
        print('\nDrawn: %s' % a.draw)
    if a.log:
        os.makedirs(os.path.dirname(os.path.abspath(a.log)), exist_ok=True)
        done = write(path, name, machs, table, a.log, how)
        print('\n%s: %s, logged to %s' % (FILE, done, a.log))
    else:
        print('\nNothing written: --log <file> writes it into the pack')
