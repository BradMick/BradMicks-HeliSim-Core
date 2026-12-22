"""The front fuselage's dragCoefTable, by altitude, fitted to the torque level flight takes at max range speed.

Run it:  set BMKHS_CONFIG=<pack>\\config\\bmkhs_config
         python python/dev/drag_trim.py --targets python/dev/fits/<pack>_targets.txt --wings-level-from 20 --log <file>

Max range is the speed that covers the most distance per unit of fuel. It is given, not searched for. From the targets
file:
  maxRange             kt, max range at 0 ft, in the file's air temperature, at gwt. Its torque is the curve's there.
  maxRangeAlt          ft, the altitude of each row of the table
  maxRangeShare        each altitude's max range speed as a share of 0 ft's
  maxRangeTorqueShare  each altitude's torque at max range as a share of 0 ft's

Each altitude is its own row, flown at that altitude only (trim6.py's sweep, wings level from --wings-level-from), so
each is solved by itself: a secant on its drag coefficient, from the pack's own, at three decimals as the pack holds it,
until the torque at that altitude's max range speed is within TQ_TOL of the target. More drag takes more torque. The
table is written into the fuselageFront class in helisim_fuselage.hpp on every run, logged cell by cell
(hpp.write_table), then flown again as written. A row that misses is written as reached, listed after, and it exits 1.

Out of ground effect, at gwt. If this file and the SQF ever disagree, the SQF is right.
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
import engine as E  # noqa: E402 - reads BMKHS_CONFIG at import
import airframe as A  # noqa: E402
import trim6 as T  # noqa: E402
import hpp as H  # noqa: E402

TQ_TOL = 0.005  # a row's torque off its target when it is solved: rotortables.py's
SECANT_MAX = 20  # the most drag coefficients one row tries
LEAST_CD = 0.001  # the least a row's drag coefficient may be
FUSELAGE_FILE = 'helisim_fuselage.hpp'


def targets_by_alt(targets):
    """[(ft, kt, torque)]: each maxRangeAlt, its max range speed and the torque there (a fraction)."""
    c = targets['cond']
    if 'maxRange' not in c:
        return []
    if 'curve' not in c:
        raise SystemExit('The targets file gives maxRange and no curve: the curve gives its torque')
    alts = c.get('maxRangeAlt', [0.0])
    shares, tqShares = c.get('maxRangeShare', [1.0]), c.get('maxRangeTorqueShare', [1.0])
    if not len(alts) == len(shares) == len(tqShares):
        raise SystemExit('The targets file gives %d maxRangeAlt, %d maxRangeShare and %d maxRangeTorqueShare' % (
            len(alts), len(shares), len(tqShares)))
    tq0 = E.math_linear_interp(c['curve'], c['maxRange'])[1] / 100.0
    return [(alt, c['maxRange'] * s, tq0 * q) for alt, s, q in zip(alts, shares, tqShares)]


def torque_at(af, alt, kt, gwt, fat, wlf):
    """Level flight at kt and alt ft, marched up from the hover: the trim."""
    return T.sweep(af, [kt], gwt, A.density(alt, fat), alt, wlf)[kt]


def front(af):
    return af.fus['fuselageFront']


def fit(af, targets, gwt, fat, wlf, say=print):
    """Every maxRangeAlt row solved. {'table': [[ft, cd]], 'rows': [(ft, kt, target, trim as written)], 'problems': [...]}.
    The rig is left with the table as written. say prints each status line (diagnose.say keeps its stall watch quiet)."""
    want = targets_by_alt(targets)
    if not want:
        raise SystemExit('The targets file gives no maxRange')
    pack = front(af)['dragCoefTable']
    table = [[alt, round(E.math_linear_interp(pack, alt)[1], 3)] for alt, _, _ in want]
    problems = []

    def flown(i, cd):
        table[i][1] = cd
        front(af)['dragCoefTable'] = [list(r) for r in table]
        alt, kt, tq = want[i]
        t = torque_at(af, alt, kt, gwt, fat, wlf)
        say('  %5.0f ft, %.1f kt: front drag %.3f, torque %s, target %.1f%%' % (
            alt, kt, cd, '%.1f%%' % (t['tq'] * 100) if t['ok'] else 'no trim: ' + t['why'], tq * 100))
        return t['tq'] if t['ok'] else None

    for i, (alt, kt, tq) in enumerate(want):
        c0 = table[i][1]
        q0 = flown(i, c0)
        if q0 is None:
            problems.append('%.0f ft does not trim at %.1f kt on the pack\'s drag, %.3f' % (alt, kt, c0))
            continue
        tried = {c0: q0}
        c1 = c0 * (0.9 if q0 > tq else 1.1)
        for _ in range(SECANT_MAX):
            if abs(q0 - tq) <= TQ_TOL:
                break
            c1 = round(max(LEAST_CD, c1), 3)
            if c1 in tried:
                break   #the next step is one already flown: nothing closer at three decimals
            q1 = flown(i, c1)
            if q1 is None:
                c1 = 0.5 * (c0 + c1)
                continue
            tried[c1] = q1
            if abs(q1 - tq) <= TQ_TOL or q1 == q0:
                break
            c0, q0, c1 = c1, q1, c1 + (tq - q1) * (c1 - c0) / (q1 - q0)
        table[i][1] = min(tried, key=lambda c: abs(tried[c] - tq))

    front(af)['dragCoefTable'] = [list(r) for r in table]
    rows = [(alt, kt, tq, torque_at(af, alt, kt, gwt, fat, wlf)) for alt, kt, tq in want]
    for (alt, kt, tq, t), (_, cd) in zip(rows, table):
        if not t['ok']:
            problems.append('%.0f ft does not trim at %.1f kt on %.3f: %s' % (alt, kt, cd, t['why']))
        elif abs(t['tq'] - tq) > TQ_TOL:
            problems.append('%.0f ft, %.1f kt: torque %.1f%% for %.1f%%, the closest on %.3f' % (alt, kt, t['tq'] * 100, tq * 100, cd))
    return dict(table=table, rows=rows, problems=problems)


def write(table, log):
    """fuselageFront's dragCoefTable[] into the pack, logged. Cells changed."""
    return H.write_table(os.path.join(E.AH64_CONFIG, FUSELAGE_FILE), 'dragCoefTable', table, log, ('%g', '%.3f'),
                         where=('name', 'fuselageFront'))


if __name__ == '__main__':
    ap = T.args(argparse.ArgumentParser(description=__doc__.split('\n')[0]))
    ap.add_argument('--log', required=True, help='the file every write to the pack is logged to')
    a = ap.parse_args()
    if not a.targets:
        raise SystemExit('drag_trim needs --targets: maxRange and its shares, and the curve')
    af, targets, gwt, pa, rho = T.setup(a)
    fat = a.fat if a.fat is not None else targets['cond'].get('fat', 15.0)
    print('%.0f kg (%.0f lb), %.0f C, out of ground effect, wings level from %.0f kt.' % (gwt, gwt / T.LB_TO_KG, fat, a.wings_level_from))
    r = fit(af, targets, gwt, fat, a.wings_level_from)
    n = write(r['table'], a.log)
    print('\n%s: dragCoefTable[] (fuselageFront) written, %d cell%s changed, logged to %s' % (FUSELAGE_FILE, n, '' if n == 1 else 's', a.log))
    print('\nAs written:')
    print('     ft   drag    max range   torque   target')
    for (alt, cd), (_, kt, tq, t) in zip(r['table'], r['rows']):
        print('  %5.0f  %.3f   %5.1f kt   %s   %5.1f%%' % (alt, cd, kt, '%5.1f%%' % (t['tq'] * 100) if t['ok'] else ' no trim', tq * 100))
    if r['problems']:
        print('\n%d PROBLEM%s - written as reached:' % (len(r['problems']), '' if len(r['problems']) == 1 else 'S'))
        for p in r['problems']:
            print('  - ' + p)
        sys.exit(1)
    print('\nFit OK: every row within %.1f torque points.' % (TQ_TOL * 100))
