"""The tail rotor's rows from the pedal the real aircraft holds.

The tail rotor's liftCoefTable has a row for full left pedal, centered and full right, and a
column for each airspeed. This puts the real pedal position at every speed, and the real pedal's
power either side of it.

Run it:  set BMKHS_CONFIG=<pack>\\config\\bmkhs_config
         python python/dev/tailfit.py --targets python/dev/fits/<pack>_targets.txt

From the targets file: the pedal by airspeed (-1 full left, +1 full right), the pedal travel in
inches each way (pedalInchesLeft / pedalInchesRight) and the yaw moment an inch of pedal makes
(yawPowerPerInch, kNm - from flight data: the pedal's yaw acceleration per inch times the yaw
inertia).

Per airspeed column:
1. The aircraft is trimmed as the pack stands (trim6: no sideslip in the hover, wings level in
   forward flight). The thrust coefficient the tail needs there is kept - it is what balances the
   torque and holds the sideslip, and it does not depend on where the pedal is.
2. That coefficient is put at the REAL pedal for that speed - where the tail rotor sits with it,
   the aircraft's mixing added. A column between two target speeds takes the pedal on the
   straight line between them.
3. The rows either side are set so an inch of pedal at that trim makes yawPowerPerInch. The rows
   are linear in the table key, and the pedal reaches the key through the aircraft's mixing and the
   rotor's controlMap, so both their slopes at the real pedal are divided out.
4. Drag follows lift: each new row is a point on the column's existing lift-to-drag line, so the
   power the tail takes at a given thrust is what it was, and the main rotor's torque fit stands.

Printed: the fit per column, the six rows to paste into the tail rotor, then the check with the
new rows in place - every trim against the real pedal, and in the hover the yaw moment by pedal
and by pilot input each way. Pilot input moves the pedal one for one from the trim, so any
difference between the two ways is the tail rotor's own, about the hover pedal.

Run sidefit.py first: the sideslip decides how much the fin carries, and so the thrust the tail
needs. Needs a three-row tail table (keys -1, 0, +1). If this file and the SQF ever disagree, the
SQF is right.
"""
import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
import airframe as A  # noqa: E402
import trim6 as T  # noqa: E402
import sixdof as S  # noqa: E402


def map_key(cmap, p):
    """The table key the control map gives a pedal, and the map's slope there."""
    if not cmap:
        return p, 1.0
    for a, b in zip(cmap, cmap[1:]):
        if a[0] <= p <= b[0]:
            s = (b[1] - a[1]) / (b[0] - a[0])
            return a[1] + s * (p - a[0]), s
    return max(-1.0, min(1.0, p)), 1.0


def real_pedal(targets, kt):
    """The targets' pedal at kt, on the straight line between the speeds that give one."""
    pts = sorted((k, r['pedal']) for k, r in targets['rows'].items() if r.get('pedal') is not None)
    if kt <= pts[0][0]:
        return pts[0][1]
    for (a, pa_), (b, pb) in zip(pts, pts[1:]):
        if a <= kt <= b:
            return pa_ + (pb - pa_) * (kt - a) / (b - a)
    return pts[-1][1]


def fit(af, targets, gwt, rho, pa, wingsLevelFrom):
    """[(kt, column, trim, real pedal, CL at trim, yaw per CL, (L, M, R), (dL, dM, dR))] per column."""
    c = targets['cond']
    kIn = c['yawPowerPerInch'] * 1e3
    KL, KR = kIn * c['pedalInchesLeft'], kIn * c['pedalInchesRight']
    tail = [r for r in af.rotors if r['type'].lower() == 'tail'][0]
    lt, dt, cmap = tail['liftCoefTable'], tail['dragCoefTable'], tail.get('controlMap')
    if [r[0] for r in lt[1:]] != [-1.0, 0.0, 1.0]:
        raise SystemExit('tailfit needs a three-row tail table, keys -1, 0, +1; this one has ' + str([r[0] for r in lt[1:]]))
    cols = lt[0][1:]
    kts = [round(v * A.MPS_TO_KNOTS, 1) for v in cols]
    trims = T.sweep(af, kts, gwt, rho, pa, wingsLevelFrom)
    out = []
    for j, (col, kt) in enumerate(zip(cols, kts), start=1):
        t = trims[kt]
        if not t['ok']:
            out.append((kt, col, t, None, None, None, tuple(r[j] for r in lt[1:]), tuple(r[j] for r in dt[1:])))
            continue
        L, M, R = (r[j] for r in lt[1:])
        dL, dM, dR = (r[j] for r in dt[1:])
        #Where the tail rotor sits: the pedal and the aircraft's mixing, at the trim's collective
        k, _ = map_key(cmap, af.tail_command(t['pedal'], t['coll'], t['vel']))
        cl = M + (L - M) * (-k) if k < 0 else M + (R - M) * k
        #yaw moment per unit of tail lift coefficient at this trim: every row moved together
        n0 = af.forces(t['vel'], t['cyc'], t['cycLR'], t['pedal'], t['coll'], rho, pa, gwt=gwt)[1][2]
        for r in lt[1:]:
            r[j] += 0.05
        n1 = af.forces(t['vel'], t['cyc'], t['cycLR'], t['pedal'], t['coll'], rho, pa, gwt=gwt)[1][2]
        for r in lt[1:]:
            r[j] -= 0.05
        per = (n1 - n0) / 0.05     #signed: a clockwise main rotor's tail turns the other way
        real = real_pedal(targets, kt)
        kr, slope = map_key(cmap, af.tail_command(real, t['coll'], t['vel']))
        #Table key per unit of the pilot's pedal: the control map's slope times the mixing's
        h = 1e-3
        dk = slope * (af.tail_command(real + h, t['coll'], t['vel']) - af.tail_command(real - h, t['coll'], t['vel'])) / (2.0 * h)
        newM = cl - (KL / per / dk) * (-kr) if kr < 0 else cl + (KR / per / dk) * kr
        newL, newR = newM + KL / per / dk, newM - KR / per / dk
        polar = lambda v: dM + (dL - dM) * (v - M) / (L - M) if (v - M) * (L - M) >= 0.0 else dM + (dR - dM) * (v - M) / (R - M)
        out.append((kt, col, t, real, cl, per, (newL, newM, newR), (polar(newL), polar(newM), polar(newR))))
    return out


def apply(af, out):
    """The fitted rows set in the rig's tail rotor."""
    tail = [r for r in af.rotors if r['type'].lower() == 'tail'][0]
    for j, o in enumerate(out, start=1):
        for i in range(3):
            tail['liftCoefTable'][i + 1][j] = o[6][i]
            tail['dragCoefTable'][i + 1][j] = o[7][i]


def hover_yaw(af, t, targets, gwt, rho, pa):
    """Prints the hover's yaw moment from trim by pedal and by pilot input each way."""
    N = lambda p: af.forces([0.0, 0.0, 0.0], t['cyc'], t['cycLR'], p, t['coll'], rho, pa, gwt=gwt)[1][2] / 1e3
    izz = S.inertia()[0][2][2]
    p0, n0 = t['pedal'], N(t['pedal'])
    acc = lambda n: math.degrees(abs(n) * 1e3 / izz)
    c = targets['cond']
    print('Hover, trim pedal %+.3f: pedal travel left of it %.2f, right of it %.2f. Yaw moment from trim:' % (p0, 1 + p0, 1 - p0))
    print('  full left pedal %+.1f kNm (%.0f deg/s2), full right %+.1f kNm (%.0f deg/s2)' % (N(-1.0) - n0, acc(N(-1.0) - n0), N(1.0) - n0, acc(N(1.0) - n0)))
    print('  per inch about the trim: left %.1f kNm, right %.1f (target %.1f)' % (
        (N(p0 - 0.1) - n0) / (0.1 * c['pedalInchesLeft']), -(N(p0 + 0.1) - n0) / (0.1 * c['pedalInchesRight']), c['yawPowerPerInch']))
    print('  by pilot input - the input moves the pedal one for one from the trim:')
    for u in (0.1, 0.25, 0.5, 1.0):
        nl, nr = N(p0 - u) - n0, N(p0 + u) - n0
        print('    input %.2f: left %.1f deg/s2, right %.1f deg/s2 - right is %.2f times left' % (u, acc(nl), acc(nr), abs(nr / nl) if nl else float('nan')))


if __name__ == '__main__':
    ap = T.args(argparse.ArgumentParser(description=__doc__.split('\n')[0]))
    a = ap.parse_args()
    if not a.targets:
        raise SystemExit('tailfit needs --targets: the pedal by airspeed, the pedal inches and the yaw power per inch')
    af, targets, gwt, pa, rho = T.setup(a)
    for k in ('yawPowerPerInch', 'pedalInchesLeft', 'pedalInchesRight'):
        if k not in targets['cond']:
            raise SystemExit('The targets file gives no ' + k)
    out = fit(af, targets, gwt, rho, pa, a.wings_level_from)
    print('%.0f kg, %.0f ft. Per tail column: the thrust the trim needs kept, put at the real pedal.' % (gwt, pa))
    print('   kt | pedal now -> real | CL at trim | yaw per CL kNm | lift left / center / right     | drag left / center / right')
    for kt, col, t, real, cl, per, L, D in out:
        if real is None:
            print('  %3.0f | does not trim: column left as it is' % kt)
            continue
        print('  %3.0f |  %+.3f -> %+.3f | %+.4f    | %6.1f         | %+.4f / %+.4f / %+.4f | %.4f / %.4f / %.4f' % ((kt, t['pedal'], real, cl, per / 1e3) + L + D))
    hdr = '{"A/S", ' + ', '.join('%6s' % A.kt_key(o[1]) for o in out) + '}'
    for name, idx in (('liftCoefTable', 6), ('dragCoefTable', 7)):
        print('\n            %s[] = {\n                         %s' % (name, hdr))
        for i, key in enumerate((-1.0, 0.0, 1.0)):
            print('                        ,{%5.2f,%s}' % (key, ','.join('%7.4f' % o[idx][i] for o in out)))
        print('                        };')
    apply(af, out)
    kts = sorted(set([o[0] for o in out]) | set(targets['rows']))
    trims = T.sweep(af, kts, gwt, rho, pa, a.wings_level_from)
    print('\nCheck, the new rows in place:')
    print('   kt | pedal    real    | sideslip | torque')
    for kt in kts:
        t = trims[kt]
        print('  %3.0f | %+.3f  %+.3f %s | %+5.1f    | %5.1f%% %s' % (kt, t['pedal'], real_pedal(targets, kt), ' ' if kt in targets['rows'] else '~',
                                                           t['beta'], t['tq'] * 100, '' if t['ok'] else 'NO'))
    print('  (~ = no target at that speed: the pedal on the line between its neighbors)')
    if trims[kts[0]]['ok'] and kts[0] == 0:
        hover_yaw(af, trims[0], targets, gwt, rho, pa)
