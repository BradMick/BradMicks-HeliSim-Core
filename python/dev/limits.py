"""How far the tuning loop may move each setting with no airspeed in it (scales.py), worked out for any aircraft from
published data. One aircraft's own numbers never go here: they go in its targets file.

Airfoil sections (wings, stabilator and fin lift): the section's lift slope at zero lift, held between the lowest and the
highest of NACA Report 824's measured sections:
    SECTION_SLOPE_MIN  0.074 per deg   the lowest, rough: 66-series at 21% thick (fig. 38(e), p. 32, read off the graph)
    SECTION_SLOPE_MAX  2 pi per rad    thin airfoil theory, which the four- and five-digit and 64-series sections come
                                       very close to (p. 30), and none in fig. 38 is over
The fuselage columns (scales.py's top and side sets): the rig's whole fuselage, its front, top and side sets about the CG,
is measured the way the wind tunnel measured real fuselages, each force over q R^2 and each moment over q R^3 (R the main
rotor's radius), and each measure held inside the span of the published ones (FUSELAGES):
    top CL   lift slope           -dZ/d alpha            per rad
    top CM   pitch moment slope   dM/d alpha             per rad, + nose up
    top CD   drag change          body-axis drag at +-10 deg alpha over that at 0
    side CL  side force slope     dY/d beta              per rad, + right
    side CM  yaw moment slope     dN/d beta              per rad, + nose right
Each is a difference over +-STEP_DEG. side CD has no published measure, and is held where it is.
A setting already outside its span may move only back toward it.

Adding a fuselage measured in a wind tunnel to FUSELAGES, with its source, widens the spans for every aircraft. The
aircraft's own published fuselage, where there is one, goes in its targets file and widens its own spans only: each
derivative over the dynamic pressure, m^2 per rad for a force and m^3 per rad for a moment, signed as the measures are:
    fuselageLiftPerQ (+ up)   fuselagePitchPerQ (+ nose up)   fuselageSidePerQ (+ right)   fuselageYawPerQ (+ nose right)

Run it:  set BMKHS_CONFIG=<pack>\\config\\bmkhs_config
         python python/dev/limits.py --targets python/dev/fits/<pack>_targets.txt
         every published measure, the pack's, and each setting's range. Writes nothing.
"""
import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
import engine as E  # noqa: E402 - reads BMKHS_CONFIG at import
import airframe as A  # noqa: E402
import scales as S  # noqa: E402

REPORT_824 = 'NACA Report 824'
SECTION_SLOPE_MIN = 0.074  # per deg: fig. 38(e), p. 32
SECTION_SLOPE_MAX = 2.0 * math.pi * math.pi / 180.0  # per deg: p. 30

PADFIELD = 'Padfield, Helicopter Flight Dynamics'
PADFIELD_V = 30.48  # m/s: the speed the forces are given at (p. 267)
PADFIELD_RHO = E.ISA_STD_DAY_AIR_DENSITY  # ASSUMED: the book gives no density; sea level
STEP_DEG = 10.0
SENS_STEP = 0.05  # a fuselage scale's move to read how it moves its measure

#Padfield's small-angle fits to wind tunnel data, N and Nm at PADFIELD_V, polynomial coefficients from the constant up, in
#alpha (X, Z, M) or beta (Y, N), rad. Axes: X forward, Y right, Z down, M nose up, N nose right.
FUSELAGES = [
    dict(name='Lynx', R=6.4, where='eqns 4B.1-4B.5, p. 267; R, p. 261. 4B.2 is printed X: it is in beta alone, the side force Y',
         X=(-1112.06, 0.0, 3113.75), Y=(0.0, -8896.44), Z=(0.0, -4225.81), M=(0.0, 10168.65), N=(0.0, -10168.65)),
    dict(name='Bo105', R=4.91, where='eqns 4B.6-4B.10, p. 268; R, p. 263',
         X=(-580.6, -454.0, 6.2, 4648.9), Y=(-6.9, -2399.0, -1.7, 12.7), Z=(-51.1, -1202.0, 1515.7, -604.2),
         M=(-1191.8, 12752.0, 8201.3, -5796.7), N=(0.0, -10028.0)),
    dict(name='Puma', R=7.5, where='eqns 4B.11-4B.15, p. 268; R, p. 265',
         X=(-822.9, 44.5, 911.9, 1663.6), Y=(0.0, -11672.0), Z=(-458.2, -5693.7, 2077.3, -3958.9),
         M=(-1065.7, 8745.0, 12473.5, -10033.0), N=(0.0, -24269.2, 0.0, 97619.0)),
]

#setting: (measure, unit)
MEASURES = {'top CL': ('lift slope', 'per rad'), 'top CM': ('pitch moment slope', 'per rad'),
            'top CD': ('drag change', 'at +-10 deg'), 'side CL': ('side force slope', 'per rad'),
            'side CM': ('yaw moment slope', 'per rad')}
HELD = {'side CD': 'no published measure'}
#setting: (the targets file's own derivative per q, the power of R it is divided by)
OWN = {'top CL': ('fuselageLiftPerQ', 2), 'top CM': ('fuselagePitchPerQ', 3), 'side CL': ('fuselageSidePerQ', 2),
       'side CM': ('fuselageYawPerQ', 3)}


def measure(name, g, q, R):
    """One measure of a fuselage. g(alpha, beta) in rad gives (X, Y, Z, M, N), N and Nm."""
    h = math.radians(STEP_DEG)
    f, m = q * R * R, q * R * R * R
    what = MEASURES[name][0]
    if what == 'lift slope':
        return -(g(h, 0.0)[2] - g(-h, 0.0)[2]) / (2.0 * h) / f
    if what == 'pitch moment slope':
        return (g(h, 0.0)[3] - g(-h, 0.0)[3]) / (2.0 * h) / m
    if what == 'side force slope':
        return (g(0.0, h)[1] - g(0.0, -h)[1]) / (2.0 * h) / f
    if what == 'yaw moment slope':
        return (g(0.0, h)[4] - g(0.0, -h)[4]) / (2.0 * h) / m
    return -(0.5 * (g(h, 0.0)[0] + g(-h, 0.0)[0]) - g(0.0, 0.0)[0]) / f


def _poly(c, x):
    return sum(k * x ** i for i, k in enumerate(c))


def published(name, targets=None):
    """{aircraft: the measure} of every published fuselage, and this aircraft's own from its targets file."""
    q = 0.5 * PADFIELD_RHO * PADFIELD_V ** 2
    out = {f['name']: measure(name, lambda a, b, f=f: (_poly(f['X'], a), _poly(f['Y'], b), _poly(f['Z'], a),
                                                         _poly(f['M'], a), _poly(f['N'], b)), q, f['R'])
           for f in FUSELAGES}
    key, n = OWN.get(name, (None, 0))
    if targets and key in targets['cond']:
        out['its own'] = targets['cond'][key] / main_radius() ** n
    return out


def span(name, targets=None):
    """(lowest, its aircraft, highest, its aircraft) of a measure."""
    p = published(name, targets)
    lo, hi = min(p, key=p.get), max(p, key=p.get)
    return p[lo], lo, p[hi], hi


def main_radius():
    """The largest main rotor's blade radius, m."""
    return max(r['bladeRadius'] for r in A.FO.rotors() if E.rotor_type(r['type']) == E.MAIN)


def rig(name, af):
    """The measure on the rig's fuselage as it stands: the front, top and side sets about the CG, sea level."""
    rho, V = E.ISA_STD_DAY_AIR_DENSITY, PADFIELD_V

    def g(a, b):
        vel = [V * math.sin(b), V * math.cos(a) * math.cos(b), -V * math.sin(a) * math.cos(b)]
        F, M = [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
        for f, m in (A.fuselage_front(af.fus['fuselageFront'], vel, rho, 0.0, af.cg),
                     A.fuselage_panels(af.fus['fuselageTop'], vel, rho, af.cg),
                     A.fuselage_panels(af.fus['fuselageSide'], vel, rho, af.cg)):
            F, M = A._add(F, f), A._add(M, m)
        return F[1], F[0], -F[2], M[0], -M[2]
    return measure(name, g, 0.5 * rho * V * V, main_radius())


def zero_lift_slope(rows):
    """A section's lift slope at zero lift, per deg: the rising stretch through CL 0 nearest 0 deg, between its anchors."""
    r = sorted((x for x in rows if abs(x[0]) < S.ANCHOR), key=lambda x: x[0])
    best = None
    for i in range(len(r) - 1):
        a, b = r[i], r[i + 1]
        if a[1] <= 0.0 < b[1]:
            if a[1] == 0.0 and i > 0:
                k, at = (b[1] - r[i - 1][1]) / (b[0] - r[i - 1][0]), a[0]
            else:
                k = (b[1] - a[1]) / (b[0] - a[0])
                at = a[0] - a[1] / k
            if k > 0.0 and (best is None or abs(at) < abs(best[1])):
                best = (k, at)
    return None if best is None else best[0]


def section_rows(af, group):
    """The group's section table on the rig, None when the aircraft has none."""
    return next((w['airfoilTable'] for w in af.wings if w['name'] in S.surfaces(group)), None)


def bounds(af, s, targets=None):
    """{setting: (lowest scale, highest scale, what holds it)} for the scales s ({setting: factor on the pack}), each with
    the others where s has them. A setting outside its span may only move back: its own scale is a bound."""
    out = {}
    for name, v in s.items():
        if name in HELD:
            out[name] = (v, v, 'held: %s' % HELD[name])
            continue
        kind, what, _ = S._split(name)
        if kind == 'airfoil':
            rows = section_rows(af, what)
            if rows is None:
                out[name] = (v, v, 'held: this aircraft has no %s' % what)
                continue
            k = zero_lift_slope(rows)
            if k is None:
                out[name] = (v, v, 'held: its section has no lift slope through zero lift')
                continue
            lo, hi = SECTION_SLOPE_MIN / k, SECTION_SLOPE_MAX / k
            why = 'lift slope %.4f per deg at x1; %.4f to %.4f per deg (%s, fig. 38 p. 32 and p. 30)%s' % (
                k, SECTION_SLOPE_MIN, SECTION_SLOPE_MAX, REPORT_824,
                '; outside the span, so it moves only toward it' if not lo <= 1.0 <= hi else '')
        else:
            with S.tried(af, s):
                m0 = rig(name, af)
            with S.tried(af, dict(s, **{name: v * (1.0 + SENS_STEP)})):
                m1 = rig(name, af)
            d = (m1 - m0) / (v * SENS_STEP)
            plo, alo, phi, ahi = span(name, targets)
            if d == 0.0:
                out[name] = (v, v, 'held: it does not move its %s' % MEASURES[name][0])
                continue
            a, b = v + (plo - m0) / d, v + (phi - m0) / d
            lo, hi = min(a, b), max(a, b)
            why = '%s %.4g %s here; %.4g (%s) to %.4g (%s), %s%s%s' % (
                MEASURES[name][0], m0, MEASURES[name][1], plo, alo, phi, ahi, PADFIELD,
                '; its own, the targets file' if 'its own' in (alo, ahi) else '',
                '; outside the span, so it moves only toward it' if not plo <= m0 <= phi else '')
        #0 turns the shape over
        out[name] = (max(min(lo, v), 0.0), max(hi, v), why)
    return out


def outside(af, s, was, targets=None):
    """The fuselage measures s puts outside their span that were inside at was, or further out than there."""
    bad = []
    for name in s:
        if name not in MEASURES:
            continue
        plo, _, phi, _ = span(name, targets)
        with S.tried(af, s):
            m = rig(name, af)
        with S.tried(af, was):
            m0 = rig(name, af)
        off = lambda x: max(plo - x, x - phi, 0.0)
        if off(m) > off(m0) + 1e-12:
            bad.append('%s %.4g, outside %.4g to %.4g' % (MEASURES[name][0], m, plo, phi))
    return bad


def main():
    T = __import__('trim6')
    ap = T.args(argparse.ArgumentParser(description=__doc__.split('\n')[0]))
    a = ap.parse_args()
    af, targets = T.setup(a)[:2]
    print('Published fuselages, each force over q R^2 and moment over q R^3 (%s, %.2f m/s, density %.3f ASSUMED):'
          % (PADFIELD, PADFIELD_V, PADFIELD_RHO))
    for f in FUSELAGES:
        print('  %-6s R %.2f m  %s' % (f['name'], f['R'], f['where']))
    print('\n  %-8s %-20s %10s %10s %10s %10s %10s' % ('setting', 'measure', *[f['name'] for f in FUSELAGES], 'its own', 'this pack'))
    for name, (what, unit) in MEASURES.items():
        p = published(name, targets)
        own = '%10.4g' % p['its own'] if 'its own' in p else '%10s' % '-'
        print('  %-8s %-20s %10.4g %10.4g %10.4g %s %10.4g   %s' % (name, what, *[p[f['name']] for f in FUSELAGES], own, rig(name, af), unit))
    print('  main rotor radius here %.3f m; its own: the targets file\'s, over this radius' % main_radius())
    print('\nEach setting\'s range, as a factor on the pack as it is:')
    for name, (lo, hi, why) in bounds(af, {n: 1.0 for n in S.SETTINGS}, targets).items():
        print('  %-16s x%.4f to x%.4f   %s' % (name, lo, hi, why))


if __name__ == '__main__':
    main()
