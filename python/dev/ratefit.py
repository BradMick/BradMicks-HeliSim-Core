"""The cyclic lift coefficients from the rate the aircraft should reach at full stick.

pitchLiftCoef and rollLiftCoef (the main rotor's, helisim_simpleRotor.hpp) are the aircraft's pitch
and roll control power. With the stick held at full throw in the hover the aircraft settles at a
steady rate, where the control moment meets the aircraft's own damping. This solves the two
coefficients for the rate the real aircraft reaches.

Run it:  set BMKHS_CONFIG=<pack>\\config\\bmkhs_config
         python python/dev/ratefit.py --targets python/dev/fits/<pack>_targets.txt
         python python/dev/ratefit.py --targets <file> --pitch 100 --roll 110

The rates are the targets file's ratePitch / rateRoll (deg/s), or --pitch / --roll.

The SAS is in the loop. Core's flight controls have no lag to hide, so the pilot never feels the
bare airframe: the SAS damps the rate with its proportional row until it reaches its authority,
and at full stick it sits against that limit, pushing the other way. Full throw is therefore the
whole stick less the SAS authority. Quote and fit rates this way, never the bare airframe's.

Printed: the rates as the pack is written, the two coefficients for the target, and the rate at
part stick with them. The rate is the mean of the two directions; they differ where the trim
stick is off center.

These two numbers move everything else the cyclic touches - the stick position at every speed,
and through it the trims. After changing them: refit the main rotor tables (rotortables.py), then
sidefit.py, tailfit.py, and check trim6.py and stability.py. See the guide, "Fitting the whole
aircraft". If this file and the SQF ever disagree, the SQF is right.
"""
import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
import airframe as A  # noqa: E402
import trim6 as T  # noqa: E402
import sixdof as S  # noqa: E402

AXES = (('pitch', 'pitchLiftCoef'), ('roll', 'rollLiftCoef'))


def steady(af, hover, ax, ctl, gwt, rho, pa):
    """The rate (deg/s) at which the moment about axis ax (0 pitch, 1 roll) is zero with that axis's control
    out at ctl - bisected on the aircraft's own damping."""
    def M(w):
        rate = [0.0, 0.0, 0.0]
        rate[ax] = -w  # right-handed rate into Arma's sense
        c = [hover['cyc'], hover['cycLR']]
        c[ax] = ctl
        return af.forces([0.0, 0.0, 0.0], c[0], c[1], hover['pedal'], hover['coll'], rho, pa, gwt=gwt, angVel=rate)[1][ax]
    lo, hi = -12.0, 12.0
    flo = M(lo)
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        fm = M(mid)
        if (fm > 0) == (flo > 0):
            lo, flo = mid, fm
        else:
            hi = mid
    return math.degrees(0.5 * (lo + hi))


def full_throw(af, hover, ax, gwt, rho, pa, stick=1.0):
    """Steady rates (deg/s) both ways at `stick`, the SAS against its authority."""
    a = stick - S.sas_rows()[1][ax]
    return steady(af, hover, ax, a, gwt, rho, pa), steady(af, hover, ax, -a, gwt, rho, pa)


def solve(af, hover, ax, key, target, gwt, rho, pa):
    """The main rotor's `key` for a mean full-throw rate of target deg/s; left set in the rig."""
    main = [r for r in af.rotors if r['type'].lower() == 'main'][0]

    def err(v):
        main[key] = v
        p, n = full_throw(af, hover, ax, gwt, rho, pa)
        return 0.5 * (abs(p) + abs(n)) - target
    a, b = main[key], main[key] * 0.8
    ea, eb = err(a), err(b)
    for _ in range(30):
        if abs(eb) < 0.02 or eb == ea:
            break
        a, ea, b = b, eb, b - eb * (b - a) / (eb - ea)
        eb = err(b)
    main[key] = b
    return b


if __name__ == '__main__':
    ap = T.args(argparse.ArgumentParser(description=__doc__.split('\n')[0]))
    ap.add_argument('--pitch', type=float, default=None, help='deg/s at full throw; default the targets file\'s ratePitch')
    ap.add_argument('--roll', type=float, default=None, help='deg/s; default rateRoll')
    a = ap.parse_args()
    af, targets, gwt, pa, rho = T.setup(a)
    c = targets['cond'] if targets else {}
    want = (a.pitch if a.pitch is not None else c.get('ratePitch'), a.roll if a.roll is not None else c.get('rateRoll'))
    hover = T.sweep(af, [0.0], gwt, rho, pa, a.wings_level_from)[0.0]
    if not hover['ok']:
        raise SystemExit('The hover does not trim')
    main = [r for r in af.rotors if r['type'].lower() == 'main'][0]
    auth = S.sas_rows()[1]
    print('Hover, %.0f kg. Full throw = the whole stick less the SAS authority (pitch %.2f, roll %.2f).' % (gwt, auth[0], auth[1]))
    for ax, (name, key) in enumerate(AXES):
        p, n = full_throw(af, hover, ax, gwt, rho, pa)
        print('  as written: %s %.4f -> full throw %s %+.0f / %+.0f deg/s' % (key, main[key], name, p, n))
    for ax, (name, key) in enumerate(AXES):
        if want[ax] is None:
            print('  no %s rate given (targets rate%s, or --%s): %s left as written' % (name, name.capitalize(), name, key))
            continue
        v = solve(af, hover, ax, key, want[ax], gwt, rho, pa)
        p, n = full_throw(af, hover, ax, gwt, rho, pa)
        part = ['%.2f stick %+.0f / %+.0f' % ((s,) + full_throw(af, hover, ax, gwt, rho, pa, stick=s)) for s in (0.25, 0.5, 0.75)]
        print('  for %.0f deg/s: %s = %.4f -> full throw %s %+.1f / %+.1f deg/s; %s' % (want[ax], key, v, name, p, n, '; '.join(part)))
