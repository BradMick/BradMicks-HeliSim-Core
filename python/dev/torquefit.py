"""The BET main rotor's torque put on the power curve, and its ground effect on the chart's hover.

torqueCorrection[] (helisim_rotor.hpp, the main rotor's) is {airspeed kt, what the main rotor's torque is multiplied by}. Each row is solved with
the aircraft in the six-axis trim at that speed, so the torque it reads there is the targets' curve. A row past the curve's last speed
is not written: the last one holds.

groundEffect is how strong the ground is on Cheeseman and Bennett's shape. It is solved so the hover at the targets'
groundEffect height takes that share of the hover's torque out of ground effect:

    groundEffect = 5:0.80     wheel height ft : share of the OGE torque

Run it:  set BMKHS_CONFIG=<pack>\\config\\bmkhs_config
         set BMKHS_ROTOR_MODEL=1
         python python/dev/torquefit.py --targets python/dev/fits/<pack>_targets.txt --wings-level-from 40 --log <file>

Run it again after anything that changes the trim: the fuselage, the fin, the tail rotor. --check reads the pack as it is and writes
nothing.
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
import engine as E  # noqa: E402 - reads BMKHS_CONFIG at import
import airframe as A  # noqa: E402
import hpp as H  # noqa: E402
import trim6 as T  # noqa: E402

FILE = 'helisim_rotor.hpp'
CLOSE = 0.05  # torque, points
SWEEPS_MAX = 12


def hub_over_wheels(af):
    """The main hub's height over the bottom of the main wheels, m. The pack gives the wheels from the model's own origin, and Core
    takes the bounding center off them (fn_suspensionVariables); the hub is already Core's."""
    wheels = [w for w in A._load('helisim_wheels.hpp')['Wheels'].values() if isinstance(w, dict) and 'position' in w]
    return af.bet[0].pos[2] - min(w['position'][2] - af.bc[2] - w['radius'] for w in wheels if not w.get('castors'))


def fit_torque(af, targets, gwt, rho, pa, wingsLevelFrom):
    """[(kt, factor, trim, target torque %)], the rig left with the rows set."""
    main = af.bet[0]
    curve = targets['cond']['curve']
    factors = {kt: 1.0 for kt, _ in curve}
    main.torqueCorrection = []
    trims = T.sweep(af, sorted(factors), gwt, rho, pa, wingsLevelFrom)
    for _ in range(SWEEPS_MAX):
        off = 0.0
        for kt, want in curve:
            t = trims[kt]
            off = max(off, abs(t['tq'] * 100.0 - want))
            factors[kt] *= 1.0 + (want / (t['tq'] * 100.0) - 1.0)
        if off < CLOSE:
            break
        main.torqueCorrection = [[kt * A.KNOTS_TO_MPS, f] for kt, f in sorted(factors.items())]
        for kt in factors:
            trims[kt] = T.solve(af, kt, gwt, rho, pa, {'beta': 0.0} if kt < wingsLevelFrom else {'bank': 0.0}, trims[kt]['x'])
    used = dict((round(v / A.KNOTS_TO_MPS, 6), f) for v, f in main.torqueCorrection)
    return [(kt, used.get(round(kt, 6), 1.0), trims[kt], want) for kt, want in curve]


def hover(af, gwt, rho, pa, x, height=None):
    af.hubHeight = height
    t = T.solve(af, 0.0, gwt, rho, pa, {'beta': 0.0}, x)
    af.hubHeight = None
    return t


def fit_ground(af, targets, gwt, rho, pa, x):
    """(strength, the hover in ground effect, the hover out of it, hub height m)"""
    main = af.bet[0]
    feet, share = targets['cond']['groundEffect']
    height = feet * A.FT + hub_over_wheels(af)
    out = hover(af, gwt, rho, pa, x)
    lo, hi = 0.0, 8.0
    for _ in range(24):
        main.groundEffect = 0.5 * (lo + hi)
        t = hover(af, gwt, rho, pa, out['x'], height)
        if t['tq'] / out['tq'] > share:
            lo = main.groundEffect
        else:
            hi = main.groundEffect
    return main.groundEffect, t, out, height


if __name__ == '__main__':
    ap = T.args(argparse.ArgumentParser(description=__doc__.split('\n')[0]))
    ap.add_argument('--log', help='the file every write to the pack is logged to')
    ap.add_argument('--check', action='store_true', help='the pack as it is; nothing is written')
    a = ap.parse_args()
    if not a.targets or not (a.log or a.check):
        raise SystemExit('torquefit needs --targets, and --log or --check')
    af, targets, gwt, pa, rho = T.setup(a)
    if af.bet is None:
        raise SystemExit('torquefit is the BET rotor\'s: set BMKHS_ROTOR_MODEL=1')
    main = af.bet[0]
    was, wasGround = [list(r) for r in main.torqueCorrection], main.groundEffect
    before = lambda kt: E.math_linear_interp(was, kt * A.KNOTS_TO_MPS)[1] if was else 1.0
    if a.check:
        trims = T.sweep(af, [kt for kt, _ in targets['cond']['curve']], gwt, rho, pa, a.wings_level_from)
        rows = [(kt, before(kt), trims[kt], want) for kt, want in targets['cond']['curve']]
    else:
        rows = fit_torque(af, targets, gwt, rho, pa, a.wings_level_from)
    print('%.0f kg (%.0f lb), %.0f ft, density %.4f' % (gwt, gwt / T.LB_TO_KG, pa, rho))
    print('   kt | factor (pack was) | torque (curve) | coll   pedal   sideslip')
    bad = []
    for kt, f, t, want in rows:
        miss = abs(t['tq'] * 100.0 - want) > 0.5 or not t['ok']
        print('  %3.0f | %.4f  (%.4f)  | %5.1f  (%5.1f)  | %.3f  %+.3f  %+5.1f %s' % (
            kt, f, before(kt), t['tq'] * 100.0, want, t['coll'], t['pedal'], t['beta'], '' if t['ok'] else 'NO: ' + t['why']))
        if miss:
            bad.append('%.0f kt: %.1f%% for %.1f' % (kt, t['tq'] * 100.0, want))
    x = rows[0][2]['x']
    print('\nOther hovers, OGE: ' + ', '.join('%.0f lb %.1f%% (%.0f)' % (w / T.LB_TO_KG, hover(af, w, rho, pa, x)['tq'] * 100.0, tq)
                                              for w, tq in targets['cond'].get('hover', [])))
    ground = None
    if 'groundEffect' in targets['cond']:
        feet, share = targets['cond']['groundEffect']
        if a.check:
            height, out = feet * A.FT + hub_over_wheels(af), hover(af, gwt, rho, pa, x)
            ground, t = main.groundEffect, hover(af, gwt, rho, pa, x, height)
        else:
            ground, t, out, height = fit_ground(af, targets, gwt, rho, pa, x)
        got = t['tq'] / out['tq']
        print('Ground effect: strength %.4f (pack was %.4f). Wheels at %.0f ft, the hub at %.2f m: %.1f%% for %.1f%% out of it, %.3f (%.2f)' % (
            ground, wasGround, feet, height, t['tq'] * 100.0, out['tq'] * 100.0, got, share))
        for ft in (0.0, 10.0, 20.0, 50.0):
            print('   wheels at %2.0f ft: %.3f of it' % (ft, hover(af, gwt, rho, pa, t['x'], ft * A.FT + hub_over_wheels(af))['tq'] / out['tq']))
        if abs(got - share) > 0.005:
            bad.append('ground effect: %.3f for %.2f' % (got, share))
    if not a.check:
        path = os.path.join(E.AH64_CONFIG, FILE)
        os.makedirs(os.path.dirname(os.path.abspath(a.log)), exist_ok=True)
        n = H.write_table(path, 'torqueCorrection', [[kt, f] for kt, f, _, _ in rows], a.log, ('%g', '%.4f'), where=('type', 'main'))
        if ground is not None:
            n += H.write_field(path, 'groundEffect', H.Raw('%.4f' % ground), a.log, ('type', 'main'))
        print('\nPast %.0f kt, the curve\'s last speed, the last factor holds.' % rows[-1][0])
        print('\n%s: torqueCorrection[] and groundEffect (type main) written, %d changed, logged to %s' % (FILE, n, a.log))
    if bad:
        print('\n%d PROBLEM%s:' % (len(bad), '' if len(bad) == 1 else 'S'))
        for line in bad:
            print('  - ' + line)
        sys.exit(1)
