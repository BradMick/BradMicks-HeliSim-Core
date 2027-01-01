"""The BET main rotor's torque put on the power curve, and its ground effect on the chart's hover.

torqueCorrection[] (helisim_rotor.hpp, the main rotor's) is {airspeed kt, what the main rotor's torque is multiplied by}. Each row is solved with
the aircraft in the six-axis trim at that speed, so the torque it reads there is the targets' curve. A row past the curve's last speed
is not written: the last one holds.

Without torqueRows in the targets file there is a row for every speed of the curve. With it, only for the speeds it names, and the last is one
factor from there up, the mean of what the curve needs from there:

    torqueRows = 0 20 40 60

Fewer rows leave a miss between them and past the last. They keep the correction from changing as the aircraft slows in a turn.

groundEffect is how strong the ground is on Cheeseman and Bennett's shape. It is solved so the hover at the targets'
groundEffect height takes that share of the hover's torque out of ground effect:

    groundEffect = 5:0.80     wheel or skid height ft : share of the OGE torque
    hubHeight    = 2.68       the hub over the skids, m: a pack with no helisim_wheels.hpp needs it

flatPitch in the targets file is the torque with the collective down, on the wheels, the ground under it. It is read, not solved: the blades'
drag about no lift sets it (airfoiltable.py --edit), and the correction and the pack's drivetrainDrag move it too.

Run it:  set BMKHS_CONFIG=<pack>\\config\\bmkhs_config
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
SETTLED = 5e-5  # the factors, from one round to the next
SWEEPS_MAX = 12


def hub_over_ground(af, targets):
    """The main hub's height over the bottom of the main wheels, m, or the targets' hubHeight on skids. The pack gives the wheels from the
    model's own origin, and Core takes the bounding center off them (fn_suspensionVariables); the hub is already Core's."""
    if 'hubHeight' in targets['cond']:
        return targets['cond']['hubHeight']
    if not os.path.isfile(os.path.join(E.AH64_CONFIG, 'helisim_wheels.hpp')):
        raise SystemExit('No helisim_wheels.hpp: on skids the targets file needs hubHeight, the hub over the skids, m')
    wheels = [w for w in A._load('helisim_wheels.hpp')['Wheels'].values() if isinstance(w, dict) and 'position' in w]
    return af.bet[0].pos[2] - min(w['position'][2] - af.bc[2] - w['radius'] for w in wheels if not w.get('castors'))


def not_main(af, t, rho):
    """What the gauge reads at a trim that is not the main rotor's, %: the tail rotor's torque and the drivetrain's drag."""
    controls = af.control_outputs(t['cyc'], t['cycLR'], t['pedal'], t['coll'], t['vel'])
    tail = sum(r.settled(controls, t['vel'], [0.0, 0.0, 0.0], rho, af.rpm, af.cg, t['coll'])[3] / r.gearRatio for r in af.bet[1:])
    return 100.0 * (tail / (af.numEngines * af.refTq) + float(E.CFG.get('drivetrainDrag', 0.0)))


def fit_torque(af, targets, gwt, rho, pa, wingsLevelFrom):
    """[(kt, factor, trim, target torque %)] for every speed of the curve, the rig left with the rows set."""
    main = af.bet[0]
    curve = targets['cond']['curve']
    want, last = dict(curve), curve[-1][0]
    named = targets['cond'].get('torqueRows')
    if named and (not isinstance(named, list) or sorted(set(named)) != named or named[-1] >= last or not all(kt in want for kt in named)):
        raise SystemExit('torqueRows: two or more of the curve\'s speeds, going up, the last before %.0f kt' % last)
    factors = dict.fromkeys(named + [last] if named else sorted(want), 1.0)

    def put():
        main.torqueCorrection = [[kt * A.KNOTS_TO_MPS, f] for kt, f in sorted(factors.items())]
    put()
    trims = T.sweep(af, sorted(want), gwt, rho, pa, wingsLevelFrom)
    for _ in range(SWEEPS_MAX):
        need = {}
        for kt in want:
            other = not_main(af, trims[kt], rho)
            need[kt] = main._row(main.torqueCorrection, kt * A.KNOTS_TO_MPS) * (want[kt] - other) / (trims[kt]['tq'] * 100.0 - other)
        new = {kt: need[kt] for kt in factors}
        if named:
            above = [f for kt, f in need.items() if kt >= named[-1]]
            new[named[-1]] = new[last] = sum(above) / len(above)
        moved, factors = max(abs(new[kt] - factors[kt]) for kt in new), new
        put()
        for kt in want:
            trims[kt] = T.solve(af, kt, gwt, rho, pa, {'beta': 0.0} if kt < wingsLevelFrom else {'bank': 0.0}, trims[kt]['x'])
        if moved < SETTLED:
            break
    return [(kt, main._row(main.torqueCorrection, kt * A.KNOTS_TO_MPS), trims[kt], tq) for kt, tq in curve]


def flat_pitch(af, targets, rho):
    """The torque with the collective down and the controls centered, on the ground, %."""
    still = [0.0, 0.0, 0.0]
    up = hub_over_ground(af, targets)
    tq = sum(r.settled((0.0, 0.0, 0.0, 0.0), still, still, rho, af.rpm, af.cg, 0.0, up)[3] / r.gearRatio for r in af.bet)
    return 100.0 * (tq / (af.numEngines * af.refTq) + float(E.CFG.get('drivetrainDrag', 0.0)))


def hover(af, gwt, rho, pa, x, height=None):
    af.hubHeight = height
    t = T.solve(af, 0.0, gwt, rho, pa, {'beta': 0.0}, x)
    af.hubHeight = None
    return t


def fit_ground(af, targets, gwt, rho, pa, x):
    """(strength, the hover in ground effect, the hover out of it, hub height m)"""
    main = af.bet[0]
    feet, share = targets['cond']['groundEffect']
    height = feet * A.FT + hub_over_ground(af, targets)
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
            height, out = feet * A.FT + hub_over_ground(af, targets), hover(af, gwt, rho, pa, x)
            ground, t = main.groundEffect, hover(af, gwt, rho, pa, x, height)
        else:
            ground, t, out, height = fit_ground(af, targets, gwt, rho, pa, x)
        got = t['tq'] / out['tq']
        print('Ground effect: strength %.4f (pack was %.4f). Wheels or skids at %.0f ft, the hub at %.2f m: %.1f%% for %.1f%% out of it, %.3f (%.2f)' % (
            ground, wasGround, feet, height, t['tq'] * 100.0, out['tq'] * 100.0, got, share))
        for ft in (0.0, 10.0, 20.0, 50.0):
            print('   at %2.0f ft: %.3f of it' % (ft, hover(af, gwt, rho, pa, t['x'], ft * A.FT + hub_over_ground(af, targets))['tq'] / out['tq']))
        #Left as solved, so what follows is the pack as it will be
        main.groundEffect = ground
        if abs(got - share) > 0.005:
            bad.append('ground effect: %.3f for %.2f' % (got, share))
    if 'flatPitch' in targets['cond']:
        flat, wantFlat = flat_pitch(af, targets, rho), targets['cond']['flatPitch']
        print('Flat pitch, on the ground: %.1f%% (%.1f)' % (flat, wantFlat))
        if abs(flat - wantFlat) > 0.5:
            bad.append('flat pitch: %.1f%% for %.1f' % (flat, wantFlat))
    if not a.check:
        path = os.path.join(E.AH64_CONFIG, FILE)
        os.makedirs(os.path.dirname(os.path.abspath(a.log)), exist_ok=True)
        n = H.write_table(path, 'torqueCorrection', [[round(v / A.KNOTS_TO_MPS, 6), f] for v, f in main.torqueCorrection], a.log, ('%g', '%.4f'), where=('type', 'main'))
        if ground is not None:
            n += H.write_field(path, 'groundEffect', H.Raw('%.4f' % ground), a.log, ('type', 'main'))
        print('\nPast %.0f kt, the curve\'s last speed, the last factor holds.' % rows[-1][0])
        print('\n%s: torqueCorrection[] and groundEffect (type main) written, %d changed, logged to %s' % (FILE, n, a.log))
    if bad:
        print('\n%d PROBLEM%s:' % (len(bad), '' if len(bad) == 1 else 'S'))
        for line in bad:
            print('  - ' + line)
        sys.exit(1)
