"""The cyclic's lift tables scaled by airspeed, from a known good number to the same rate either way.

pitchLiftCoefTable and rollLiftCoefTable (the main rotor's, helisim_simpleRotor.hpp) are the aircraft's pitch
and roll control power: the cyclic's coefficient by stick (rows) and airspeed (columns). The stick times it is
the blades' lift coefficient change, added to whatever lift the collective has them making, so the aircraft keeps
its control with the collective full down. The same stick has to give the same rate either way, and the two ways
are not alike: the trim stick sits off center, the disc tilts further one way than the other, and the air pushes
back differently nose up and nose down. So each way is solved by itself, on the aircraft flying.

Run it:  set BMKHS_CONFIG=<pack>\\config\\bmkhs_config
         python python/dev/ratefit.py --targets python/dev/fits/<pack>_targets.txt --check
         python python/dev/ratefit.py --targets python/dev/fits/<pack>_targets.txt
         python python/dev/ratefit.py --targets <file> --pitch 100 --roll 110 --stick 0.8

It starts from the pack's own tables. Put a number known to fly in every cell first, never a guess. --check prints
the rates of the pack as written and stops.

From the targets file:
  ratePitch, rateRoll   the rate full travel reaches from level flight, deg/s, both ways at every airspeed
                        (or --pitch / --roll)
  rateStick             the stick that reaches it, 0 to 1: the pilot's input, the share of the travel from the
                        trim to the stop on that side (or --stick). Full stick goes on past it.

How:
1. Three rows: the two stops and the centered stick. Each stop has its own number at every airspeed, and the center
   takes the smaller of the two. The lift is the stick times a coefficient on the line from the center's to the stop's,
   so more stick always makes more lift.
2. Each way at every airspeed column: rateStick's share of the travel goes in at that speed's level trim and the
   aircraft flies on Core's rigid body (sixdof.py), free to move.
3. The stop's cell is scaled until the most it reaches in FLOWN_SECS is the rate (tailfit.solve_rates, the pedals'
   too). All cells are solved together with the whole table in place, trimmed again each time: the stick each speed
   trims at is the result of the tables, not a target.
4. A stop's cell is never under LEAST. One held there still goes past the rate: the disc's tilt gives that much alone.
5. The same stick is flown again with the collective dropped to the floor as it goes in. That is printed and not
   solved: read it beside the rates of the number the fit started from.

Nothing is taken off for what the disc's tilt does. With it taken off, the OH-6A's aft stick at speed came out near
nothing, as the lifting disc did the work, and it had no nose up with the collective down (flown 2026-12-15).

The SAS flies with it, pushing the other way inside its authority. An aircraft with no Sas class has nothing
pushing back.

Printed: the pack as written, the rows to paste into the main rotor, then the same check with them in place - the trim
stick at every speed beside the real one, and the most the aircraft reaches each way at every speed by pilot input,
under power and with the collective dropped.
Full stick is solved and part stick is not: a half that is far from half the rate is a response that comes in late.

These tables move everything else the cyclic touches. After changing them: rotortables.py, then sidefit.py and
tailfit.py, then trim6.py, windtunnel.py and stability.py. See the guide, "Fitting the whole aircraft". One main
rotor only. If this file and the SQF ever disagree, the SQF is right.
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
import engine as E  # noqa: E402 - reads BMKHS_CONFIG at import
import airframe as A  # noqa: E402
import trim6 as T  # noqa: E402
import sixdof as S  # noqa: E402
import tailfit as TF  # noqa: E402

#axis, its table, the real trim stick's column in the targets, and what + and - stick do
AXES = (('pitch', 'pitchLiftCoefTable', 'cycFwd', 'forward', 'aft'), ('roll', 'rollLiftCoefTable', 'cycLeft', 'left', 'right'))
KEYS = (-1.0, 0.0, 1.0)  # the rows: the stops and the centered stick
LEAST = 0.002  # the least a stop's cell may be


def main_rotor(af):
    mains = [r for r in af.rotors if r['type'].lower() == 'main']
    if len(mains) != 1:
        raise SystemExit('ratefit fits one main rotor, this aircraft has %d' % len(mains))
    return mains[0]


# ---------------------------------------------------------------------------------------------
# The fit
# ---------------------------------------------------------------------------------------------

def stops(main):
    """(airspeed columns kt, {(kt, axis, way): the coefficient at that stop}) of the pack's tables."""
    if not all(main.get(ax[1]) for ax in AXES):
        raise SystemExit('ratefit starts from the pack\'s tables: give both a number known to fly in every cell')
    cols = main[AXES[0][1]][0][1:]
    kts = [round(v * A.MPS_TO_KNOTS, 1) for v in cols]
    cells = {(kt, ax, s): E.math_linear_interp(TF.rows_at(main[AXES[ax][1]], v), s)[1] for kt, v in zip(kts, cols) for ax in (0, 1) for s in (-1.0, 1.0)}
    if min(cells.values()) < LEAST:
        raise SystemExit('The fit has to start from %g or more at every stop' % LEAST)
    return kts, cells


def fit(af, targets, rates, stick, gwt, rho, pa, wingsLevelFrom):
    """Per axis, its coefficients by row and airspeed: [{kt, coef}]. rates is (pitch, roll) deg/s at `stick`."""
    main, air = main_rotor(af), (gwt, rho, pa)
    was = {ax[1]: main.get(ax[1]) for ax in AXES}
    kts, cells = stops(main)
    if kts[0] != 0.0:
        raise SystemExit('ratefit needs a 0 kt column')
    top = max(TF.powered(targets))
    fly = [kt for kt, t in T.sweep(af, kts, *air, wingsLevelFrom).items() if t['ok'] and kt <= top]
    if 0.0 not in fly:
        raise SystemExit('The hover does not trim')
    trims = {}

    def table(full):
        """Both axes' columns. One past the power curve, or with no trim, takes the last one flown."""
        ends = [[(kt, full[near, ax, -1.0], full[near, ax, 1.0]) for kt, near in ((kt, max(k for k in fly if k <= kt)) for kt in kts)] for ax in (0, 1)]
        return [[dict(kt=kt, coef=[lo, min(lo, hi), hi]) for kt, lo, hi in cols] for cols in ends]

    def put(full):
        apply(af, table(full))
        trims.update(T.sweep(af, fly, *air, wingsLevelFrom))
        for kt in fly:
            if not trims[kt]['ok']:
                raise SystemExit('%.0f kt stops trimming on the way to the rates' % kt)

    def reached(k):
        """The most rate the stick reaches at (kt, axis, way), that way."""
        kt, ax, s = k
        return -s * flown(af, trims[kt], ax, s * stick, *air)

    try:
        full = TF.solve_rates({k: v for k, v in cells.items() if k[0] in fly}, lambda k: rates[k[1]], put, reached,
                              lambda k: '%.0f kt, %s' % (k[0], AXES[k[1]][3 if k[2] > 0 else 4]), low=lambda k: LEAST)
        return [[dict(c, coef=[round(v, 4) for v in c['coef']]) for c in cols] for cols in table(full)]
    finally:
        main.update(was)


def apply(af, fitted):
    """The fitted rows set in the rig's main rotor, as they are printed."""
    main = main_rotor(af)
    for ax, cols in zip(AXES, fitted):
        main[ax[1]] = [['A/S'] + [c['kt'] * A.KNOTS_TO_MPS for c in cols]] + [[k] + [c['coef'][n] for c in cols] for n, k in enumerate(KEYS)]


# ---------------------------------------------------------------------------------------------
# The check
# ---------------------------------------------------------------------------------------------

def flown(af, t, ax, u, gwt, rho, pa, dropped=False):
    """The most rate (deg/s; + nose up, + roll right) within TF.FLOWN_SECS of the pilot's input u (+ forward, + left) going
    in at the trim t, the aircraft free to fly, everything else held, the SAS in the loop (sixdof). dropped: the
    collective goes to the floor as the stick goes in."""
    ctl = [t['cyc'], t['cycLR']]
    ctl[ax] = A.input_interp(u, ctl[ax])
    hold = dict(t, cyc=ctl[0], cycLR=ctl[1], coll=0.0 if dropped else t['coll'])
    out = S.fly(af, S.from_trim(t, t['kt']), S.held(hold), gwt, rho, pa, TF.FLOWN_SECS, every=0.05)
    return max((o[('pitchRate', 'rollRate')[ax]] for o in out), key=lambda v: -v if u > 0.0 else v)


def report_fit(fitted):
    for ax, cols in zip(AXES, fitted):
        print('\n            %s[] = {\n                         {"A/S", %s}' % (ax[1], ', '.join('%6g' % c['kt'] for c in cols)))
        for n, key in enumerate(KEYS):
            print('                        ,{%5.2f,%s}' % (key, ','.join('%7.4f' % c['coef'][n] for c in cols)))
        print('                        };')


def report_check(af, targets, kts, stick, gwt, rho, pa, wingsLevelFrom):
    trims = T.sweep(af, kts, gwt, rho, pa, wingsLevelFrom)
    print('   kt | fwd stick (real) | left stick (real)')
    for kt in kts:
        t, r0 = trims[kt], targets['rows'].get(kt)
        print('  %3.0f | does not trim' % kt if not t['ok'] else '  %3.0f | %+.3f    (%s) | %+.3f     (%s)' % (
            kt, t['cyc'], T._real(r0, 'cycFwd', '%+.2f'), t['cycLR'], T._real(r0, 'cycLeft', '%+.2f')))
    inputs = sorted({0.25, 0.5, 0.75, stick, 1.0})
    for ax, name in enumerate(AXES):
        for dropped, where in ((False, 'under power'), (True, 'the collective dropped to the floor with the stick')):
            print('%s, %s, the most reached in %.1f s from the trim, %s / %s deg/s, by pilot input:' % (name[0].capitalize(), where, TF.FLOWN_SECS, name[3], name[4]))
            print('   kt | ' + ' | '.join('%9.2f' % u for u in inputs))
            for kt, t in trims.items():
                if t['ok']:
                    print('  %3.0f | ' % kt + ' | '.join('%3.0f / %3.0f' % tuple(abs(flown(af, t, ax, s * u, gwt, rho, pa, dropped)) for s in (1.0, -1.0)) for u in inputs))


def args(ap):
    """The rates and the stick, over the targets file's."""
    ap.add_argument('--pitch', type=float, default=None, help='deg/s; default the targets file\'s ratePitch')
    ap.add_argument('--roll', type=float, default=None, help='deg/s; default rateRoll')
    ap.add_argument('--stick', type=float, default=None, help='the stick that reaches them, 0 to 1; default rateStick')
    return ap


def wanted(a, targets):
    """((pitch, roll) deg/s, stick) from the command line or the targets file."""
    c = targets['cond']
    got = [v if v is not None else c.get(k) for v, k in ((a.pitch, 'ratePitch'), (a.roll, 'rateRoll'), (a.stick, 'rateStick'))]
    for v, k in zip(got, ('ratePitch', 'rateRoll', 'rateStick')):
        if v is None:
            raise SystemExit('The targets file gives no ' + k)
    return tuple(got[:2]), got[2]


def what_if(a, af, targets, gwt, rho, pa):
    """The tables for the command line's rates set in the rig, for the tools that try them before they are in the pack.
    Says which the rig has."""
    if a.pitch is None and a.roll is None and a.stick is None:
        print('Cyclic tables as the pack has them.')
        return
    if not targets:
        raise SystemExit('--pitch, --roll and --stick need --targets')
    want, stick = wanted(a, targets)
    apply(af, fit(af, targets, want, stick, gwt, rho, pa, a.wings_level_from))
    print('Cyclic tables refitted for pitch %.0f and roll %.0f deg/s at %.2f stick.' % (want + (stick,)))


if __name__ == '__main__':
    ap = args(T.args(argparse.ArgumentParser(description=__doc__.split('\n')[0])))
    ap.add_argument('--check', action='store_true', help='the rates of the pack as written, and stop')
    a = ap.parse_args()
    if not a.targets:
        raise SystemExit('ratefit needs --targets: the rates and the stick that reaches them')
    af, targets, gwt, pa, rho = T.setup(a)
    want, stick = wanted(a, targets)
    print('%.0f kg, %.0f ft. %.0f deg/s pitch and %.0f deg/s roll at %.2f stick, SAS authority pitch %.2f, roll %.2f.' % (
        (gwt, pa) + want + (stick,) + S.sas_rows()[1][:2]))
    kts = stops(main_rotor(af))[0]
    print('\nAs written:')
    report_check(af, targets, kts, stick, gwt, rho, pa, a.wings_level_from)
    if a.check:
        raise SystemExit(0)
    fitted = fit(af, targets, want, stick, gwt, rho, pa, a.wings_level_from)
    report_fit(fitted)
    apply(af, fitted)
    print('\nCheck, the new rows in place:')
    report_check(af, targets, kts, stick, gwt, rho, pa, a.wings_level_from)
