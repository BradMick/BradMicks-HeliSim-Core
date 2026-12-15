"""The whole aircraft against every target at once.

The other fitting tools each solve one part of the pack. This one asks the question that comes
before them: with the REAL state imposed at every airspeed - the sideslip, the bank, the pedal,
the power curve's torque - what does the aircraft need to hold it, and where does that leave the
attitude and the stick? Everything on an aircraft is coupled: the cyclic coefficients move the
stick, the stick moves the attitude, the attitude moves the drag and the torque, the torque moves
the tail and the pedal. Change one number against one target and three others move. Here every
target is held together and the answer is read off as a whole.

Run it:  set BMKHS_CONFIG=<pack>\\config\\bmkhs_config
         python python/dev/windtunnel.py --targets python/dev/fits/<pack>_targets.txt
         python python/dev/windtunnel.py --targets <file> --pitchLiftCoef 0.15 --front 1.45

At each airspeed in the targets file that gives sideslip, bank, pedal and torque, all four are
imposed and the six forces and moments plus the torque are balanced for seven unknowns:

    pitch attitude, collective, longitudinal and lateral cyclic   - what the pilot would see
    main lift x     the factor on the main rotor's lift column that carries the weight at that
                    torque. 1.000 = the table as written already does.
    side force      the sideForceCorrection fraction that holds that sideslip and bank
    tail CL         the tail's thrust coefficient at that pedal, the aircraft's mixing added

Printed: each beside the real number or the pack's value now, and the full-throw hover rates. So
one run shows where the aircraft stands on every target, and what-if arguments show where a
change would put it BEFORE anything is refitted:

    --pitchLiftCoef / --rollLiftCoef   the cyclic lift coefficients
    --front                            the fuselage front's drag coefficient at 0 ft

Read it this way. A lift factor away from 1, a side force or tail CL away from the pack's: that
table needs its fit run (rotortables.py, sidefit.py, tailfit.py) - those are free to move. The
attitude and the stick are what is LEFT, the result of everything else: if they miss, no table
fit will fix it, and the lever is a global one - a cyclic coefficient, the front drag, a wing, the
stabilator - tried here first. A target that cannot be reached with every part at believable
values is a limit of the model: record it, do not force it. A factor of two on a wing's lift is
not a fit.

Speeds use the table column nearest them, so put the targets on the tables' columns. Check any
change with stability.py before writing it. If this file and the SQF ever disagree, the SQF is right.
"""
import argparse
import copy
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
import engine as E  # noqa: E402
import airframe as A  # noqa: E402
import trim6 as T  # noqa: E402
import ratefit as R  # noqa: E402
import tailfit as TF  # noqa: E402

NEED = ('sideslip', 'bank', 'pedal', 'torque')


def column(tbl, V):
    """[(row key, value)] of the table column nearest V m/s."""
    hdr = tbl[0][1:]
    j = min(range(len(hdr)), key=lambda i: abs(hdr[i] - V)) + 1
    return [(r[0], r[j]) for r in tbl[1:]]


def solve(af, pack, row, gwt, rho, pa, guess):
    """The real state of a targets row imposed: what the aircraft needs to hold it."""
    main = [r for r in af.rotors if r['type'].lower() == 'main'][0]
    tail = [r for r in af.rotors if r['type'].lower() == 'tail'][0]
    V = row['kt'] * A.KNOTS_TO_MPS
    mL, mD = column(pack['mainL'], V), column(pack['mainD'], V)
    (_, tLl), (_, tLm), (_, tLr) = column(pack['tailL'], V)
    (_, tDl), (_, tDm), (_, tDr) = column(pack['tailD'], V)
    polar = lambda c: tDm + (tDl - tDm) * (c - tLm) / (tLl - tLm) if (c - tLm) * (tLl - tLm) >= 0.0 else tDm + (tDr - tDm) * (c - tLm) / (tLr - tLm)
    W = gwt * E.GRAVITY

    def res(x):
        th, coll, cyc, cycLR, sf, tc, ls = x
        main['liftCoefTable'] = [['A/S', 0.0, 1000.0]] + [[k, v * ls, v * ls] for k, v in mL]
        main['dragCoefTable'] = [['A/S', 0.0, 1000.0]] + [[k, v, v] for k, v in mD]
        main['sideForceCorrection'] = [[0.0, sf], [1000.0, sf]]
        tail['liftCoefTable'] = [['A/S', 0.0, 1000.0]] + [[k, tc, tc] for k in (-1.0, 0.0, 1.0)]
        d = polar(tc)
        tail['dragCoefTable'] = [['A/S', 0.0, 1000.0]] + [[k, d, d] for k in (-1.0, 0.0, 1.0)]
        vel, down = T.level_state(V, th, row['bank'], row['sideslip'])
        F, M, tq = af.forces(vel, cyc, cycLR, row['pedal'], coll, rho, pa, gwt=gwt)
        return [(F[i] + W * down[i]) / W for i in range(3)] + [M[i] / W for i in range(3)] + [tq - row['torque'] / 100.0]

    def pack_cl(th, coll):
        """The pack's tail CL where the rotor sits: the real pedal and the aircraft's mixing."""
        vel = T.level_state(V, th, row['bank'], row['sideslip'])[0]
        k, _ = TF.map_key(tail.get('controlMap'), af.tail_command(row['pedal'], coll, vel))
        return tLm + (tLl - tLm) * (-k) if k < 0 else tLm + (tLr - tLm) * k
    sfNow = E.math_linear_interp(pack['sfc'], V)[1] if pack['sfc'] else 0.0
    x0 = [guess['pitch'], guess['coll'], guess['cyc'], guess['cycLR'], sfNow, pack_cl(guess['pitch'], guess['coll']), 1.0]
    x, r0 = T.newton(res, x0, [1e-3, 1e-5, 1e-5, 1e-5, 1e-5, 1e-5, 1e-5], [4.0, 0.15, 0.15, 0.15, 0.05, 0.15, 0.2], iters=60)
    ok = max(abs(v) for v in r0) < 1e-5 and 0.0 <= x[1] <= 1.0 and all(abs(v) <= 1.0 for v in x[2:4])
    return dict(kt=row['kt'], ok=ok, pitch=x[0], coll=x[1], cyc=x[2], cycLR=x[3], sf=x[4], tailCL=x[5], liftScale=x[6], sfNow=sfNow,
                tailNow=pack_cl(x[0], x[1]))


def run(af, targets, gwt, rho, pa, wingsLevelFrom):
    """{kt: solve()} for every targets row that gives the whole state. The pack's tables are put back after."""
    main = [r for r in af.rotors if r['type'].lower() == 'main'][0]
    tail = [r for r in af.rotors if r['type'].lower() == 'tail'][0]
    pack = dict(mainL=copy.deepcopy(main['liftCoefTable']), mainD=copy.deepcopy(main['dragCoefTable']), tailL=copy.deepcopy(tail['liftCoefTable']),
                tailD=copy.deepcopy(tail['dragCoefTable']), sfc=copy.deepcopy(main.get('sideForceCorrection') or []))
    rows = [r for _, r in sorted(targets['rows'].items()) if all(r.get(k) is not None for k in NEED)]
    base = T.sweep(af, [r['kt'] for r in rows], gwt, rho, pa, wingsLevelFrom)
    out = {}
    for r in rows:
        main['liftCoefTable'], main['dragCoefTable'] = copy.deepcopy(pack['mainL']), copy.deepcopy(pack['mainD'])
        tail['liftCoefTable'], tail['dragCoefTable'] = copy.deepcopy(pack['tailL']), copy.deepcopy(pack['tailD'])
        main['sideForceCorrection'] = copy.deepcopy(pack['sfc'])
        out[r['kt']] = solve(af, pack, r, gwt, rho, pa, base[r['kt']])
    main['liftCoefTable'], main['dragCoefTable'] = pack['mainL'], pack['mainD']
    tail['liftCoefTable'], tail['dragCoefTable'] = pack['tailL'], pack['tailD']
    main['sideForceCorrection'] = pack['sfc']
    return out


if __name__ == '__main__':
    ap = T.args(argparse.ArgumentParser(description=__doc__.split('\n')[0]))
    ap.add_argument('--pitchLiftCoef', type=float, default=None)
    ap.add_argument('--rollLiftCoef', type=float, default=None)
    ap.add_argument('--front', type=float, default=None, help='fuselage front drag coefficient at 0 ft; the altitude rows keep their ratio to it')
    a = ap.parse_args()
    if not a.targets:
        raise SystemExit('windtunnel needs --targets: the real state by airspeed')
    af, targets, gwt, pa, rho = T.setup(a)
    main = [r for r in af.rotors if r['type'].lower() == 'main'][0]
    front = af.fus['fuselageFront']
    if a.pitchLiftCoef is not None:
        main['pitchLiftCoef'] = a.pitchLiftCoef
    if a.rollLiftCoef is not None:
        main['rollLiftCoef'] = a.rollLiftCoef
    if a.front is not None:
        k = a.front / front['dragCoefTable'][0][1]
        front['dragCoefTable'] = [[r[0], r[1] * k] for r in front['dragCoefTable']]
    out = run(af, targets, gwt, rho, pa, a.wings_level_from)
    print('%.0f kg, %.0f ft. pitchLiftCoef %.4f, rollLiftCoef %.4f, front drag %.3f. The real sideslip, bank, pedal and torque imposed.' % (
        gwt, pa, main['pitchLiftCoef'], main['rollLiftCoef'], front['dragCoefTable'][0][1]))
    print('   kt | pitch (real)  | cyc fwd (real)  | cyc left (real) | coll  | main lift x | side force (pack) | tail CL (pack)')
    for kt in sorted(out):
        p, r = out[kt], targets['rows'][kt]
        print('  %3.0f | %+6.2f (%s) | %+.3f (%s)  | %+.3f (%s)  | %.3f |    %.3f    | %+.4f (%+.4f) | %+.4f (%+.4f) %s' % (
            kt, p['pitch'], T._real(r, 'pitch', '%+5.1f'), p['cyc'], T._real(r, 'cycFwd', '%+.2f'), p['cycLR'], T._real(r, 'cycLeft', '%+.2f'),
            p['coll'], p['liftScale'], p['sf'], p['sfNow'], p['tailCL'], p['tailNow'], '' if p['ok'] else 'NO'))
    hover = T.sweep(af, [0.0], gwt, rho, pa, a.wings_level_from)[0.0]
    if hover['ok']:
        rates = [R.full_throw(af, hover, ax, gwt, rho, pa) for ax in (0, 1)]
        c = targets['cond']
        print('Hover full throw, SAS at its limit: pitch %+.0f / %+.0f deg/s (target %s), roll %+.0f / %+.0f (target %s)' % (
            rates[0][0], rates[0][1], c.get('ratePitch', '-'), rates[1][0], rates[1][1], c.get('rateRoll', '-')))
