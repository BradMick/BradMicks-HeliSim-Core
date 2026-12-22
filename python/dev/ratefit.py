"""The cyclic's lift tables scaled by airspeed, from a known good number to the same rate either way.

pitchLiftCoefTable and rollLiftCoefTable (the main rotor's, helisim_simpleRotor.hpp) are the aircraft's pitch
and roll control power: the cyclic's coefficient by stick (rows) and airspeed (columns). The stick times it is
the blades' lift coefficient change, added to whatever lift the collective has them making, so the aircraft keeps
its control with the collective full down. The same stick has to give the same rate either way, and the two ways
are not alike: the trim stick sits off center, the disc tilts further one way than the other, and the air pushes
back differently nose up and nose down. So each way is solved by itself, on the aircraft flying.

Run it:  set BMKHS_CONFIG=<pack>\\config\\bmkhs_config
         python python/dev/ratefit.py --targets python/dev/fits/<pack>_targets.txt --check
         python python/dev/ratefit.py --targets python/dev/fits/<pack>_targets.txt --log <file>
         python python/dev/ratefit.py --targets <file> --pitch 100 --roll 110 --stick 0.8 --log <file>

It starts from the pack's own tables. Put a number known to fly in every cell first, never a guess. --check prints
the rates of the pack as written and stops. Otherwise both tables are written into the main rotor's class in
helisim_simpleRotor.hpp, logged cell by cell (hpp.write_table): the fit, or a fit that runs out of passes its best
pass. A speed that loses its trim is held at the lowest it trims at and the rest are fitted and written, exit 1.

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
3. The stop's cell is scaled until the most it reaches in FLOWN_SECS is within 5% of the rate either way
   (tailfit.solve_rates, the pedals' too). Closer than that it chases a stop whose rate hardly follows its cell. All cells are solved together with the whole table in place, trimmed again each time: the stick each speed
   trims at is the result of the tables, not a target.
4. A stop's cell is never under LEAST. One held there still goes past the rate: the disc's tilt gives that much alone.
5. The same stick is flown again with the collective dropped to the floor as it goes in. That is printed and not
   solved: read it beside the rates of the number the fit started from.

Nothing is taken off for what the disc's tilt does. With it taken off, the OH-6A's aft stick at speed came out near
nothing, as the lifting disc did the work, and it had no nose up with the collective down (flown 2026-12-15).

The SAS flies with it, pushing the other way inside its authority. An aircraft with no Sas class has nothing
pushing back.

Printed: the pack as written; which speeds are solved and why any is left out; every pass, with each stop's cell, the rate
it reached and the trim; the rows written into the main rotor; then the same check with them in place - the trim
stick at every speed beside the real one, and the most the aircraft reaches each way at every speed by pilot input,
under power and with the collective dropped.
A speed the trim search misses is walked from the last pass's trim and cells to this one's. If it trims there the fit goes
on from that, and says so. If not, the aircraft has lost its trim there. It gives the rates at every step of that walk,
the lowest the speed trims at, which control is past its travel or which force or moment is left over, and what more
collective would add there. Those rates are the least for the tables in the rig: a new rotor, side force or tail moves
them. That speed's cells are then held where the walk last trimmed, never lower, and the other speeds go on fitting; the
held speed is listed as a problem after the write, past its rates. Only the pack as written losing a trim stops the fit
with nothing written.
A fit that runs out of passes prints every stop still off, with its rate, target and cell, and the best pass's rows
(the smallest worst miss, every stop counted) and their check. It is marked NOT SETTLED.
The stops the target takes away from are named on the first pass. The check ends on full aft with the collective dropped,
the pack as written beside the new rows, with every speed that lost some marked LESS.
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
import hpp as H  # noqa: E402

#axis, its table, the real trim stick's column in the targets, and what + and - stick do
AXES = (('pitch', 'pitchLiftCoefTable', 'cycFwd', 'forward', 'aft'), ('roll', 'rollLiftCoefTable', 'cycLeft', 'left', 'right'))
KEYS = (-1.0, 0.0, 1.0)  # the rows: the stops and the centered stick
LEAST = 0.002  # the least a stop's cell may be
WAYS = ((0, 1.0), (0, -1.0), (1, 1.0), (1, -1.0))  # axis and stick: forward, aft, left, right
STEPS = 10  # the steps a lost trim is walked to
TRIM_HEAD = ' coll  | fwd stick | left stick | pedal  |  nose  | torque'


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


def trim_line(t):
    return '%6.3f |  %+6.3f   |   %+6.3f   | %+6.3f | %+6.2f | %6.1f%%' % (t['coll'], t['cyc'], t['cycLR'], t['pedal'], t['pitch'], t['tq'] * 100)


def report_pass(n, full, got, trims, rates):
    print('\nPass %d. The rate reached on each stop\'s cell, for %.0f in pitch and %.0f in roll, and the trim it starts from:' % ((n,) + rates))
    print('   kt | ' + ' | '.join('%-13s' % AXES[ax][3 if s > 0 else 4] for ax, s in WAYS) + ' | ' + TRIM_HEAD)
    for kt, t in trims.items():
        print('  %3.0f | ' % kt + ' | '.join('%3.0f on %.4f' % (got[kt, ax, s], full[kt, ax, s]) for ax, s in WAYS) + ' | ' + trim_line(t), flush=True)


def walk(af, kt, before, now, put, gwt, rho, pa, wingsLevelFrom):
    """[(cells, trim)] of kt from the last pass's cells and trim to now's cells, STEPS of the way at a time, each trim started
    from the one before it. It ends on the first that does not trim."""
    out, x = [], before[1][kt]['x']
    for i in range(STEPS + 1):
        cells = {k: v * (now[k] / v) ** (i / STEPS) for k, v in before[0].items()}
        put(cells)
        t = T.solve(af, kt, gwt, rho, pa, {'beta': 0.0} if kt < wingsLevelFrom else {'bank': 0.0}, x)
        out.append((cells, t))
        if not t['ok']:
            break
        x = t['x']
    return out


def four(rates):
    """The four stops' rates by WAYS, in words."""
    return ', '.join('%s %.0f' % (AXES[ax][3 if s > 0 else 4], v) for (ax, s), v in zip(WAYS, rates))


def report_stop(af, kt, n, now, before, steps, start, trims, put, rates, stick, gwt, rho, pa):
    """Says why kt lost its trim on pass n, and the rates it reached on the way there while it still trimmed. before is the
    last pass's (cells, trims, rates), None on the first, and steps the walk from it. start is the trim the fit began with.
    Returns the reason in short: the lowest rates it trims at, what moved from start to there, and what gave out."""
    main = main_rotor(af)
    why, last, lowest = trims[kt]['why'], trims[kt], ''
    print('\n%.0f KT HAS NO TRIM ON PASS %d: %s.' % (kt, n, why))
    if before:
        print('   Its cells, pass %d to pass %d: %s' % (n - 1, n, ', '.join('%s %.4f to %.4f' % (
            AXES[ax][3 if s > 0 else 4], before[0][kt, ax, s], now[kt, ax, s]) for ax, s in WAYS)))
        print('   The trim on the way from the one to the other, and the rates from it, deg/s:\n   of the way | ' + TRIM_HEAD
              + ' | ' + ' | '.join('%-7s' % AXES[ax][3 if s > 0 else 4] for ax, s in WAYS))
        flew = []
        for i, (cells, t) in enumerate(steps):
            put(cells)
            if t['ok']:
                last = t
                flew.append([-s * flown(af, t, ax, s * stick, gwt, rho, pa) for ax, s in WAYS])
            else:
                why = t['why']
            print('      %3.0f%%     | %s%s' % (100.0 * i / STEPS, trim_line(t), ' | ' + ' | '.join('%7.0f' % v for v in flew[-1]) if t['ok'] else '  NO: ' + why), flush=True)
        lowest = 'the lowest it trims at is %s deg/s, for %.0f in pitch and %.0f in roll. ' % ((four(flew[-1]),) + rates)
        if len(flew) > 1:
            lowest += 'It has no trim %.0f%% of the way further on, toward %s (estimated: it cannot be flown). ' % (
                100.0 / STEPS, four([2.0 * b - a for a, b in zip(*flew[-2:])]))
        put(steps[len(flew) - 1][0])
    rows = TF.rows_at(main['liftCoefTable'], kt * A.KNOTS_TO_MPS)
    lift = [sum(f[2] for k, (f, _) in af.forces(last['vel'], last['cyc'], last['cycLR'], last['pedal'], c, rho, pa, parts=True, gwt=gwt)[3].items()
                if k.lower().startswith('main')) for c in (last['coll'], last['coll'] + 0.01)]
    peak = max(rows, key=lambda r: r[1])[0]
    print('   The main rotor at the last of those that trims: %.0f N of lift at %.3f collective, and 0.01 more collective adds %+.0f N.'
          ' Its lift table peaks at %.3f.' % (lift[0], last['coll'], lift[1] - lift[0], peak))
    return lowest + 'From the pack as written to there: forward stick %+.3f to %+.3f, nose %+.1f to %+.1f deg, collective %.3f to %.3f (the lift table peaks at %.3f), torque %.0f to %.0f%%, pedal %+.3f to %+.3f. Then: %s' % (
        start['cyc'], last['cyc'], start['pitch'], last['pitch'], start['coll'], last['coll'], peak, start['tq'] * 100, last['tq'] * 100, start['pedal'], last['pedal'], why)


def fit(af, targets, rates, stick, gwt, rho, pa, wingsLevelFrom, held=None):
    """Per axis, its coefficients by row and airspeed: [{kt, coef}]. rates is (pitch, roll) deg/s at `stick`. held, a dict,
    gets {kt: why} for each speed held at the lowest it trims at."""
    main, air = main_rotor(af), (gwt, rho, pa)
    was = {ax[1]: main.get(ax[1]) for ax in AXES}
    kts, cells = stops(main)
    held = {} if held is None else held
    floor = {k: LEAST for k in cells}  # the least each stop's cell may be; a speed that loses its trim raises its own
    if kts[0] != 0.0:
        raise SystemExit('ratefit needs a 0 kt column')
    top = max(TF.powered(targets))
    start = T.sweep(af, kts, *air, wingsLevelFrom)
    fly = [kt for kt, t in start.items() if t['ok'] and kt <= top]
    if 0.0 not in fly:
        raise SystemExit('The hover does not trim: ' + start[0.0]['why'])
    print('\nThe fit. Solved at %s kt.' % ', '.join('%.0f' % kt for kt in fly))
    for kt in kts:
        if kt not in fly:
            print('   %.0f kt is left out and takes the next slower column: %s.' % (
                kt, 'the targets give no torque there' if kt > top else 'it has no trim, ' + start[kt]['why']))
    trims, got, done = {}, {}, {'n': 0, 'full': None, 'before': None}

    def table(full):
        """Both axes' columns. One past the power curve, or with no trim, takes the last one flown."""
        ends = [[(kt, full[near, ax, -1.0], full[near, ax, 1.0]) for kt, near in ((kt, max(k for k in fly if k <= kt)) for kt in kts)] for ax in (0, 1)]
        return [[dict(kt=kt, coef=[lo, min(lo, hi), hi]) for kt, lo, hi in cols] for cols in ends]

    def put(full):
        if done['n']:
            done['before'] = (done['full'], dict(trims), dict(got))
        done['n'], done['full'] = done['n'] + 1, dict(full)
        got.clear()
        rig = lambda cells: apply(af, table(cells))
        rig(full)
        trims.update(T.sweep(af, fly, *air, wingsLevelFrom))
        lost, steps = [kt for kt in fly if not trims[kt]['ok']], {}
        if lost and done['before']:
            #The search from the slower speed can miss a trim the aircraft has: it is lost only if the walk from the last pass's loses it
            steps = {kt: walk(af, kt, done['before'], done['full'], rig, *air, wingsLevelFrom) for kt in lost}
            for kt in [kt for kt in lost if steps[kt][-1][1]['ok']]:
                print('\n%.0f kt, pass %d: the search from the slower speed missed the trim. Walked from pass %d\'s, it trims, and the fit goes on from that.' % (kt, done['n'], done['n'] - 1))
                trims[kt] = steps[kt][-1][1]
                lost.remove(kt)
            rig(full)
        if lost:
            whys = [report_stop(af, kt, done['n'], done['full'], done['before'], steps.get(kt), start[kt], trims, rig, rates, stick, *air) for kt in lost]
            if not done['before']:
                print('\nSTOPPED, the pack as written loses its trim:')
                for kt, why in zip(lost, whys):
                    print('   %.0f kt: %s.' % (kt, why))
                print('Nothing written to the pack.')
                raise SystemExit(1)
            #Each lost speed is held where the walk last trimmed, its cells no lower from here on; the rest go on fitting
            for kt, why in zip(lost, whys):
                cells_at = steps[kt][max(i for i, (_, t) in enumerate(steps[kt]) if t['ok'])][0]
                for ax, s in WAYS:
                    full[kt, ax, s] = floor[kt, ax, s] = cells_at[kt, ax, s]
                held[kt] = why
                print('\n%.0f kt HELD at the lowest it trims at, its cells %s; the other speeds go on.' % (
                    kt, ', '.join('%s %.4f' % (AXES[ax][3 if s > 0 else 4], full[kt, ax, s]) for ax, s in WAYS)))
            done['full'] = dict(full)
            rig(full)
            trims.update(T.sweep(af, fly, *air, wingsLevelFrom))
            still = [kt for kt in fly if not trims[kt]['ok']]
            if still:
                print('\nSTOPPED: held at the lowest it trims at, %s kt still has no trim. Nothing written to the pack.' % ', '.join('%.0f' % kt for kt in still))
                raise SystemExit(1)

    def reached(k):
        """The most rate the stick reaches at (kt, axis, way), that way."""
        kt, ax, s = k
        got[k] = -s * flown(af, trims[kt], ax, s * stick, *air)
        if len(got) == len(fly) * len(WAYS):
            report_pass(done['n'], done['full'], got, trims, rates)
            over = [k for k, v in got.items() if done['n'] == 1 and v >= rates[k[1]] * (1.0 + TF.RATE_TOL)]
            if over:
                print('The target is under what these stops give now, so the fit takes it off them. Less aft is less with the collective down too:')
                print('   ' + '; '.join('%s %.0f for %.0f' % (name(k), got[k], rates[k[1]]) for k in over))
        return got[k]

    def name(k):
        return '%.0f kt, %s' % (k[0], AXES[k[1]][3 if k[2] > 0 else 4])

    def rounded(full):
        return [[dict(c, coef=[round(v, 4) for v in c['coef']]) for c in cols] for cols in table(full)]

    try:
        return rounded(TF.solve_rates({k: v for k, v in cells.items() if k[0] in fly}, lambda k: rates[k[1]], put, reached, name, low=lambda k: floor[k]))
    except TF.NotSolved as e:
        e.fitted = rounded(e.best)
        raise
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


def rows_of(cols):
    """A fitted axis as its table's rows, header first."""
    return [['A/S'] + [c['kt'] for c in cols]] + [[key] + [c['coef'][n] for c in cols] for n, key in enumerate(KEYS)]


def report_fit(fitted):
    for ax, cols in zip(AXES, fitted):
        print('\n' + H.paste(ax[1], rows_of(cols), ('%.2f', '%.4f')))


def write(fitted, log):
    """Both tables into the main rotor's class in the pack, logged. {table: cells changed}."""
    path = os.path.join(E.AH64_CONFIG, 'helisim_simpleRotor.hpp')
    return {ax[1]: H.write_table(path, ax[1], rows_of(cols), log, ('%.2f', '%.4f'), where=('type', 'main'))
            for ax, cols in zip(AXES, fitted)}


def report_check(af, targets, kts, stick, gwt, rho, pa, wingsLevelFrom):
    """Prints the trim stick and the rates by pilot input. Returns {kt: full aft with the collective dropped, deg/s}."""
    trims, aft = T.sweep(af, kts, gwt, rho, pa, wingsLevelFrom), {}
    print('   kt | fwd stick (real) | left stick (real)')
    for kt in kts:
        t, r0 = trims[kt], targets['rows'].get(kt)
        print('  %3.0f | does not trim: %s' % (kt, t['why']) if not t['ok'] else '  %3.0f | %+.3f    (%s) | %+.3f     (%s)' % (
            kt, t['cyc'], T._real(r0, 'cycFwd', '%+.2f'), t['cycLR'], T._real(r0, 'cycLeft', '%+.2f')))
    inputs = sorted({0.25, 0.5, 0.75, stick, 1.0})
    for ax, name in enumerate(AXES):
        for dropped, where in ((False, 'under power'), (True, 'the collective dropped to the floor with the stick')):
            print('%s, %s, the most reached in %.1f s from the trim, %s / %s deg/s, by pilot input:' % (name[0].capitalize(), where, TF.FLOWN_SECS, name[3], name[4]))
            print('   kt | ' + ' | '.join('%9.2f' % u for u in inputs))
            for kt, t in trims.items():
                if t['ok']:
                    row = [tuple(abs(flown(af, t, ax, s * u, gwt, rho, pa, dropped)) for s in (1.0, -1.0)) for u in inputs]
                    print('  %3.0f | ' % kt + ' | '.join('%3.0f / %3.0f' % r for r in row))
                    if ax == 0 and dropped:
                        aft[kt] = row[-1][1]
    return aft


def report_aft(was, now):
    """Full aft with the collective down, the pack as written against the new rows."""
    print('\nFull aft with the collective dropped, deg/s, as written to now:')
    for kt in was:
        print('  %3.0f | ' % kt + ('%3.0f to %3.0f%s' % (was[kt], now[kt], '   LESS' if now[kt] < was[kt] * (1.0 - TF.RATE_TOL) else '') if kt in now else '%3.0f, and no trim now' % was[kt]))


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
    ap.add_argument('--log', help='the file every write to the pack is logged to; needed unless --check')
    a = ap.parse_args()
    if not a.targets:
        raise SystemExit('ratefit needs --targets: the rates and the stick that reaches them')
    if not a.check and not a.log:
        raise SystemExit('ratefit writes the pack: give --log, the file every write is logged to')
    af, targets, gwt, pa, rho = T.setup(a)
    want, stick = wanted(a, targets)
    print('%.0f kg, %.0f ft. %.0f deg/s pitch and %.0f deg/s roll at %.2f stick, SAS authority pitch %.2f, roll %.2f.' % (
        (gwt, pa) + want + (stick,) + S.sas_rows()[1][:2]))
    kts = stops(main_rotor(af))[0]
    print('\nAs written:')
    was = report_check(af, targets, kts, stick, gwt, rho, pa, a.wings_level_from)
    if a.check:
        raise SystemExit(0)
    stopped, held = None, {}
    try:
        fitted = fit(af, targets, want, stick, gwt, rho, pa, a.wings_level_from, held)
    except TF.NotSolved as e:
        fitted, stopped = e.fitted, e
        print('\n%s\n\nNOT SETTLED: the best pass\'s rows.' % stopped)
    report_fit(fitted)
    for key, n in write(fitted, a.log).items():
        print('helisim_simpleRotor.hpp: %s[] (type main) written, %d cell%s changed, logged to %s' % (key, n, '' if n == 1 else 's', a.log))
    apply(af, fitted)
    print('\nCheck, %s in place:' % ('the best pass\'s rows' if stopped else 'the new rows'))
    report_aft(was, report_check(af, targets, kts, stick, gwt, rho, pa, a.wings_level_from))
    if held:
        print('\n%d PROBLEM%s - written as reached:' % (len(held), '' if len(held) == 1 else 'S'))
        for kt, why in sorted(held.items()):
            print('  - %.0f kt held at the lowest it trims at, past the rates: %s' % (kt, why))
    if stopped or held:
        raise SystemExit(1)
