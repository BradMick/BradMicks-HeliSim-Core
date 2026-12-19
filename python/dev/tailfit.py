"""The tail rotor's three rows: full left, zero pedal and full right.

Full pedal turns the aircraft at the rate asked for, the same either way, at every airspeed. With speed the nose
fights the pedal, so the same push turns the aircraft less and less: each stop is solved at every airspeed on Core's
rigid body, the torque in it. Zero pedal puts level flight at the pedal a pilot expects.

Run it:  set BMKHS_CONFIG=<pack>\\config\\bmkhs_config
         python python/dev/tailfit.py --targets python/dev/fits/<pack>_targets.txt --log <file>
         python python/dev/tailfit.py --targets <file> --check    nothing fitted: the check on the pack as written

From the targets file:
  yawRate       the yaw rate full pedal against the torque still gives 1 s after it goes in, deg/s, hot
                and heavy: 4,000 ft, 35 C, at the heaviest weight the aircraft hovers there out of ground
                effect. That side and that day are the worst the hover has. It is also the most full pedal
                reaches, the same both ways, at every airspeed past the hover in the targets' own air.
  pedal         by airspeed, the expected pedal: where the aircraft's flight test has it in level flight, on the
                straight line between the speeds given. No hover pedal: HOVER_PEDAL. None past it: CRUISE_PEDAL.

How:
1. Zero pedal, at each airspeed: where the straight line from the stop on the expected pedal's side, through the
   trim's coefficient at the expected pedal, crosses 0. It has to fall between the two stops.
2. The coefficient the tail needs to trim each airspeed column (trim6: no sideslip in the hover, wings level in
   forward flight). It balances the torque and the sideslip, and does not depend on where the pedal is.
3. The heaviest hot hover: the most torque the engine holds there (engine.py) inside the pack's
   tqLimits[] and tgtLimits[] - the first row of each that allows less than a minute past it - and the
   heaviest weight that hovers on it, up to maxGrossMass.
4. Full pedal against the torque: the coefficient that gives yawRate from that hover. Full pedal the other way, in
   the hover: on the straight line from it through the hover's trim, carried to the other stop - reverse thrust,
   faster than yawRate.
5. The other airspeeds, as ratefit.py solves the cyclic (solve_rates): full pedal goes in at that speed's trim and
   the aircraft flies, free to move. The stop's yaw moment is scaled from the pack's own until the most rate it
   reaches in FLOWN_SECS is yawRate. Columns past the fastest speed the targets give torque for take the last one's
   moment. The hover is gone over again with them in place, until neither moves.
6. Drag follows lift along the column's existing lift-to-drag line, carried on past its ends and never
   under its lowest, so the power the tail takes at a given thrust is what it was.

The rows are keyed on the pedal with the aircraft's mixing added, and carry the whole shape: the tail rotor takes no
controlMap[].

Printed: the hot hover, the fit per column, the rows - written into the tail rotor's class in helisim_simpleRotor.hpp
on every run, logged cell by cell (hpp.write_table), the best pass when the rates are not reached - then the check with
those rows in place - zero pedal on the ground, where every trim's pedal lands, the hover each way by pilot input, full pedal
hot and heavy, and the most yaw rate each way at every airspeed by pilot input. Rates that are not reached
print every speed and pedal still off and the best pass. A yawPowerPerInch with pedalInchesLeft and pedalInchesRight
in the targets file is the real aircraft's, from flight data: nothing is fitted to it, the rig's is printed beside it.

Run sidefit.py first: the sideslip decides how much the fin carries, and so the thrust the tail needs.
If this file and the SQF ever disagree, the SQF is right.
"""
import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
import engine as E  # noqa: E402 - reads BMKHS_CONFIG at import
import airframe as A  # noqa: E402
import trim6 as T  # noqa: E402
import sixdof as S  # noqa: E402
import hpp as H  # noqa: E402

HOT_PA, HOT_FAT = 4000.0, 35.0  # ft, C - 95 F, the Army's hot day
HELD_SECS = 60  # an engine limit that allows less than this past it is the most the pilot holds
CL_SPAN = 2.0  # the tail's lift coefficient at the trim's full "pedal" while it is the unknown
FLOWN_SECS = 1.5  # how long an input is held for the most rate it reaches
HOVER_PEDAL = 0.60  # the expected pedal without a flight test: against the torque in the hover, 0.4 (40%) left to the stop,
CRUISE_PEDAL = 0.30  # and with it at CRUISE_KTS
CRUISE_KTS = (60.0, 100.0)
RATE_TOL = 0.05  # how far off its rate counts as solved, a share of that rate: the cyclic's and the pedals'
PASSES = 60  # the most solve_rates goes over the table
LEAST_PUSH = 1.0  # Nm, the least a stop's push over the trim may be: past the rate there, nothing is left to take off
LB_TO_KG = 0.45359237


def tail_rotor(af):
    return [r for r in af.rotors if r['type'].lower() == 'tail'][0]


def rows_at(tbl, V):
    """[[row key, value]] of a rotor table at V m/s."""
    cols, rows = E.math_build_interp_grid(tbl)
    return [[r[0], E.math_linear_interp([[k, r[i + 1]] for i, k in enumerate(cols)], V)[1]] for r in rows]


def polar(lift, drag):
    """The drag coefficient by lift coefficient along one column's rows ([[key, value]]), carried on past its
    ends and never under its lowest."""
    pts = sorted({cl: E.math_linear_interp(drag, k)[1] for k, cl in lift}.items())
    low = min(d for _, d in pts)

    def at(cl):
        if len(pts) == 1:
            return low
        i = next((n for n, p in enumerate(pts) if p[0] > cl), len(pts) - 1) or 1
        (c0, d0), (c1, d1) = pts[i - 1], pts[i]
        return max(d0 + (d1 - d0) * (cl - c0) / (c1 - c0), low)
    return at


class FreeTail:
    """The airframe with the tail rotor's lift coefficient unknown: a trim6 trim solves the coefficient, over CL_SPAN,
    in place of the pedal. pedalAt(kt) is the pilot's pedal, which only the aircraft's mixing reads."""

    def __init__(self, af, pedalAt):
        self.af, self.pedalAt, self.tail = af, pedalAt, tail_rotor(af)

    def forces(self, vel, cyc, cycLR, x, coll, rho, pa, parts=False, gwt=None):
        V, cl = math.sqrt(sum(v * v for v in vel)), x * CL_SPAN
        lift, drag = self.tail['liftCoefTable'], self.tail['dragCoefTable']
        cd = polar(rows_at(lift, V), rows_at(drag, V))(cl)
        try:
            self.tail['liftCoefTable'] = [['A/S', 0.0, 1000.0], [-1.0, cl, cl], [1.0, cl, cl]]
            self.tail['dragCoefTable'] = [['A/S', 0.0, 1000.0], [-1.0, cd, cd], [1.0, cd, cd]]
            return self.af.forces(vel, cyc, cycLR, self.pedalAt(V * A.MPS_TO_KNOTS), coll, rho, pa, parts=parts, gwt=gwt)
        finally:
            self.tail['liftCoefTable'], self.tail['dragCoefTable'] = lift, drag

    def read(self, t, gwt, rho, pa):
        """A solved trim with the coefficient read out: cl, perCL (the yaw moment a unit of it makes, Nm), the
        pedal, and mix - what the aircraft's mixing adds to it at the tail rotor."""
        h = 1e-4
        yaw = lambda x: self.forces(t['vel'], t['cyc'], t['cycLR'], x, t['coll'], rho, pa, gwt=gwt)[1][2]
        pedal = self.pedalAt(t['kt'])
        return dict(t, cl=t['pedal'] * CL_SPAN, perCL=(yaw(t['pedal'] + h) - yaw(t['pedal'] - h)) / (2.0 * h * CL_SPAN),
                    pedal=pedal, mix=self.af.control_outputs(0.0, 0.0, 0.0, t['coll'], t['vel'], mixPedal=pedal)[2])


def yaw_flown(af, t, pedal, gwt, rho, pa):
    """(yaw rate deg/s, degrees turned), + nose right, 1 s after the pedal goes from the hover trim t to `pedal`,
    the cyclic and collective held, the SAS in the loop (sixdof.held)."""
    o = S.fly(af, S.from_trim(t, 0.0), S.held(dict(t, pedal=pedal)), gwt, rho, pa, 1.0, every=1.0)
    return o[-1]['yawRate'], o[-1]['hdg'] - o[0]['hdg']


def yaw_most(af, t, pedal, gwt, rho, pa):
    """The most yaw rate (deg/s, + nose right) the way the pedal goes, within FLOWN_SECS of it going from the trim t
    to `pedal`, everything else held, the aircraft free to fly, the SAS in the loop (sixdof.held)."""
    o = S.fly(af, S.from_trim(t, t['kt']), S.held(dict(t, pedal=pedal)), gwt, rho, pa, FLOWN_SECS, every=0.05)
    return max((v['yawRate'] for v in o), key=lambda v: v if pedal > t['pedal'] else -v)


class NotSolved(SystemExit):
    """The rates are not reached. best is the pass with the smallest worst miss, every key counted, the smaller total on a tie."""

    def __init__(self, why, best):
        super().__init__(why)
        self.best = best


def solve_rates(full, want, put, reached, name, low=lambda k: 0.0, unit='%.4f'):
    """full, {key: what full travel makes there}, scaled until the aircraft reaches want(key) deg/s at every key.
    put(full) sets the whole table in the rig, reached(key) flies it there, name(key) says where that is. low(key) is
    the least full[key] may be: one held there may go past the rate. Within RATE_TOL of want(key) is solved. unit prints one of full. Every pass prints its worst
    miss; not solved in PASSES, it raises NotSolved with every key still off."""
    full, power, stepped, last, passes = dict(full), {k: 1.0 for k in full}, {}, {}, []

    def misses(n):
        """(the worst miss, the total, {key: miss}) of pass n, every key counted."""
        miss = {k: v - want(k) for k, v in passes[n][1].items()}
        return max(abs(v) for v in miss.values()), sum(abs(v) for v in miss.values()), miss

    def off_lines(n):
        """The keys of pass n that are RATE_TOL of the rate or more off, the worst first."""
        cells, got = passes[n]
        out = []
        for k, v in sorted(misses(n)[2].items(), key=lambda kv: -abs(kv[1])):
            if abs(v) >= RATE_TOL * want(k):
                before = [p[1][k] for p in passes[max(n - 4, 0):n]]
                out.append('   %s: %.0f deg/s for %.0f, %+.0f, on %s%s%s' % (
                    name(k), got[k], want(k), v, unit % cells[k], ', the least it may be' if cells[k] <= low(k) else '',
                    '. The passes before it: %s' % ', '.join('%.0f' % b for b in before) if before else ''))
        return out

    for n in range(PASSES):
        put(full)
        got = {k: max(reached(k), 1.0) for k in full}
        off = {k: 0.0 if v > want(k) and full[k] <= low(k) else v - want(k) for k, v in got.items()}
        passes.append((dict(full), got))
        worst, total, miss = misses(n)
        print('Pass %d: the worst miss is %+.0f deg/s at %s, %.0f in all.' % (
            (n + 1,) + next((v, name(k)) for k, v in miss.items() if abs(v) == worst) + (total,)), flush=True)
        if all(abs(v) < RATE_TOL * want(k) for k, v in off.items()):
            if off_lines(n):
                print('Solved on pass %d, but past the rate with nothing left to take off:\n%s' % (n + 1, '\n'.join(off_lines(n))))
            return full
        for k, v in got.items():
            if abs(stepped.get(k, 0.0)) > 0.01:
                power[k] = E.clamp(math.log(v / last[k]) / stepped[k], 0.7, 10.0)  # how steeply the rate follows full[k]
            new = max(full[k] * math.exp(E.clamp(math.log(want(k) / v) / power[k], -0.4, 0.4)), low(k))
            stepped[k], full[k] = math.log(new / full[k]), new
        last = got
    best = min(range(PASSES), key=lambda n: misses(n)[:2])
    raise NotSolved('THE RATES ARE NOT SOLVED in %d passes. Still off on the last one:\n%s\nThe best is pass %d, its worst miss %.0f deg/s and %.0f in all. Off on it:\n%s' % (
        PASSES, '\n'.join(off_lines(PASSES - 1)), best + 1, misses(best)[0], misses(best)[1], '\n'.join(off_lines(best)) or '   nothing'), passes[best][0])


def powered(targets):
    """The speeds the targets give torque for."""
    kts = [kt for kt, r in targets['rows'].items() if r.get('torque') is not None]
    if not kts:
        raise SystemExit('The targets file gives no torque')
    return kts


# ---------------------------------------------------------------------------------------------
# The heaviest hot hover
# ---------------------------------------------------------------------------------------------

def held_limit(rows):
    """The most an engine limit ({value, seconds allowed past it, ...}) lets the pilot hold."""
    return next((r[0] for r in rows if r[1] < HELD_SECS), rows[-1][0])


def hot_torque():
    """(torque, TGT) the engine holds at HOT_PA and HOT_FAT, inside the pack's limits."""
    e = E.CFG['Engines']['Engine01']
    p = E.max_power(HOT_PA, HOT_FAT, tqMax=held_limit(e['tqLimits']), tgtMax=held_limit(e['tgtLimits']))
    if p is None:
        raise SystemExit('The engine holds no collective at %.0f ft, %.0f C inside the pack\'s limits' % (HOT_PA, HOT_FAT))
    return p[0], p[1]


def heaviest_hover(free, tqMax, rho, pa):
    """(trim, kg, what stops it) at the heaviest weight that hovers inside tqMax, up to maxGrossMass."""
    top = A._load('helisim_mass.hpp')['maxGrossMass']
    good, why, x, w, step = None, 'maxGrossMass', [0.0, -2.0, 0.0, 0.6, 0.0, 0.0, 0.0], 0.5 * top, 0.05 * top
    while step > 0.1:
        t = T.solve(free, 0.0, w, rho, pa, {'beta': 0.0}, x)
        if t['ok'] and t['tq'] <= tqMax:
            good, x = (t, w), t['x']
            if w >= top:
                return t, w, 'maxGrossMass'
            w = min(w + step, top)
            continue
        if good is None:
            raise SystemExit('%.0f kg does not hover at %.0f ft, %.0f C: %s' % (
                w, HOT_PA, HOT_FAT, t['why'] or 'it takes %.1f%% torque and the engine holds %.1f%%' % (t['tq'] * 100, tqMax * 100)))
        why, step = 'torque available' if t['ok'] else 'the main rotor\'s lift', 0.5 * step
        w = min(good[1] + step, top)
    return good[0], good[1], why


# ---------------------------------------------------------------------------------------------
# The fit
# ---------------------------------------------------------------------------------------------

def flat_pitch(af, pedal, gwt, rho, pa):
    """(the yaw moment left over, the tail rotor's share of it), Nm, + nose left, on the ground: 0 kt, the collective full
    down, the cyclic centered, the rotor at operating speed."""
    _, M, _, parts = af.forces([0.0, 0.0, 0.0], 0.0, 0.0, pedal, 0.0, rho, pa, parts=True, gwt=gwt)
    return M[2], parts[tail_rotor(af)['type'] + ' rotor'][1][2]


def expected_pedal(targets, side):
    """[[kt, pedal]]: the targets' pedal by airspeed. side is the pedal against the torque, -1 left or +1 right."""
    given = [[kt, r['pedal']] for kt, r in sorted(targets['rows'].items()) if r.get('pedal') is not None]
    if not given or given[0][0] > 0.0:
        given = [[0.0, side * HOVER_PEDAL]] + given
    if len(given) == 1:
        given += [[kt, -side * CRUISE_PEDAL] for kt in CRUISE_KTS]
    return given


def solve_one(f, x, what):
    """x for which f(x), a share of yawRate, is 0: trim6's Newton on one unknown."""
    y, r = T.newton(lambda v: [f(v[0])], [x], [1e-4], [0.3], tol=1e-4, iters=40)
    if abs(r[0]) >= 1e-4:
        raise SystemExit('%s is not solved: still %+.2f%% of yawRate off on a lift coefficient of %.4f, from %.4f' % (what, r[0] * 100, y[0], x))
    return y[0]


def fit(af, targets, gwt, rho, pa, wingsLevelFrom):
    """(keys, columns, hot, stopped): the rows' keys; per airspeed column its kt, trim, and lift and drag by row; the
    heaviest hot hover; and the NotSolved when the rates were not reached (the columns are then its best pass), else
    None. The tail's controlMap is taken out of the rig."""
    want, side, tail = targets['cond']['yawRate'], T.torque_side(af), tail_rotor(af)
    lift0, drag0 = tail['liftCoefTable'], tail['dragCoefTable']
    was = dict(tail)
    cols = lift0[0][1:]
    kts = [round(v * A.MPS_TO_KNOTS, 1) for v in cols]
    if kts[0] != 0.0:
        raise SystemExit('tailfit needs a 0 kt column in the tail rotor\'s tables. The first is %.0f kt' % kts[0])
    expected = expected_pedal(targets, side)
    tail['controlMap'] = []
    free = FreeTail(af, lambda kt: E.math_linear_interp(expected, kt)[1])
    trims = T.sweep(free, kts, gwt, rho, pa, wingsLevelFrom)
    if not trims[0.0]['ok']:
        raise SystemExit('The hover does not trim: %s. The pedal here stands for the tail\'s lift coefficient over %g' % (trims[0.0]['why'], CL_SPAN))
    trims = {kt: free.read(t, gwt, rho, pa) if t['ok'] else t for kt, t in trims.items()}
    hover = trims[0.0]

    rhoHot = A.density(HOT_PA, HOT_FAT)
    tqMax, tgt = hot_torque()
    t, w, why = heaviest_hover(free, tqMax, rhoHot, HOT_PA)
    hot = dict(trim=free.read(t, w, rhoHot, HOT_PA), gwt=w, rho=rhoHot, tqMax=tqMax, tgt=tgt, why=why)

    keys = [-1.0, 0.0, 1.0]
    old = [E.simple_rotor_table_key(was, k) for k in keys]
    now = [(rows_at(lift0, col), rows_at(drag0, col)) for col in cols]
    fly = [kt for kt in kts if trims[kt]['ok'] and 0.0 < kt <= max(powered(targets))]

    def stop_key(t, s):
        """Where the rotor sits with the pilot's pedal at s, the mixing added."""
        return E.clamp(s + t['mix'], -1.0, 1.0)

    def column(t, at):
        """The three rows that give the coefficients at[-1.0] and at[1.0] with the pilot's pedal on its stops, and the
        trim's at the expected pedal."""
        sits = stop_key(t, t['pedal'])
        s = math.copysign(1.0, sits)
        zero = at[s] + (t['cl'] - at[s]) * stop_key(t, s) / (stop_key(t, s) - sits)
        end = {s: zero + (at[s] - zero) * s / stop_key(t, s) for s in (-1.0, 1.0)}
        return [end[-1.0], zero, end[1.0]]

    def moment(t, cl, s):
        """The yaw moment, Nm toward side s, that the coefficient cl makes over the trim's."""
        return -s * (cl - t['cl']) * t['perCL']

    def table(ends, full):
        """Every column, from the hover's coefficients at its stops, `ends`, and the moment each stop makes by (kt, way). With
        no full yet, the hover's moment: a first try."""
        out = []
        for kt, (lift, drag) in zip(kts, now):
            t = trims[kt]
            if not t['ok']:
                cl, cd = [E.math_linear_interp(lift, k)[1] for k in old], [E.math_linear_interp(drag, k)[1] for k in old]
            else:
                push = lambda s: full[min(kt, fly[-1]), s] if full else moment(hover, ends[s], s)
                cl = column(t, ends if kt == 0.0 else {s: t['cl'] - s * push(s) / t['perCL'] for s in (-1.0, 1.0)})
                cd = [polar(lift, drag)(v) for v in cl]
            out.append(dict(kt=kt, trim=t, lift=cl, drag=cd))
        return out

    def with_torque(against):
        """Full pedal with the torque in the hover: on the straight line from the stop against it through the hover's
        trim, carried to the other stop. Reverse thrust, so it turns faster than yawRate."""
        a, sits = stop_key(hover, side), stop_key(hover, hover['pedal'])
        return hover['cl'] + (hover['cl'] - against) * (stop_key(hover, -side) - sits) / (sits - a)

    def hover_ends(full, start):
        """The hover's coefficients at its stops with the other columns at `full`, from the last go round's, or None. The
        whole table is in the rig: the aircraft drifts off the hover as it turns, into the next column."""
        put = lambda against: apply(af, keys, table({side: against, -side: with_torque(against)}, full))
        first = start[side] if start else hot['trim']['cl'] - side * math.radians(want) * S.inertia()[0][2][2] / hot['trim']['perCL']

        #Full pedal against the torque, hot and heavy
        def short(v):
            put(v)
            return side * yaw_flown(af, hot['trim'], side, w, rhoHot, HOT_PA)[0] / want - 1.0
        against = solve_one(short, first, 'Full pedal against the torque')
        return {side: against, -side: with_torque(against)}

    def reached(k):
        """The most yaw rate full pedal reaches at (kt, way), that way."""
        return k[1] * yaw_most(af, trims[k[0]], k[1], gwt, rho, pa)

    #The hover, then every other airspeed both ways, until the hover stays where it was
    full, ends, stopped = {}, hover_ends({}, None), None
    for again in range(10):
        if not full:
            #From the pack's own stops, or the hover's moment where the pack's push the wrong way
            pack = {(kt, s): moment(trims[kt], E.math_linear_interp(now[kts.index(kt)][0], E.simple_rotor_table_key(was, stop_key(trims[kt], s)))[1], s)
                    for kt in fly for s in (-1.0, 1.0)}
            full = {k: v if v > 0.0 else moment(hover, ends[k[1]], k[1]) for k, v in pack.items()}
        print('The other airspeeds, round %d:' % (again + 1))
        try:
            full = solve_rates(full, lambda k: want, lambda f: apply(af, keys, table(ends, f)), reached,
                               lambda k: '%.0f kt, full %s pedal' % (k[0], 'right' if k[1] > 0.0 else 'left'),
                               low=lambda k: LEAST_PUSH, unit='%.0f Nm')
        except NotSolved as e:
            #The best pass, on this round's hover
            full, stopped = e.best, e
            break
        last, ends = ends, hover_ends(full, ends)
        moved = {s: abs(ends[s] - last[s]) for s in ends}
        if max(moved.values()) < 1e-4:
            break
    else:
        raise SystemExit('The hover and the other airspeeds do not settle in 10 rounds. The hover\'s stops still move by %.5f left, %.5f right' % (moved[-1.0], moved[1.0]))
    columns = [dict(c, lift=[round(v, 4) for v in c['lift']], drag=[round(v, 4) for v in c['drag']]) for c in table(ends, full)]
    tail['liftCoefTable'], tail['dragCoefTable'] = lift0, drag0
    off = ['   %.0f kt: full left %.4f, zero %.4f, full right %.4f, the trim %.4f at %+.3f pedal' % ((c['kt'],) + tuple(c['lift']) + (c['trim']['cl'], c['trim']['pedal']))
           for c in columns if c['trim']['ok'] and (c['lift'][1] - c['lift'][0]) * (c['lift'][2] - c['lift'][1]) <= 0.0]
    if off:
        raise SystemExit('Zero pedal does not fall between the stops, so part of the pedal would turn the aircraft the wrong way. The expected pedal is too close to a stop for the rate there:\n' + '\n'.join(off))
    return keys, columns, hot, stopped


def apply(af, keys, columns):
    """The fitted rows set in the rig's tail rotor, as they are printed."""
    tail = tail_rotor(af)
    hdr = [tail['liftCoefTable'][0]]
    tail['liftCoefTable'] = hdr + [[k] + [c['lift'][n] for c in columns] for n, k in enumerate(keys)]
    tail['dragCoefTable'] = hdr + [[k] + [c['drag'][n] for c in columns] for n, k in enumerate(keys)]


# ---------------------------------------------------------------------------------------------
# Reports
# ---------------------------------------------------------------------------------------------

def report_fit(af, keys, columns, hot, gwt, pa, hadMap):
    t = hot['trim']
    print('Hot and heavy: %.0f ft, %.0f C. The engine holds %.1f%% torque (TGT %.0f C); the heaviest hover is %.0f kg (%.0f lb) at %.1f%%, stopped by %s.' % (
        HOT_PA, HOT_FAT, hot['tqMax'] * 100, hot['tgt'], hot['gwt'], hot['gwt'] / LB_TO_KG, t['tq'] * 100, hot['why']))
    print('%.0f kg, %.0f ft. Per tail column: the lift coefficient the trim needs, and at each stop.' % (gwt, pa))
    print('   kt | CL at trim | yaw per CL kNm | full left  full right | the push each makes, kNm')
    for c in columns:
        t = c['trim']
        if not t['ok']:
            print('  %3.0f | does not trim, the column is left as it is: %s' % (c['kt'], t['why']))
            continue
        print('  %3.0f |  %+.4f   |     %6.1f     |  %+.4f    %+.4f   | %.2f / %.2f' % ((c['kt'], t['cl'], t['perCL'] / 1e3, c['lift'][0], c['lift'][-1])
              + tuple(abs((c['lift'][n] - t['cl']) * t['perCL']) / 1e3 for n in (0, -1))))
    if hadMap:
        print('\nThese rows take no controlMap[]: take it out of the tail rotor.')
    for name, idx in (('liftCoefTable', 'lift'), ('dragCoefTable', 'drag')):
        print('\n' + H.paste(name, rows_of(af, keys, columns, idx), ('%.2f', '%.4f')))


def rows_of(af, keys, columns, idx):
    """The tail's table, 'lift' or 'drag', as written: the pack's own column keys, then a row per key."""
    hdr = ['A/S'] + [H.Raw(A.kt_key(v)) for v in tail_rotor(af)['liftCoefTable'][0][1:]]
    return [hdr] + [[key] + [c[idx][n] for c in columns] for n, key in enumerate(keys)]


def write(af, keys, columns, log):
    """Both tables into the tail rotor's class in the pack, logged. {table: cells changed}."""
    path = os.path.join(E.AH64_CONFIG, 'helisim_simpleRotor.hpp')
    return {name: H.write_table(path, name, rows_of(af, keys, columns, idx), log, ('%.2f', '%.4f'), where=('type', 'tail'))
            for name, idx in (('liftCoefTable', 'lift'), ('dragCoefTable', 'drag'))}


def report_flat_pitch(af, gwt, rho, pa):
    """What zero pedal leaves of the fly torque on the ground. Nothing is fitted to it."""
    left, tail = flat_pitch(af, 0.0, gwt, rho, pa)
    print('On the ground, the collective full down, the rotor at operating speed, %.0f kg, zero pedal: the main rotor %.2f kNm, the tail %.2f, %+.3f left over, + nose left.' % (
        gwt, (left - tail) / 1e3, tail / 1e3, left / 1e3))


def report_hover(af, t, targets, gwt, rho, pa):
    """The hover each way by pilot input: the input is the share of the travel from the trim to the stop."""
    izz, tail = S.inertia()[0][2][2], tail_rotor(af)
    p0 = t['pedal']

    def at(p):
        """(yaw moment Nm, tail thrust N) with the pedal at p and the trim's other controls."""
        _, M, _, parts = af.forces([0.0, 0.0, 0.0], t['cyc'], t['cycLR'], p, t['coll'], rho, pa, parts=True, gwt=gwt)
        return M[2], math.sqrt(sum(v * v for v in parts[tail['type'] + ' rotor'][0]))
    n0, f0 = at(p0)
    print('Hover, %.0f kg, trim pedal %+.3f, %.0f%% of the torque side\'s travel left to its stop, tail thrust %.0f N. By pilot input each way:' % (
        gwt, p0, 100.0 * (1.0 - T.torque_side(af) * p0), f0))
    print('  input | pedal  thrust N  deg/s2  deg/s at 1 s | pedal  thrust N  deg/s2  deg/s at 1 s | right over left')
    for u in (0.25, 0.5, 0.75, 1.0):
        row = []
        for s in (-1.0, 1.0):
            p = A.input_interp(s * u, p0)
            n, f = at(p)
            row += [p, f, -math.degrees((n - n0) / izz), yaw_flown(af, t, p, gwt, rho, pa)[0]]
        print('  %5.2f | %+.2f  %7.0f  %+6.0f     %+6.1f    | %+.2f  %7.0f  %+6.0f     %+6.1f    | %.3f' % ((u,) + tuple(row) + (abs(row[7] / row[3]),)))
    c = targets['cond']
    if all(k in c for k in ('yawPowerPerInch', 'pedalInchesLeft', 'pedalInchesRight')):
        inches = lambda p: p * (c['pedalInchesLeft'] if p < 0.0 else c['pedalInchesRight'])
        pedal = lambda i: i / (c['pedalInchesLeft'] if i < 0.0 else c['pedalInchesRight'])
        print('  an inch of pedal from the trim: left %.2f kNm, right %.2f (the real aircraft %.2f)' % tuple(
            [abs(at(E.clamp(pedal(inches(p0) + d), -1.0, 1.0))[0] - n0) / 1e3 for d in (-1.0, 1.0)] + [c['yawPowerPerInch']]))


def report_hot(af, hot, targets):
    """Full pedal each way from the heaviest hot hover, and the travel left there."""
    side, w, rho = T.torque_side(af), hot['gwt'], hot['rho']
    t = T.solve(af, 0.0, w, rho, HOT_PA, {'beta': 0.0}, hot['trim']['x'][:6] + [hot['trim']['pedal']])
    if not t['ok']:
        print('Hot and heavy: %.0f kg does not trim on these rows: %s' % (w, t['why']))
        return
    print('Hot and heavy, %.0f kg (%.0f lb): trim pedal %+.3f, %.0f%% of the torque side\'s travel left to its stop. 1 s after full pedal:' % (
        w, w / LB_TO_KG, t['pedal'], 100.0 * (1.0 - side * t['pedal'])))
    for s in (side, -side):
        rate, turned = yaw_flown(af, t, s, w, rho, HOT_PA)
        print('  %-5s %+6.1f deg/s, %+5.1f deg turned%s' % ('left' if s < 0 else 'right', rate, turned, ' (target %.1f deg/s)' % targets['cond']['yawRate'] if s == side else ''))
    print('  MIL-H-8501A 3.3.5 asks at least %.1f deg turned' % (330.0 / (w / LB_TO_KG + 1000.0) ** (1.0 / 3.0)))


def report_speeds(af, trims, targets, gwt, rho, pa):
    """The most yaw rate each way at every airspeed past the hover, by pilot input."""
    inputs = (0.25, 0.5, 0.75, 1.0)
    print('Yaw, the most reached in %.1f s from the trim, left / right deg/s, by pilot input:' % FLOWN_SECS)
    print('   kt | ' + ' | '.join('%9.2f' % u for u in inputs) + ' | full pedal\'s target')
    for kt, t in trims.items():
        if t['ok'] and kt > 0.0:
            print('  %3.0f | ' % kt + ' | '.join('%3.0f / %3.0f' % tuple(abs(yaw_most(af, t, A.input_interp(s * u, t['pedal']), gwt, rho, pa)) for s in (-1.0, 1.0)) for u in inputs)
                  + ' | %.0f' % targets['cond']['yawRate'])


if __name__ == '__main__':
    ap = T.args(argparse.ArgumentParser(description=__doc__.split('\n')[0]))
    ap.add_argument('--check', action='store_true', help='fit nothing: the check on the pack\'s tail rows as written')
    ap.add_argument('--log', help='the file every write to the pack is logged to; needed unless --check')
    a = ap.parse_args()
    if not a.targets:
        raise SystemExit('tailfit needs --targets: the yaw rate, and the torque by airspeed')
    if not a.check and not a.log:
        raise SystemExit('tailfit writes the pack: give --log, the file every write is logged to')
    af, targets, gwt, pa, rho = T.setup(a)
    if 'yawRate' not in targets['cond']:
        raise SystemExit('The targets file gives no yawRate')
    if a.check:
        rhoHot, (tqMax, tgt) = A.density(HOT_PA, HOT_FAT), hot_torque()
        t, w, why = heaviest_hover(af, tqMax, rhoHot, HOT_PA)
        hot = dict(trim=t, gwt=w, rho=rhoHot, tqMax=tqMax, tgt=tgt, why=why)
    else:
        hadMap = bool(tail_rotor(af).get('controlMap'))
        keys, columns, hot, stopped = fit(af, targets, gwt, rho, pa, a.wings_level_from)
        if stopped:
            print('\n%s\n\nNOT SETTLED: the best pass\'s rows.' % stopped)
        report_fit(af, keys, columns, hot, gwt, pa, hadMap)
        for name, n in write(af, keys, columns, a.log).items():
            print('helisim_simpleRotor.hpp: %s[] (type tail) written, %d cell%s changed, logged to %s' % (name, n, '' if n == 1 else 's', a.log))
        apply(af, keys, columns)
    kts = sorted({round(v * A.MPS_TO_KNOTS, 1) for v in tail_rotor(af)['liftCoefTable'][0][1:]} | set(targets['rows']))
    trims = T.sweep(af, kts, gwt, rho, pa, a.wings_level_from)
    print('\nCheck, %s:' % ('the pack as written' if a.check else 'the new rows in place'))
    report_flat_pitch(af, gwt, rho, pa)
    expected = expected_pedal(targets, T.torque_side(af))
    print('   kt | pedal, expected   | sideslip | torque')
    for kt in kts:
        t = trims[kt]
        print('  %3.0f | %+.3f   %+.3f   | %+5.1f    | %5.1f%% %s' % (kt, t['pedal'], E.math_linear_interp(expected, kt)[1], t['beta'], t['tq'] * 100, '' if t['ok'] else 'NO: ' + t['why']))
    if trims[0.0]['ok']:
        report_hover(af, trims[0.0], targets, gwt, rho, pa)
    report_hot(af, hot, targets)
    report_speeds(af, {kt: trims[kt] for kt in kts}, targets, gwt, rho, pa)
    if not a.check and (stopped or hadMap):
        print('\nPROBLEMS - written as they are:')
        if stopped:
            print('  - the rates are not reached: the best pass is written (above)')
        if hadMap:
            print('  - the tail rotor has a controlMap[] these rows do not take: take it out')
        sys.exit(1)
