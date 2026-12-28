"""The tail rotor's three rows, from the pack author's turn rates and pedal curve.

Run it:  set BMKHS_CONFIG=<pack>\\config\\bmkhs_config
         python python/dev/tailfit.py --targets python/dev/fits/<pack>_targets.txt --wings-level-from <kt> --log <file>
         python python/dev/tailfit.py --targets <file> --check    nothing fitted: the check on the pack as written

The pedals' turn rate is how fast the aircraft is turning one second after full pedal goes in, deg/s, the SAS off. The stick's is the same, ratefit.py.
From the pack's tail rotor:
  yawRate       how fast the hover is turning AGAINST THE TORQUE one second after the pedal goes to its stop, out of ground effect: the pack author's number
From the targets file:
  rateYaw       the same at speed, the mean of the two ways; left out, every other airspeed's full pedal keeps the pack's own, times what the hover's changed by
  rateYawBy     left out, the response falls from the hover's to rateYaw along the pedal curve, there at neutral; given, kt, on an ease that ends there
  pedalNeutral  --neutral, kt, the airspeed level flight has the pedals at zero, where there is no pedalCurve
The fit is at the pack's fitGrossMass on a standard day, sea level and 15 C, out of ground effect: it stops if the targets file
is at another weight or in other air. The power curve (curve) is the targets file's.

What is flown is what is meant: the pedal goes to its stop, and the yaw rate RATE_SECS later is read. Nothing is scaled. At speed
it is the mean of left and right, the pedal having more travel one way than the other.

How, for a counter-clockwise main rotor; a clockwise one is mirrored:
1. Full left pedal sets the turn rate. It needs the most pedal of the two directions, so it is the anchor: its thrust at
   0 kt is solved for yawRate, and at every other airspeed for the rate there.
2. Zero pedal, 0 kt, cancels the main rotor's torque on the ground: the collective full down, the rotor at operating speed.
3. The two make a line. Where it meets the thrust the OGE hover needs is the hover's pedal, a result.
4. Over the speed range level flight's pedal follows the main rotor's power curve, from the OGE hover, where the most is
   required, to neutral by pedalNeutral, then progressively more left:
       pedal = hover pedal x (torque - torque at pedalNeutral) / (hover torque - torque at pedalNeutral)
   A targets file with pedalCurve (kt:pedal ...) gives the pedal itself: a smooth curve, a natural cubic spline, from the hover's
   pedal through those points, held past the last. The power curve and pedalNeutral then set no pedal.
   Zero pedal is solved at each airspeed to put level flight there, every trim flown with the whole table in place.
5. Full right is on the line through full left and zero at every airspeed. It is not fitted.
6. Drag follows lift along the column's existing lift-to-drag line, carried on past its ends and never under its
   lowest, so the power the tail takes at a given thrust is what it was.

The rows are keyed on the pedal with the aircraft's mixing added, so each point is placed where the mixing puts it. They
carry the whole shape: the tail rotor takes no controlMap[]. Columns past the power curve's last speed take its last pedal.

Both tables are written into the tail rotor's class in helisim_simpleRotor.hpp on every run, logged cell by cell
(hpp.write_table), any problem listed after, exit 1. Then the check with them in place: zero pedal on the ground, every
trim against the curve, and the turn rate each way at every airspeed.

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

CL_SPAN = 2.0  # the tail's lift coefficient at the trim's full "pedal" while it is the unknown
RATE_SECS = 1.0  # s after full control goes in: the rate is read there
RATE_TOL = 0.05  # how far off its rate counts as solved, a share of that rate: the cyclic's and the pedals'
FADE_TOL = 0.01  # the same for the pedals' response at each airspeed: at 5% a column could sit low beside a high one, a dip in the fade
PASSES = 60  # the most solve_rates goes over the table
ON_CURVE = 0.002  # how far off the curve a trim's pedal may be left
ROUNDS = 12  # the most goes at putting every trim on it
SOLVED = 1e-3  # how close full left and zero are solved, a share: the tables are written to four decimals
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


def pedal_rate(af, t, s, gwt, rho, pa):
    """How fast the aircraft is turning RATE_SECS after the pedal goes to its stop from the trim t, deg/s the way the pedal goes, s + right,
    everything else at its trim, the SAS off."""
    return stop_turn(af, t, s, gwt, rho, pa, RATE_SECS)[-1][1]


def net_torque(axis, degs):
    """The net torque, N m, that averaged over RATE_SECS turns the aircraft at degs deg/s: inertia x rate / time. axis 0 pitch, 1 roll, 2 yaw."""
    return S.inertia()[0][axis][axis] * math.radians(degs) / RATE_SECS


def stop_turn(af, t, s, gwt, rho, pa, secs=8.0):
    """[(seconds, deg/s the way the pedal goes)] with the pedal pushed to its stop from the trim t, s + right, everything
    else at its trim, the SAS off."""
    trimmed = S.held(t, sas=False)

    def controls(sec, obs, b):
        c = list(trimmed(sec, obs, b))
        c[2] = s
        return tuple(c)
    return [(o['t'], s * o['yawRate'], o['pitch'] - t['pitch'], o['bank'] - t['bank']) for o in S.fly(af, S.from_trim(t, t['kt']), controls, gwt, rho, pa, secs, every=0.25)]


def against(af, t, gwt, rho, pa):
    """How fast the hover is turning against the torque RATE_SECS after the pedal goes to its stop, deg/s."""
    return pedal_rate(af, t, T.torque_side(af), gwt, rho, pa)


def pedal_mean(af, t, gwt, rho, pa):
    """pedal_rate, the mean of left and right."""
    return sum(pedal_rate(af, t, s, gwt, rho, pa) for s in (-1.0, 1.0)) / 2.0


class NotSolved(SystemExit):
    """The rates are not reached. best is the pass with the smallest worst miss, every key counted, the smaller total on a tie."""

    def __init__(self, why, best):
        super().__init__(why)
        self.best = best


def solve_rates(full, want, put, reached, name, low=lambda k: 0.0, unit='%.4f', tol=None):
    """full, {key: what full travel makes there}, scaled until the aircraft reaches want(key) deg/s at every key.
    put(full) sets the whole table in the rig, reached(key) flies it there, name(key) says where that is. low(key) is
    the least full[key] may be: one held there may go past the rate. Within tol deg/s of want(key) is solved, RATE_TOL of it where tol is not given. unit prints one of full.
    Every pass prints its worst miss; not solved in PASSES, it raises NotSolved with every key still off."""
    near = lambda k: RATE_TOL * want(k) if tol is None else tol
    full, power, stepped, last, passes = dict(full), {k: 1.0 for k in full}, {}, {}, []

    def misses(n):
        """(the worst miss, the total, {key: miss}) of pass n, every key counted."""
        miss = {k: v - want(k) for k, v in passes[n][1].items()}
        return max(abs(v) for v in miss.values()), sum(abs(v) for v in miss.values()), miss

    def off_lines(n):
        """The keys of pass n that are not solved, the worst first."""
        cells, got = passes[n]
        out = []
        for k, v in sorted(misses(n)[2].items(), key=lambda kv: -abs(kv[1])):
            if abs(v) >= near(k):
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
        if all(abs(v) < near(k) for k, v in off.items()):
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
# The fit
# ---------------------------------------------------------------------------------------------

def flat_pitch(af, pedal, gwt, rho, pa):
    """(the yaw moment left over, the tail rotor's share of it), Nm, + nose left, on the ground: 0 kt, the collective full
    down, the cyclic centered, the rotor at operating speed."""
    _, M, _, parts = af.forces([0.0, 0.0, 0.0], 0.0, 0.0, pedal, 0.0, rho, pa, parts=True, gwt=gwt)
    return M[2], parts[tail_rotor(af)['type'] + ' rotor'][1][2]


def parameters(targets, neutral=None):
    """(yawRate, pedalNeutral): the pack's tail rotor's, and the targets file's or as given on the command line."""
    c = targets['cond']
    neutral = neutral if neutral is not None else c.get('pedalNeutral')
    if c.get('yawRate') is None:
        raise SystemExit('The pack\'s tail rotor gives no yawRate: how fast the hover turns against the torque, the pedal at its stop, deg/s, the SAS off')
    if neutral is None and not c.get('pedalCurve'):
        raise SystemExit('The pack author gives pedalCurve, or pedalNeutral, in the targets file')
    if not c.get('curve'):
        raise SystemExit('The targets file gives no curve, the power curve the pedal follows')
    return float(c['yawRate']), None if neutral is None else float(neutral)


def standard_day(af, gwt, rho):
    """Stops unless the fit is at the pack's fitGrossMass in sea level, 15 C air."""
    if not af.fitGwt:
        raise SystemExit('The pack declares no fitGrossMass: the hover pedal is worked out at it')
    if abs(gwt - af.fitGwt) > 1.0:
        raise SystemExit('The tail is fitted at the pack\'s fitGrossMass, %.0f kg. This is %.0f kg' % (af.fitGwt, gwt))
    if abs(rho / A.density(0.0, 15.0) - 1.0) > 1e-3:
        raise SystemExit('The tail is fitted on a standard day, sea level and 15 C. This air is %.4f kg/m3 for %.4f' % (rho, A.density(0.0, 15.0)))


def spline(pts, v):
    """The natural cubic spline through pts ([[x, y]], x rising) at v, held at the end values outside them."""
    x, y = zip(*pts)
    v, n = E.clamp(v, x[0], x[-1]), len(x)
    h = [b - a for a, b in zip(x, x[1:])]
    if min(h) <= 0.0:
        raise SystemExit('pedalCurve needs its speeds rising, all past 0 kt')
    #The second derivative at each point, 0 at both ends: a tridiagonal system, eliminated down and solved back up
    m, w, r = [0.0] * n, [0.0] * n, [0.0] * n
    for i in range(1, n - 1):
        p = 2.0 * (h[i - 1] + h[i]) - h[i - 1] * w[i - 1]
        w[i] = h[i] / p
        r[i] = (6.0 * ((y[i + 1] - y[i]) / h[i] - (y[i] - y[i - 1]) / h[i - 1]) - h[i - 1] * r[i - 1]) / p
    for i in range(n - 2, 0, -1):
        m[i] = r[i] - w[i] * m[i + 1]
    i = next(k for k in range(n - 1) if v <= x[k + 1])
    a, b = (x[i + 1] - v) / h[i], (v - x[i]) / h[i]
    return a * y[i] + b * y[i + 1] + ((a ** 3 - a) * m[i] + (b ** 3 - b) * m[i + 1]) * h[i] ** 2 / 6.0


def pedal_curve(targets, neutral, hoverPedal, kt):
    """Level flight's pedal at kt. With pedalCurve in the targets file, the smooth curve from hoverPedal through its points.
    Else the power curve's shape, hoverPedal in the hover and zero at `neutral` kt."""
    if targets['cond'].get('pedalCurve'):
        return spline([[0.0, hoverPedal]] + targets['cond']['pedalCurve'], kt)
    curve = targets['cond']['curve']
    tq = lambda v: E.math_linear_interp(curve, v)[1]
    if tq(0.0) - tq(neutral) <= 0.0:
        raise SystemExit('The power curve takes no less torque at %.0f kt than in the hover: the pedals cannot be neutral there' % neutral)
    return hoverPedal * (tq(kt) - tq(neutral)) / (tq(0.0) - tq(neutral))

def solve_one(f, x, what):
    """x for which f(x) is 0 within SOLVED: trim6's Newton on one unknown."""
    y, r = T.newton(lambda v: [f(v[0])], [x], [1e-3], [0.3], tol=SOLVED, iters=40)
    if abs(r[0]) >= SOLVED:
        raise SystemExit('%s is not solved: still %+.2f%% off on a lift coefficient of %.4f, from %.4f' % (what, r[0] * 100, y[0], x))
    return y[0]

def fit(af, targets, rateHover, neutral, gwt, rho, pa, wingsLevelFrom):
    """(keys, columns, hover, problems): the rows' keys; per airspeed column its kt, trim, the pedal the curve has there,
    and lift and drag by row; the hover's pedal and full pedal's lift, before and after; what is wrong with the fit. The
    tail's controlMap is taken out of the rig."""
    side, tail = T.torque_side(af), tail_rotor(af)
    lift0, drag0, was = tail['liftCoefTable'], tail['dragCoefTable'], dict(tail)
    cols = lift0[0][1:]
    kts = [round(v * A.MPS_TO_KNOTS, 1) for v in cols]
    if kts[0] != 0.0:
        raise SystemExit('tailfit needs a 0 kt column in the tail rotor\'s tables. The first is %.0f kt' % kts[0])
    keys, old = [-1.0, 0.0, 1.0], [E.simple_rotor_table_key(was, k) for k in (-1.0, 0.0, 1.0)]
    now = [(rows_at(lift0, col), rows_at(drag0, col)) for col in cols]
    tail['controlMap'] = []

    def key(pedal, coll, vel):
        """Where the rotor sits with the pilot's pedal there, the mixing added."""
        return E.clamp(pedal + af.control_outputs(0.0, 0.0, 0.0, coll, vel, mixPedal=pedal)[2], -1.0, 1.0)

    def pedal_of(k, coll, vel):
        """The pilot's pedal that puts the rotor at k."""
        lo, hi = -1.0, 1.0
        for _ in range(50):
            p = 0.5 * (lo + hi)
            lo, hi = (p, hi) if key(p, coll, vel) < k else (lo, p)
        return 0.5 * (lo + hi)

    def line(a, b):
        """The lift at each row's key on the straight line through a and b, (key, lift) each."""
        return [a[1] + (b[1] - a[1]) * (k - a[0]) / (b[0] - a[0]) for k in keys]

    def table(columns):
        return [dict(c, lift=[round(v, 4) for v in c['lift']], drag=[round(polar(*now[i])(round(v, 4)), 4) for v in c['lift']])
                for i, c in enumerate(columns)]

    #The thrust each trim needs, wherever the pedal is; the mixing reads the pedal, so once more on the curve's
    curve = lambda kt: 0.0
    for again in range(2):
        free = FreeTail(af, curve)
        trims = T.sweep(free, kts, gwt, rho, pa, wingsLevelFrom)
        hover = trims[0.0]
        if not hover['ok']:
            raise SystemExit('The hover does not trim: %s. The pedal here stands for the tail\'s lift coefficient over %g' % (hover['why'], CL_SPAN))
        need = {kt: t['pedal'] * CL_SPAN for kt, t in trims.items() if t['ok']}
        #Full pedal against the torque as the pack has it, by column
        pack = [E.math_linear_interp(now[i][0], E.simple_rotor_table_key(was, key(side, trims[kt]['coll'], trims[kt]['vel'])))[1] for i, kt in enumerate(kts)]
        if pack[0] * need[0.0] <= 0.0:
            raise SystemExit('Full pedal against the torque pushes the wrong way in the hover: lift %.4f, and the hover needs %.4f' % (pack[0], need[0.0]))
        fullKey, zeroKey = key(side, hover['coll'], hover['vel']), key(0.0, 0.0, [0.0, 0.0, 0.0])

        def ground(cl):
            """What zero pedal leaves of the main rotor's torque on the ground, a share of it, its lift at cl."""
            apply(af, keys, table([dict(lift=[cl] * 3) for _ in cols]))
            left, share = flat_pitch(af, 0.0, gwt, rho, pa)
            return left / abs(left - share)
        zero = solve_one(ground, 0.25 * need[0.0], 'Zero pedal on the ground')

        def at_hover(full):
            """(the 0 kt rows, the hover's pedal) with full pedal against the torque at the lift `full`."""
            rows = line((fullKey, full), (zeroKey, zero))
            return rows, pedal_of((need[0.0] - rows[1]) / (rows[2] - rows[1]), hover['coll'], hover['vel'])

        def columns(full):
            rows, p0 = at_hover(full)
            out = [dict(kt=0.0, trim=hover, want=p0, lift=rows)]
            for i, kt in list(enumerate(kts))[1:]:
                t, want = trims[kt], pedal_curve(targets, neutral, p0, kt)
                if not t['ok'] or abs(want) >= 1.0:
                    rows = [E.math_linear_interp(now[i][0], k)[1] for k in old]
                else:
                    rows = line((key(side, t['coll'], t['vel']), pack[i] * full / pack[0]), (key(want, t['coll'], t['vel']), need[kt]))
                out.append(dict(kt=kt, trim=t, want=want, lift=rows))
            return table(out)

        def short(full):
            """The hover's turn against the torque, a share of yawRate off it."""
            got = columns(full)
            apply(af, keys, got)
            return against(af, dict(hover, pedal=got[0]['want']), gwt, rho, pa) / rateHover - 1.0
        full = solve_one(short, pack[0], 'Full pedal against the torque')
        before = pack[0]
        pack = [v * full / pack[0] for v in pack]
        if abs(at_hover(full)[1]) > 0.999:
            raise SystemExit('Full pedal against the torque is too weak to hover: lift %.4f, and the hover needs %.4f. Nothing written' % (full, need[0.0]))
        #Core reads the table at the speed in the disc's own plane, so a column's trim can read its neighbor too: each is flown
        #with the whole table in place, and the lift asked at its pedal moved by what the trim is off, until all are on the curve
        #What the hover's line gives over the pedal's travel, where the fade to speed starts from
        apply(af, keys, columns(full))
        start = pedal_mean(af, dict(hover, pedal=at_hover(full)[1]), gwt, rho, pa)
        want, by, got = targets['cond'].get('rateYaw'), targets['cond'].get('rateYawBy'), {}
        #The response asked at an airspeed. It falls from the hover's to rateYaw as level flight's pedal falls to neutral, the same curve; with
        #rateYawBy, an ease that ends there instead, for an aircraft whose hover is about centered
        p0 = at_hover(full)[1]
        neutralAt = next((kt for kt, v in targets['cond'].get('pedalCurve') or [] if v == 0.0), neutral)

        def asked(kt):
            if by:
                share = 0.5 * (1.0 + math.cos(math.pi * min(kt / by, 1.0)))
            else:
                share = E.clamp(pedal_curve(targets, neutral, p0, kt) / p0, 0.0, 1.0) if kt < neutralAt else 0.0
            return want + (start - want) * share
        for go in range(ROUNDS if want is None else 3 * ROUNDS):
            out = columns(full)
            apply(af, keys, out)
            real = T.sweep(af, kts, gwt, rho, pa, wingsLevelFrom)
            off = {c['kt']: real[c['kt']]['pedal'] - c['want'] for c in out[1:] if c['trim']['ok'] and real[c['kt']]['ok'] and abs(c['want']) < 1.0}
            if want is not None:
                got = {kt: pedal_mean(af, real[kt], gwt, rho, pa) for kt in off}
            if (not off or max(abs(v) for v in off.values()) < ON_CURVE) and all(abs(v / asked(kt) - 1.0) < FADE_TOL for kt, v in got.items()):
                break
            for i, c in enumerate(out):
                if c['kt'] in got and abs(got[c['kt']] / asked(c['kt']) - 1.0) >= FADE_TOL:
                    #The line pivots on level flight's point: its slope goes by the turn rate
                    pack[i] = need[c['kt']] + (pack[i] - need[c['kt']]) * E.clamp(asked(c['kt']) / max(got[c['kt']], 1.0), 0.6, 1.6)
            for c in out[1:]:
                if c['kt'] in off:
                    need[c['kt']] += 0.5 * (c['lift'][2] - c['lift'][0]) * off[c['kt']]
        curve = lambda kt, p0=out[0]['want']: pedal_curve(targets, neutral, p0, kt)
        tail['liftCoefTable'], tail['dragCoefTable'] = lift0, drag0
    problems = ['%.0f kt trims %+.3f of pedal off the curve' % kv for kv in sorted(off.items()) if abs(kv[1]) >= ON_CURVE]
    problems += ['%.0f kt turns at %.0f deg/s at full pedal for %.0f' % (kt, v, asked(kt)) for kt, v in sorted(got.items()) if abs(v / asked(kt) - 1.0) >= RATE_TOL]
    way = out[0]['lift'][2] - out[0]['lift'][0]
    for c in out:
        if not c['trim']['ok']:
            problems.append('%.0f kt does not trim, its column is left as it was: %s' % (c['kt'], c['trim']['why']))
        elif abs(c['want']) >= 1.0:
            problems.append('%.0f kt: the curve asks for %+.2f of pedal, past the stop. Its column is left as it was' % (c['kt'], c['want']))
        elif (c['lift'][2] - c['lift'][0]) * way <= 0.0:
            problems.append('%.0f kt: full left %.4f does not push harder than full right %.4f, so the pedals work backwards there' % (c['kt'], c['lift'][0], c['lift'][2]))
    return keys, out, dict(pedal=out[0]['want'], was=before, full=full, zero=zero, need=need[0.0]), problems

def apply(af, keys, columns):
    """The fitted rows set in the rig's tail rotor, as they are printed."""
    tail = tail_rotor(af)
    hdr = [tail['liftCoefTable'][0]]
    tail['liftCoefTable'] = hdr + [[k] + [c['lift'][n] for c in columns] for n, k in enumerate(keys)]
    tail['dragCoefTable'] = hdr + [[k] + [c['drag'][n] for c in columns] for n, k in enumerate(keys)]


# ---------------------------------------------------------------------------------------------
# Reports
# ---------------------------------------------------------------------------------------------

def report_fit(af, keys, columns, hover, rateHover, targets, neutral, gwt, pa, hadMap):
    way = 'left' if T.torque_side(af) < 0.0 else 'right'
    print('%.0f kg, %.0f ft. Full %s pedal for %s in the hover: lift %.4f, the pack had %.4f. Zero pedal on the ground: %.4f. The hover needs %.4f: pedal %+.3f.' % (
        gwt, pa, way, '%g deg/s against the torque' % rateHover, hover['full'], hover['was'], hover['zero'], hover['need'], hover['pedal']))
    if targets['cond'].get('rateYaw'):
        print('At speed %g deg/s at full pedal%s.' % (targets['cond']['rateYaw'], ', eased from the hover\'s by %g kt' % targets['cond']['rateYawBy'] if targets['cond'].get('rateYawBy') else ', falling from the hover\'s along the pedal curve'))
    print('Level flight on the targets file\'s pedalCurve:' if targets['cond'].get('pedalCurve') else 'Level flight on the power curve, neutral at %.0f kt:' % neutral)
    print('   kt | pedal  | full left  zero       full right')
    for c in columns:
        print('  %3.0f | %+.3f | %+.4f    %+.4f    %+.4f' % ((c['kt'], c['want']) + tuple(c['lift'])))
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
    """What zero pedal leaves of the main rotor's torque on the ground."""
    left, tail = flat_pitch(af, 0.0, gwt, rho, pa)
    print('On the ground, the collective full down, the rotor at operating speed, %.0f kg, zero pedal: the main rotor %.2f kNm, the tail %.2f, %+.3f left over, + nose left.' % (
        gwt, (left - tail) / 1e3, tail / 1e3, left / 1e3))


def report_stop(af, t, gwt, rho, pa):
    """The hover's turn with the pedal at the stop, second by second, each way."""
    print('Hover, turn rate after the pedal goes to its stop, second by second, deg/s, the SAS off:')
    for s, way in ((-1.0, 'left'), (1.0, 'right')):
        o = stop_turn(af, t, s, gwt, rho, pa)
        print('  %-5s ' % way + '  '.join('%.1f s %.0f' % (v[0], v[1]) for v in o if abs(v[0] * 2 - round(v[0] * 2)) < 1e-3) + '  | nose and bank off trim at the end %+.0f %+.0f deg' % (o[-1][2], o[-1][3]))


def report_rates(af, trims, rateHover, gwt, rho, pa):
    """How fast the aircraft turns at full pedal, each way, at every airspeed, and the net torque that is."""
    print('Turn rate one second after full pedal, deg/s, the SAS off:')
    print('   kt | left | right | net torque, N m, inertia x rate / time: left | right. The hover against the torque is asked %.0f deg/s, %.0f N m' % (rateHover, net_torque(2, rateHover)))
    for kt, t in trims.items():
        if t['ok']:
            got = tuple(pedal_rate(af, t, s, gwt, rho, pa) for s in (-1.0, 1.0))
            print('  %3.0f | %4.0f | %4.0f  | %7.0f | %7.0f' % ((kt,) + got + tuple(net_torque(2, v) for v in got)))


if __name__ == '__main__':
    ap = T.args(argparse.ArgumentParser(description=__doc__.split('\n')[0]))
    ap.add_argument('--neutral', type=float, help='kt, the airspeed the pedals are neutral at; else the targets file\'s pedalNeutral')
    ap.add_argument('--check', action='store_true', help='fit nothing: the check on the pack\'s tail rows as written')
    ap.add_argument('--log', help='the file every write to the pack is logged to; needed unless --check')
    a = ap.parse_args()
    if not a.targets:
        raise SystemExit('tailfit needs --targets: the weight, the air and the power curve')
    if not a.check and not a.log:
        raise SystemExit('tailfit writes the pack: give --log, the file every write is logged to')
    af, targets, gwt, pa, rho = T.setup(a)
    rateHover, neutral = parameters(targets, a.neutral)
    problems = []
    if not a.check:
        standard_day(af, gwt, rho)
        hadMap = bool(tail_rotor(af).get('controlMap'))
        keys, columns, hover, problems = fit(af, targets, rateHover, neutral, gwt, rho, pa, a.wings_level_from)
        report_fit(af, keys, columns, hover, rateHover, targets, neutral, gwt, pa, hadMap)
        for name, n in write(af, keys, columns, a.log).items():
            print('helisim_simpleRotor.hpp: %s[] (type tail) written, %d cell%s changed, logged to %s' % (name, n, '' if n == 1 else 's', a.log))
        apply(af, keys, columns)
        if hadMap:
            problems.append('the tail rotor has a controlMap[] these rows do not take: take it out')
    kts = sorted({round(v * A.MPS_TO_KNOTS, 1) for v in tail_rotor(af)['liftCoefTable'][0][1:]} | set(targets['rows']))
    trims = T.sweep(af, kts, gwt, rho, pa, a.wings_level_from)
    print('\nCheck, %s:' % ('the pack as written' if a.check else 'the new rows in place'))
    report_flat_pitch(af, gwt, rho, pa)
    print('   kt | pedal, the curve\'s | sideslip | torque')
    for kt in kts:
        t = trims[kt]
        want = '%+.3f' % pedal_curve(targets, neutral, trims[0.0]['pedal'], kt) if trims[0.0]['ok'] else '      '
        print('  %3.0f | %+.3f   %s   | %+5.1f    | %5.1f%% %s' % (kt, t['pedal'], want, t['beta'], t['tq'] * 100, '' if t['ok'] else 'NO: ' + t['why']))
    report_rates(af, trims, rateHover, gwt, rho, pa)
    if trims[0.0]['ok']:
        report_stop(af, trims[0.0], gwt, rho, pa)
    if problems:
        print('\nPROBLEMS - written as they are:\n' + '\n'.join('  - ' + p for p in problems))
        sys.exit(1)
