"""The main rotor's liftCoefTable and dragCoefTable, generated in the rig - the recipe in
docs/AIRCRAFT_GUIDE.md, "Fitting the main rotor tables", steps 4 to 6.

Run it:  set BMKHS_CONFIG=<pack>\\config\\bmkhs_config
         python python/dev/rotortables.py --targets python/dev/fits/<pack>_targets.txt --log <file>

Everything it fits to is in the targets file (trim6.py, "The targets file"):
  bc, cg   the two model points
  hover    the OGE hover points at sea level, 15 C: weight:torque%, lightest (the mid gross weight)
           first, heaviest last. A weight is kg, or lb with an lb suffix.
  curve    the aircraft's own power curve at the mid gross weight, kt:torque% from 0 kt up: every
           column is fitted to it as written. A chart that stops short of 160 kt is extended
           along its last slope.
  maxEndurance  kt:torque%, in place of curve when the aircraft has none: places the standard
           curve with maxRange, whose max range is where torque is back to the OGE hover torque.
  maxRange max range at 0 ft, kt. Without it, it is read off the curve where it climbs back to
           the hover torque, which is the standard's definition and not the aircraft's
           (AH-64D: 135.6 kt read, 124 kt real).
  peak     the collective at which the blade's lift peaks (default 0.85).
  hoverColl  the collective the mid gross weight should hover at: the peak is solved to land
           it, and peak is only the first guess.

--peak-margin  thrust at the peak over the heaviest hover weight (default 1.001). Above 1.0 the
         heaviest hover sits below the peak - a tandem needs that room to trim pitch with
         differential collective.
--extra-cols  kt, columns past the curve's last point, extrapolated along the last two columns'
         lift rather than fitted (default 180).
--log    the file every write is logged to (hpp.write_table).

The stall caps every column's torque at what its drag gives at the peak collective, so past max
range the drag climbs to put the top of the curve just below it - see drag_scales. A torque
target nothing can reach makes the column solve grind on failing trims, each about 50 times the
cost of a good one: a plain fit takes seconds, and one that takes minutes has a target out of
reach.

--wings-level-from  kt: below it the trims hold no sideslip, from it wings level (default 40), as
         trim6.py.

Everything is flown at sea level, 15 C, out of ground effect, through trim6.py's six-axis trim:
pedal, both cyclics, bank or sideslip all solved. It starts each speed from the trim below it and
goes straight into wings level; trim6.py marches in 5 kt steps and takes the bank out in steps. The
two parted at 40 kt on the AH-64D (fits/ah64d.txt 27); the path as the cause is untested.
The pack's own config supplies everything else,
including the hover's drag at collective 0, which is kept so the idle torque does not move; across
the airspeeds it falls in CD_ZERO_SHAPE.

Writes both tables into the main rotor's class in the pack's helisim_simpleRotor.hpp on every run,
logged cell by cell, then sweeps the written tables against the power curve. A fit with problems
is written too, its problems listed after, and it exits 1.
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(__file__))
import airframe as A  # noqa: E402 - reads BMKHS_CONFIG at import
import trim6 as T  # noqa: E402
import hpp as H  # noqa: E402
E = A.E

LB_TO_KG = T.LB_TO_KG
RHO = A.density(0.0, 15.0)
ROTOR_FILE = 'helisim_simpleRotor.hpp'

#The standard power curve: torque / OGE hover torque against airspeed / max-range speed - the mid
#gross weight line (guide step 5). Held as the reference it was drawn from - UH-60, 18,000 lb,
#sea level, 15 C: kt and torque %, max range 140 kt, OGE 81% - so its points divide exactly.
_REF_KT = (0, 10, 20, 30, 40, 50, 60, 68, 70, 80, 90, 100, 110, 120, 130, 140, 150, 160)
_REF_TQ = (81, 74, 63, 54, 48, 46, 44, 44, 44, 44, 46, 50, 55, 62, 70, 81, 98, 114)
STANDARD = [[k / 140.0, t / 81.0] for k, t in zip(_REF_KT, _REF_TQ)]
STD_FLOOR = 44.0 / 81.0
STD_BUCKET = 68.0 / 140.0
PEAK_MARGIN = 1.001         #thrust at the peak over the heaviest hover weight, so it still trims

#The collective shape (guide step 4): CL at collective 0 and past the peak, as fractions of the
#peak; CD past the peak as multiples of the peak's.
CL_ZERO = 0.106
CL_FALL = (0.957, 0.883, 0.766)
CD_STALL = (1.3, 1.8, 2.6)
#Full-down collective (guide step 6.6): CD at collective 0 against airspeed, kt and a fraction of
#the hover's - flat pitch's idle torque in the hover, unloaded to almost nothing once air moves
#through the disc, so a power-on autorotation overruns the engines. Flat past the last point.
CD_ZERO_SHAPE = [[0, 1.0], [10, 1 / 2], [20, 1 / 4], [30, 1 / 6], [40, 1 / 12], [50, 1 / 18], [60, 1 / 36]]
EXTRA_COL = 92.60           #m/s, the column past the end (180 kt); --extra-cols replaces it

TQ_TOL = 0.005              #a fitted point further than this from its torque has failed
BRACKET_MAX = 40            #steps the column bracket may widen before the target is out of reach
PROBLEMS = []


def problem(msg):
    """Says so the moment something fails or does not converge, and keeps it for the summary."""
    PROBLEMS.append(msg)
    print('  FAILED: ' + msg, flush=True)


STD_ETL = 40.0 / 140.0      #where translational lift is in, as a fraction of max range
TOP_MARGIN = 1.03           #the curve's top torque over what the last column gives at the peak


def top_scale(curve, tq_peak):
    """The last point's drag scale, first guess: the stall caps every column's torque at what its
    drag gives at the peak collective, so the top of the curve needs at least its torque over the
    peak's, with TOP_MARGIN - and never less than the hover's. In forward flight the stall comes a
    little before the peak collective, so main() raises any column that still falls short."""
    return max(1.0, TOP_MARGIN * curve[-1][1] / tq_peak)


def drag_scales(curve, vmr, drop, top):
    """Torque at a held collective, per column, as a fraction of the hover's (guide step 6):
    falls by `drop` through ETL in the curve's own shape, holds flat to max range, then climbs
    in a straight line to `top` (top_scale) at the last point."""
    tq0 = curve[0][1]
    tq_etl = E.math_linear_interp(curve, STD_ETL * vmr)[1]
    last = curve[-1][0]
    out = []
    for kt, tq in curve:
        if kt <= STD_ETL * vmr:
            out.append(1.0 - drop * (tq0 - tq) / (tq0 - tq_etl))
        elif kt <= vmr:
            out.append(1.0 - drop)
        else:
            out.append(1.0 - drop + (top - 1.0 + drop) * (kt - vmr) / (last - vmr))
    return out


def power_curve(tqh, vme, tqme, vmr):
    """[[kt, torque]] - the standard placed by the three set points (guide step 5)."""
    r = tqme / tqh
    b = vme / vmr
    out = []
    for x, s in STANDARD:
        if x <= 1.0:
            s = 1.0 - (1.0 - s) * (1.0 - r) / (1.0 - STD_FLOOR)
        #Bucket position: two straight pieces, 0 -> STD_BUCKET onto 0 -> b, STD_BUCKET -> 1 onto b -> 1
        if x <= STD_BUCKET:
            xa = x * b / STD_BUCKET
        elif x <= 1.0:
            xa = b + (x - STD_BUCKET) * (1.0 - b) / (1.0 - STD_BUCKET)
        else:
            xa = x
        out.append([round(xa * vmr, 3), tqh * s])
    return out


def max_range(curve):
    """Where the curve climbs back to its hover torque, past its bucket."""
    tqh = curve[0][1]
    ib = min(range(len(curve)), key=lambda i: curve[i][1])
    for (k0, t0), (k1, t1) in zip(curve[ib:], curve[ib + 1:]):
        if t0 < tqh <= t1:
            return k0 + (k1 - k0) * (tqh - t0) / (t1 - t0)
    raise SystemExit('the curve never climbs back to its hover torque: extend it past max range')


class Fit:
    def __init__(self, af, hover, peak, margin=PEAK_MARGIN, wingsLevelFrom=40.0):
        self.af = af
        self.margin = margin
        self.wingsLevelFrom = wingsLevelFrom
        #Every main rotor takes the same tables - one for most aircraft, two for a tandem.
        self.mains = [r for r in af.rotors if r['type'].lower() == 'main']
        self.main = self.mains[0]
        self.hover = hover
        self.peak = peak
        d = self.main['dragCoefTable']
        self.packDrag = [[r[0], r[1]] for r in d[1:]]   #the pack's own hover column, where the drag starts from
        self.cd0 = E.math_linear_interp(self.packDrag, 0.0)[1]
        step = (1.0 - peak) / 3.0
        self.fall = [peak + step, peak + 2 * step, 1.0]
        self.vel0, _ = A.body_state(0.01, 0.0)
        self.extra = [EXTRA_COL]

    def trim(self, kt, w, guess):
        """trim6's six-axis trim at kt: no sideslip below wingsLevelFrom, wings level from it, so the
        pedal is the solved one. guess is a trim's 'x', or (pitch, coll, cyc) to start one."""
        hold = {'beta': 0.0} if kt < self.wingsLevelFrom else {'bank': 0.0}
        x = list(guess) if len(guess) == 7 else [guess[0], -2.0, 0.0, guess[1], guess[2], 0.0, 0.0]
        return T.solve(self.af, kt, w, RHO, 0.0, hold, x)

    def hover_trim(self, w, guess):
        return self.trim(0.0, w, guess)

    def set_hover_column(self, lrows, lift, drows, drag):
        #Two identical columns: the rig reads only 0 m/s in a hover.
        for m in self.mains:
            m['liftCoefTable'] = [['A/S', 0.0, 10.29]] + [[r, v, v] for r, v in zip(lrows, lift)]
            m['dragCoefTable'] = [['A/S', 0.0, 10.29]] + [[r, v, v] for r, v in zip(drows, drag)]

    def solve_hover_column(self):
        """Guide step 4: CL by the heaviest hover at the peak, then CD by every hover's torque."""
        lrows = [0.0, self.peak] + self.fall
        lift_of = lambda p: [CL_ZERO * p, p] + [f * p for f in CL_FALL]
        wmax = self.hover[-1][0]
        clp = 0.35
        #The pack's own drag until it is solved: far more torque than the real hover's runs the tail out of pedal
        drows, drag = [list(v) for v in zip(*self.packDrag)]
        for _ in range(100):
            self.set_hover_column(lrows, lift_of(clp), drows, drag)
            #(thrust does not read the drag)
            _, _, _, parts = self.af.forces(self.vel0, 0.0, 0.0, 0.0, self.peak, RHO, 0.0, parts=True)
            thrust = sum(f[2] for k, (f, _) in parts.items() if k.startswith('main rotor'))
            new = clp * wmax * E.GRAVITY * self.margin / thrust
            if abs(new - clp) < 1e-9:
                break
            clp = new
        else:
            problem('peak lift (peak %.3f) did not converge on the heaviest hover in 100 steps' % self.peak)
        lift = lift_of(clp)
        colls = []
        for w, _ in self.hover[:-1]:
            t = self.hover_trim(w, (3.0, 0.6, 0.0))
            if not t['ok']:
                raise SystemExit('%.0f kg does not trim in the hover under a %.3f peak: %s' % (w, self.peak, t['why']))
            colls.append(round(t['coll'], 3))
        drows = [0.0] + colls + [self.peak] + self.fall
        cds = [E.math_linear_interp(self.packDrag, c)[1] for c in colls + [self.peak]]
        #The heaviest hover trims twice - just below the peak and just past it, stalled. The real one
        #is below, where collective comes up to it: start its trim there.
        guesses = colls + [self.peak - 0.02]
        for _ in range(100):
            drag = [self.cd0] + cds + [m * cds[-1] for m in CD_STALL]
            self.set_hover_column(lrows, lift, drows, drag)
            tq = [self.hover_trim(w, (3.0, c, 0.0))['tq'] for (w, _), c in zip(self.hover, guesses)]
            new = [cd * t / q for cd, (_, t), q in zip(cds, self.hover, tq)]
            if max(abs(a - b) for a, b in zip(new, cds)) < 1e-8:
                break
            cds = new
        else:
            problem('hover drag (peak %.3f) did not converge in 100 steps - hover torques %s against %s' % (
                self.peak, ', '.join('%.1f%%' % (q * 100) for q in tq),
                ', '.join('%.0f%%' % (t * 100) for _, t in self.hover)))
        drag = [self.cd0] + cds + [m * cds[-1] for m in CD_STALL]
        return lrows, lift, drows, drag, colls

    def set_tables(self, lrows, lift, drows, drag, cols, sl, sd, nd=None):
        """Every airspeed column is the hover column, lift times sl, drag times sd. sd is fixed
        by drag_scales (a collective is a torque, bar ETL); sl is what the column solve finds.
        The columns past the curve (self.extra, m/s) continue sl along its last two columns'
        line and repeat the last sd - extrapolated, not fitted. The collective 0 drag row takes
        CD_ZERO_SHAPE instead of sd: torque is the coefficient times a speed-free constant, so
        the shape is the torque's."""
        rd = (lambda a: round(a, nd)) if nd else (lambda a: a)
        allc = cols + self.extra
        slope = (sl[-1] - sl[-2]) / (cols[-1] - cols[-2])
        sl = list(sl) + [sl[-1] + slope * (c - cols[-1]) for c in self.extra]
        sd = list(sd) + [sd[-1]] * len(self.extra)
        sz = [E.math_linear_interp(CD_ZERO_SHAPE, min(c * A.MPS_TO_KNOTS, CD_ZERO_SHAPE[-1][0]))[1] for c in allc]
        lt = [['A/S'] + allc] + [[r] + [rd(v * s) for s in sl] for r, v in zip(lrows, lift)]
        dt = [['A/S'] + allc] + [[r] + [rd(v * s) for s in (sz if r == 0.0 else sd)] for r, v in zip(drows, drag)]
        for m in self.mains:
            m['liftCoefTable'], m['dragCoefTable'] = lt, dt
        return lt, dt

    def level(self, kt, w, guess):
        t = self.trim(kt, w, guess)
        if not t['ok']:
            for g in ((0.0, 0.5, 0.0), (-3.0, 0.65, 0.0), (2.0, 0.4, 0.0)):
                t = self.trim(kt, w, g)
                if t['ok']:
                    break
        return t


def inputs(targets):
    """(hover [(kg, torque)], curve [[kt, torque]], max range kt, peak, hoverColl or None) from the targets file,
    torques as fractions."""
    c = targets['cond']
    if 'hover' not in c:
        raise SystemExit('The targets file gives no hover = weight:torque% ...')
    hover = sorted(((w, t / 100.0) for w, t in c['hover']), key=lambda p: p[0])
    tqh = hover[0][1]
    mr = c.get('maxRange')
    if 'curve' in c:
        curve = [[k, t / 100.0] for k, t in c['curve']]
        if curve[0][0] != 0.0 or abs(curve[0][1] - tqh) > 1e-9:
            raise SystemExit('the curve must start at 0 kt on the mid gross weight\'s hover torque')
        if mr is None:
            mr = max_range(curve)
            print('No maxRange: max range read off the curve, where it climbs back to the hover torque')
    elif 'maxEndurance' in c and mr is not None:
        vme, tqme = c['maxEndurance']
        curve = power_curve(tqh, vme, tqme / 100.0, mr)
    else:
        raise SystemExit('The targets file needs curve, or maxEndurance and maxRange')
    return hover, curve, mr, c.get('peak', 0.85), c.get('hoverColl')


def run(af, targets, peakMargin=PEAK_MARGIN, etlDrop=0.05, extraCols=(180.0,), wingsLevelFrom=40.0):
    """Fits both tables and leaves them on af's main rotors. {'lift': table, 'drag': table, 'problems': [...]},
    the tables as written to the pack (header row first)."""
    del PROBLEMS[:]
    hover, curve, mr, peak, hoverColl = inputs(targets)
    wmid, tqh = hover[0]
    print('Max range %.1f kt' % mr)

    if hoverColl is None:
        fit = Fit(af, hover, peak, peakMargin, wingsLevelFrom)
        lrows, lift, drows, drag, colls = fit.solve_hover_column()
    else:
        #The peak sets the slope of the lift line, so it decides where the mid gross weight lands:
        #a secant on the peak until it lands on hoverColl.
        def landing(p):
            f = Fit(af, hover, p, peakMargin, wingsLevelFrom)
            r = f.solve_hover_column()
            print('  peak %.4f: mid gross weight hovers at %.4f' % (p, r[4][0]), flush=True)
            return f, r
        if len(hover) < 2:
            raise SystemExit('hoverColl needs a heavier hover to set the peak')
        p0, p1 = peak, peak - 0.05
        c0 = landing(p0)[1][4][0]
        for _ in range(20):
            c1 = landing(p1)[1][4][0]
            if abs(c1 - hoverColl) < 0.0005:
                break
            p0, p1, c0 = p1, p1 + (hoverColl - c1) * (p1 - p0) / (c1 - c0), c1
        else:
            problem('hoverColl %.3f not reached in 20 peaks - closest %.4f at peak %.4f' % (hoverColl, c1, p1))
        peak = round(p1, 3)
        fit, (lrows, lift, drows, drag, colls) = landing(peak)
    if min(extraCols) <= curve[-1][0]:
        raise SystemExit('--extra-cols must lie past the curve\'s last speed, %.0f kt' % curve[-1][0])
    #Columns as Core reads the pack's kt: unrounded, so they print back as written
    fit.extra = [kt * A.KNOTS_TO_MPS for kt in sorted(extraCols)]
    ch = colls[0] if colls else peak
    print('Hover column (sea level, 15 C, OGE), peak %.3f:' % peak)
    for (w, t), c in zip(hover, colls + [peak]):
        print('  %7.0f kg (%6.0f lb)  %.0f%% at collective %.3f' % (w, w / LB_TO_KG, t * 100, c))

    #Guide step 6: the airspeed columns. Drag is fixed per column by drag_scales, so torque fixes the
    #collective; each column's lift scale is solved so level flight at its speed takes the curve's
    #torque - the sag is in the collective it needs, not in torque drifting with speed.
    cols = [kt * A.KNOTS_TO_MPS for kt, _ in curve]
    n = len(cols)
    top = top_scale(curve, hover[-1][1])
    sd = drag_scales(curve, mr, etlDrop, top)
    G = [(3.0, ch, 0.0)] * n

    #One column at a time, bracketed: more lift needs less collective, so less torque. A trim that
    #fails is past the stall - too little lift. Later columns ride along on the first pass; then
    #sweep again with every column in place until none moves.
    noTrim = {}     #column: why its last trim that failed did

    def gave_out(i):
        return '. Its last trim that failed: ' + noTrim[i] if i in noTrim else ''

    def column_tq(sl, i):
        fit.set_tables(lrows, lift, drows, drag, cols, sl, sd)
        t = fit.level(curve[i][0], wmid, G[i])
        if t['ok']:
            G[i] = t['x']
            return t['tq']
        noTrim[i] = t['why']
        return float('inf')

    def solve_column(sl, i, ride):
        """(columns, torque reached or None, why not). Bounded: the bracket widens at most
        BRACKET_MAX steps each way, the bisection 60."""
        def with_(s):
            return sl[:i] + [s] * (n - i if ride else 1) + ([] if ride else sl[i + 1:])
        target = curve[i][1]
        noTrim.pop(i, None)
        lo, hi = sl[i], sl[i]
        for _ in range(BRACKET_MAX):
            if column_tq(with_(lo), i) > target:
                break
            lo *= 0.8
        else:
            return with_(sl[i]), None, 'no lift scale gives more than %.0f%% - it never stalls' % (target * 100)
        for _ in range(BRACKET_MAX):
            if column_tq(with_(hi), i) <= target:
                break
            hi *= 1.25
        else:
            return with_(sl[i]), None, 'no lift scale trims at or under %.0f%%%s' % (target * 100, gave_out(i))
        for _ in range(60):
            mid = 0.5 * (lo + hi)
            if column_tq(with_(mid), i) > target:
                lo = mid
            else:
                hi = mid
            if hi - lo < 1e-7:
                break
        tq = column_tq(with_(hi), i)
        if abs(tq - target) > TQ_TOL:
            return with_(hi), tq, ('closest is %.1f%% at the stall edge - the target is past what the '
                                   'drag gives at the peak collective%s' % (tq * 100, gave_out(i)))
        return with_(hi), tq, None

    #Columns proven out of reach - not solved again until their drag scale changes
    unreachable = {}

    def solve_columns(x):
        """(columns, {index: (why, torque)} for those that missed). One line per column on the
        first pass, so a slow one shows; a column that cannot reach its target is said so at
        once and left out of the later passes and later solves, not ground on."""
        bad = {}

        def miss(i, tq, why):
            bad[i] = (why, tq)
            print('  column %5.1f kt MISSED: %s' % (curve[i][0], why), flush=True)

        for i in range(1, n):
            if i in unreachable:
                bad[i] = unreachable[i]
                continue
            G[i] = G[i - 1]
            t0 = time.time()
            x, tq, why = solve_column(x, i, True)
            print('  column %5.1f kt: target %5.1f%%, %s  (%.1f s)' % (
                curve[i][0], curve[i][1] * 100, 'missed' if why else '%5.1f%%' % (tq * 100), time.time() - t0), flush=True)
            if why:
                miss(i, tq, why)
        for sweep in range(20):
            before = list(x)
            for i in range(1, n):
                if i in bad:
                    continue    #already said; solving it again only grinds
                x, tq, why = solve_column(x, i, False)
                if why:
                    miss(i, tq, why)
            moved = max(abs(p - q) for p, q in zip(x, before))
            print('columns, pass %d: largest change %.6f' % (sweep, moved), flush=True)
            if moved < 1e-5:
                break
        else:
            problem('the columns did not settle in 20 passes (largest change %.6f)' % moved)
        unreachable.update(bad)
        return x, bad

    def solve_all(x):
        """solve_columns, raising the drag scale of the first column that falls short of the
        stall, and every column above it, by its shortfall (at most 4 times, each said), then any
        column still missing is a problem."""
        for _ in range(4):
            x, bad = solve_columns(x)
            short = [i for i, (_, tq) in sorted(bad.items()) if tq is not None and tq < curve[i][1]]
            if not short:
                break
            i0 = short[0]
            k = (curve[i0][1] / bad[i0][1]) * TOP_MARGIN
            for i in range(i0, n):
                sd[i] *= k
                unreachable.pop(i, None)
            print('  %.0f kt is past the stall: raising its drag scale and above by %.4f and solving again' % (curve[i0][0], k), flush=True)
        for i, (why, _) in sorted(bad.items()):
            problem('%.0f kt column, target %.0f%%: %s' % (curve[i][0], curve[i][1] * 100, why))
        return x

    x = solve_all([1.0] * n)
    lt, dt = fit.set_tables(lrows, lift, drows, drag, cols, x, sd, nd=4)
    out = {}
    for name, t in (('lift', lt), ('drag', dt)):
        out[name] = [['A/S'] + [H.Raw(A.kt_key(c)) for c in t[0][1:]]] + [list(row) for row in t[1:]]

    print('\nThe tables as written, %.0f kg (%.0f lb), sea level, 15 C, trim6 (no sideslip below %.0f kt, wings level from it):' % (
        wmid, wmid / LB_TO_KG, wingsLevelFrom))
    print('    kt   target   rig   coll   pitch')
    g = (3.0, ch, 0.0)
    for kt, tq in curve:
        t = fit.level(kt, wmid, g)
        if t['ok']:
            g = t['x']
        print('  %5.1f  %5.1f%%  %5.1f%%  %.3f  %+5.1f %s' % (kt, tq * 100, t['tq'] * 100, t['coll'], t['pitch'], '' if t['ok'] else 'NO'))
        if not t['ok']:
            problem('the written tables do not trim at %.0f kt: %s' % (kt, t['why']))
        elif abs(t['tq'] - tq) > TQ_TOL:
            problem('the written tables take %.1f%% at %.0f kt, target %.1f%%' % (t['tq'] * 100, kt, tq * 100))
    for kt in sorted(extraCols):
        t = fit.level(kt, wmid, g)
        if t['ok']:
            g = t['x']
        print('  %5.1f  (extr)  %5.1f%%  %.3f  %+5.1f %s' % (kt, t['tq'] * 100, t['coll'], t['pitch'], '' if t['ok'] else 'NO'))
        if not t['ok'] and kt <= 160:
            problem('the extrapolated %.0f kt column does not trim: %s' % (kt, t['why']))
    print('Hovers:')
    #Started where the solve started them: the heaviest also trims stalled, just past the peak
    for (w, tq), c in zip(hover, colls + [peak - 0.02]):
        t = fit.hover_trim(w, (3.0, c, 0.0))
        print('  %7.0f kg (%6.0f lb)  target %5.1f%%  rig %5.1f%% at %.3f %s' % (
            w, w / LB_TO_KG, tq * 100, t['tq'] * 100, t['coll'], '' if t['ok'] else 'NO TRIM'))
        if not t['ok']:
            problem('%.0f lb does not trim in the hover: %s' % (w / LB_TO_KG, t['why']))
        elif abs(t['tq'] - tq) > TQ_TOL * 2:
            problem('%.0f lb hovers at %.1f%%, target %.1f%%' % (w / LB_TO_KG, t['tq'] * 100, tq * 100))
    out['problems'] = list(PROBLEMS)
    return out


def write(result, log):
    """Both tables into the main rotor's class in the pack, logged. {table: cells changed}."""
    path = os.path.join(E.AH64_CONFIG, ROTOR_FILE)
    return {key: H.write_table(path, key, result[name], log, ('%.3f', '%.4f'), where=('type', 'main'))
            for key, name in (('liftCoefTable', 'lift'), ('dragCoefTable', 'drag'))}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--targets', required=True, help='the aircraft\'s targets file')
    ap.add_argument('--log', required=True, help='the file every write to the pack is logged to')
    ap.add_argument('--peak-margin', type=float, default=PEAK_MARGIN)
    ap.add_argument('--etl-drop', type=float, default=0.05)
    ap.add_argument('--extra-cols', nargs='+', type=float, default=[180.0],
                    help='kt, columns past the curve, extrapolated rather than fitted (default 180)')
    ap.add_argument('--wings-level-from', type=float, default=40.0, help='kt: below it the trim holds no sideslip, from it wings level')
    a = ap.parse_args()
    targets = T.load_targets(a.targets)
    c = targets['cond']
    if 'bc' not in c or 'cg' not in c:
        raise SystemExit('The targets file needs bc and cg')
    r = run(A.Airframe(c['bc'], c['cg']), targets, a.peak_margin, a.etl_drop, a.extra_cols, a.wings_level_from)
    for key, n in write(r, a.log).items():
        print('%s: %s[] (type main) written, %d cell%s changed, logged to %s' % (ROTOR_FILE, key, n, '' if n == 1 else 's', a.log))
    if r['problems']:
        print('\n%d PROBLEM%s - these tables are not a good fit:' % (len(r['problems']), '' if len(r['problems']) == 1 else 'S'))
        for p in r['problems']:
            print('  - ' + p)
        sys.exit(1)
    print('\nFit OK: every point within %.1f%%.' % (TQ_TOL * 100))


if __name__ == '__main__':
    main()
