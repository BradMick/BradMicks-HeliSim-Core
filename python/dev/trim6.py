"""Six-axis level trim on the rig - every force and every moment balanced at once.

airframe.py's trim balances the forces in the pitch plane (and the pitching moment, given --bc and
--cg). This one closes all six equations - three forces, three moments - in steady level flight, so
it answers what the pilot would be holding: pitch attitude, bank, sideslip, collective, both cyclics
and the pedal. Seven unknowns against six equations: one is held, and the rest are solved.

    hold bank=0    wings level, ball centered: the sideslip and pedal the aircraft takes (forward flight)
    hold beta=0    no sideslip: the bank it hangs at (the hover - there is no airflow to slip in)
    hold pedal=x   a pedal position: the sideslip and bank it gives

Run it:  set BMKHS_CONFIG=<pack>\\config\\bmkhs_config
         python python/dev/trim6.py --targets python/dev/fits/<pack>_targets.txt
         python python/dev/trim6.py --gwt 8165 --bc -0.002 -0.725 1.395 --cg 0.002 1.952 -0.895 --kt 90
         python python/dev/trim6.py --targets <file> --kt 98 --hold pedal=-0.15

With --targets and no --kt it trims every speed in the targets file - the hover at no sideslip,
forward flight wings level from --wings-level-from - and prints the rig beside the real numbers.
This is the check to run after every change to the pack: it shows every target at once.

The targets file (fits/<pack>_targets.txt) holds the real aircraft's numbers the fit is solved
against: first the conditions as `name = value` lines, then one table, a row per airspeed. A `-`
is a number the aircraft's data does not give. See the AH-64D's for the columns; the guide's
"The rates, the targets file and the tools" explains each.

Speeds are trimmed in order from the hover, each from the one before, so no starting guess is
needed. A speed that will not trim prints NO and why: which control is at or past its stop, and
which force or moment is left over. The aircraft cannot hold level flight there as its tables stand.

Out of ground effect only, as the rig is. If this file and the SQF ever disagree, the SQF is right.
"""
import argparse
import contextlib
import math
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
import engine as E  # noqa: E402 - reads BMKHS_CONFIG at import
import airframe as A  # noqa: E402

NAMES = ['pitch', 'bank', 'beta', 'coll', 'cyc', 'cycLR', 'pedal']
#finite-difference steps and the largest change one Newton step may make, per unknown
_H = [1e-3, 1e-3, 1e-3, 1e-5, 1e-5, 1e-5, 1e-5]
_STEP = [4.0, 4.0, 4.0, 0.15, 0.15, 0.15, 0.25]
TABLE_COLS = ['kt', 'sideslip', 'bank', 'pedal', 'torque', 'pitch', 'cycFwd', 'cycLeft']


# ---------------------------------------------------------------------------------------------
# The targets file
# ---------------------------------------------------------------------------------------------

LB_TO_KG = 0.45359237
RATES = (('pitchRate', 'main'), ('rollRate', 'main'), ('yawRate', 'tail'))  # the turn rates the tools tune to, each in its rotor's class in the pack
GONE = ('ratePitch', 'rateRoll', 'rateYawHover')  # the targets file's until 2026-12-27
LISTS = ('hover', 'curve', 'maxRangeAlt', 'maxRangeShare', 'maxRangeTorqueShare', 'pedalCurve')  # conditions that are lists even with one entry


def _token(t):
    """A condition's value: a number, a weight with an lb suffix in kg, or a:b as [a, b]."""
    if ':' in t:
        return [_token(p) for p in t.split(':')]
    if t.lower().endswith('lb'):
        return float(t[:-2]) * LB_TO_KG
    return float(t)


def load_targets(path):
    """{'cond': {name: value or [values]}, 'rows': {kt: {column: value or None}}} from a targets file. Each row's
    torque is read off the power curve (curve = kt:torque% ...), the one place torque is given; a row past the
    curve's last speed has none."""
    cond, rows, cols = {}, {}, None
    with open(path, encoding='utf-8') as f:
        for line in f:
            line = line.split('#')[0].strip()
            if not line:
                continue
            if '=' in line:
                k, v = (s.strip() for s in line.split('=', 1))
                vals = [_token(x) for x in v.split()]
                cond[k] = vals if k in LISTS or len(vals) != 1 else vals[0]
            elif cols is None:
                cols = line.split()
            else:
                vals = line.split()
                row = {c: (None if v == '-' else float(v)) for c, v in zip(cols, vals)}
                rows[row['kt']] = row
    moved = [k for k in GONE + tuple(k for k, _ in RATES) if k in cond]
    if moved:
        raise SystemExit('%s: %s - the rates are the pack\'s now: pitchRate and rollRate in the main rotor, yawRate in the tail, helisim_simpleRotor.hpp' % (path, ', '.join(moved)))
    if cols and 'torque' in cols:
        raise SystemExit('%s: torque is given by curve = kt:torque%% ..., not a column' % path)
    curve = cond.get('curve')
    for kt, r in rows.items():
        #Past the curve's last speed: no torque, as a "-"
        r['torque'] = E.math_linear_interp(curve, kt)[1] if curve and kt <= curve[-1][0] else None
    return {'cond': cond, 'rows': rows}


def target_at(targets, col, kt):
    """The targets' `col` at kt, on the straight line between the speeds that give one."""
    pts = [[k, r[col]] for k, r in sorted(targets['rows'].items()) if r.get(col) is not None]
    if not pts:
        raise SystemExit('The targets file gives no ' + col)
    return E.math_linear_interp(pts, kt)[1]


def conditions(a, targets):
    """Weight, air and the two model points, from the command line or the targets file."""
    c = targets['cond'] if targets else {}
    gwt = a.gwt if a.gwt is not None else c.get('gwt')
    if gwt is None:
        raise SystemExit('Give --gwt, or a --targets file with gwt')
    pa = a.pa if a.pa is not None else c.get('pa', 0.0)
    fat = a.fat if a.fat is not None else c.get('fat', 15.0)
    bc = a.bc or c.get('bc')
    cg = a.cg or c.get('cg')
    if bc is None or cg is None:
        raise SystemExit('Six-axis trim needs moments: give --bc and --cg (boundingCenter and getCenterOfMass), or a targets file with them')
    return gwt, pa, A.density(pa, fat), list(bc), list(cg)


# ---------------------------------------------------------------------------------------------
# The trim
# ---------------------------------------------------------------------------------------------

def level_state(V, pitch, bank, beta):
    """Model-space velocity (m/s) and the direction of gravity for level flight at V with the nose pitched,
    the aircraft banked and the air meeting it at sideslip beta (deg, + = from the right)."""
    th, ph, be = math.radians(pitch), math.radians(bank), math.radians(beta)
    a_, b_ = math.sin(th), math.cos(ph) * math.cos(th)
    c_ = math.tan(be) * math.sin(ph) * math.cos(th)
    #Level flight path: the angle of attack that pitch, bank and sideslip leave
    al = (math.atan2(a_, b_) - math.asin(max(-1.0, min(1.0, c_ / math.hypot(a_, b_))))) if V > 0.0 else 0.0
    vel = [V * math.sin(be), V * math.cos(be) * math.cos(al), -V * math.cos(be) * math.sin(al)]
    down = [math.sin(ph) * math.cos(th), -math.sin(th), -math.cos(ph) * math.cos(th)]
    return vel, down


def residual(af, x, V, gwt, rho, pa):
    """The six equations, each over the weight: forces with gravity, then moments."""
    W = gwt * E.GRAVITY
    vel, down = level_state(V, x[0], x[1], x[2])
    F, M, _ = af.forces(vel, x[4], x[5], x[6], x[3], rho, pa, gwt=gwt)
    return [(F[i] + W * down[i]) / W for i in range(3)] + [M[i] / W for i in range(3)]


def newton(res, x, h, step, tol=1e-8, iters=80):
    """Damped Newton on a square system: res(x) -> residuals, h the finite-difference step and `step` the
    largest change one iteration may make, per unknown. Returns (x, residuals)."""
    n = len(x)
    worst = lambda r: max(abs(v) for v in r)
    r0 = res(x)
    for _ in range(iters):
        if worst(r0) < tol:
            break
        J = []
        for i in range(n):
            xx = list(x)
            xx[i] += h[i]
            J.append([(p - q) / h[i] for p, q in zip(res(xx), r0)])
        dx = A._solve([[J[k][e] for k in range(n)] for e in range(n)], [-v for v in r0])
        if dx is None:
            break
        #No step larger than the unknown can take, then the longest step that still closes the balance
        s = min([1.0] + [step[i] / abs(dx[i]) for i in range(n) if abs(dx[i]) > step[i]])
        for _ in range(8):
            xn = [a + s * b for a, b in zip(x, dx)]
            rn = res(xn)
            if worst(rn) < worst(r0):
                break
            s *= 0.5
        x, r0 = xn, rn
    return x, r0


def solve(af, kt, gwt, rho, pa, hold, guess):
    """Trim at kt with the `hold` unknown fixed ({name: value}). Returns the trim as a dict, 'ok' False
    when it did not close or a control is past its travel, and 'why' says which."""
    V = kt * A.KNOTS_TO_MPS
    free = [i for i in range(7) if NAMES[i] not in hold]
    x = list(guess)
    for k, v in hold.items():
        x[NAMES.index(k)] = v

    def res(y):
        z = list(x)
        for k, i in enumerate(free):
            z[i] = y[k]
        return residual(af, z, V, gwt, rho, pa)
    y, r0 = newton(res, [x[i] for i in free], [_H[i] for i in free], [_STEP[i] for i in free])
    for k, i in enumerate(free):
        x[i] = y[k]
    W = gwt * E.GRAVITY
    vel, down = level_state(V, x[0], x[1], x[2])
    F, M, tq, parts = af.forces(vel, x[4], x[5], x[6], x[3], rho, pa, parts=True, gwt=gwt)
    out = dict(zip(NAMES, x))
    out.update(ok=max(abs(v) for v in r0) < 1e-5 and 0.0 <= x[3] <= 1.0 and all(abs(x[i]) <= 1.0 for i in (4, 5, 6)),
               left=max(abs(v) for v in r0), kt=kt, tq=tq, ball=F[0] / W, vel=vel, parts=parts, x=list(x))
    out['why'] = '' if out['ok'] else A.why_no_trim(controls(*x[3:]), r0, W, 1e-5)
    return out


def controls(coll, cyc, cycLR, pedal):
    """The four controls and their stops, as airframe.why_no_trim takes them."""
    return [('collective', coll, 0.0, 1.0), ('forward stick', cyc, -1.0, 1.0), ('left stick', cycLR, -1.0, 1.0), ('pedal', pedal, -1.0, 1.0)]


def sweep(af, kts, gwt, rho, pa, wingsLevelFrom=40.0, guess=None):
    """Trims at each speed of kts, marched up from the hover so each starts from the one before:
    no sideslip below wingsLevelFrom, wings level from there. {kt: trim}."""
    x = list(guess or [0.0, -2.0, 0.0, 0.6, 0.0, 0.0, 0.0])
    out, kt, banked = {}, 0.0, True
    top = max(kts)
    while kt <= top + 1e-9:
        if kt < wingsLevelFrom:
            t = solve(af, kt, gwt, rho, pa, {'beta': 0.0}, x)
        else:
            if banked:
                #Leaving the hover's hold: the bank is taken out in steps and the sideslip let go
                b0 = x[1]
                for k in (0.75, 0.5, 0.25):
                    s = solve(af, kt, gwt, rho, pa, {'bank': b0 * k}, x)
                    if s['ok']:
                        x = s['x']
                banked = False
            t = solve(af, kt, gwt, rho, pa, {'bank': 0.0}, x)
        if t['ok']:
            x = t['x']
        if any(abs(kt - k) < 1e-6 for k in kts):
            out[kt] = t
        #From the speed just trimmed: kt - 5 can round under it and trim it again for ever
        last, kt = kt, kt + 5.0
        nxt = [k for k in kts if last < k < kt]
        if nxt:
            kt = min(nxt)
    return out


def at(af, kt, gwt, rho, pa, hold, wingsLevelFrom=40.0):
    """One trim at kt with `hold`, started from the standard trim marched up to that speed."""
    base = sweep(af, [kt], gwt, rho, pa, wingsLevelFrom)[kt]
    return solve(af, kt, gwt, rho, pa, hold, base['x'])


@contextlib.contextmanager
def tail_off(af):
    """The tail rotor out of the airframe while inside: no thrust and no power, a tail rotor drive failure."""
    keep = af.rotors
    af.rotors = [r for r in keep if r['type'].lower() != 'tail']
    try:
        yield af
    finally:
        af.rotors = keep


def no_tail(af, kts, gwt, rho, pa, wingsLevelFrom=40.0):
    """{kt: (trim with the tail, trim without it)}: each speed's standard trim, then the tail taken off and the trim solved
    again from it with the pilot's pedal where it was - pitch, bank, sideslip, collective and both cyclics free."""
    base = sweep(af, kts, gwt, rho, pa, wingsLevelFrom)
    out = {}
    with tail_off(af):
        for kt in kts:
            t = base[kt]
            out[kt] = (t, solve(af, kt, gwt, rho, pa, {'pedal': t['pedal']}, t['x']) if t['ok'] else t)
    return out


# ---------------------------------------------------------------------------------------------
# Reports
# ---------------------------------------------------------------------------------------------

def _real(row, col, fmt):
    v = row.get(col) if row else None
    return ' ' * len(fmt % 0.0) if v is None else fmt % v


def report(trims, targets=None):
    rows = targets['rows'] if targets else {}
    print('   kt | pitch (real)   | bank  (real) | sideslip (real) | pedal   (real)  | cyc fwd (real)  | cyc left (real) | coll  | torque (real)')
    for kt in sorted(trims):
        t, r = trims[kt], rows.get(kt)
        print('  %3.0f | %+6.2f (%s) | %+5.2f (%s) |  %+6.2f (%s)  | %+.3f (%s) | %+.3f (%s)  | %+.3f (%s)  | %.3f | %5.1f%% (%s) %s' % (
            kt, t['pitch'], _real(r, 'pitch', '%+5.1f'), t['bank'], _real(r, 'bank', '%+4.1f'), t['beta'], _real(r, 'sideslip', '%+4.1f'),
            t['pedal'], _real(r, 'pedal', '%+.3f'), t['cyc'], _real(r, 'cycFwd', '%+.2f'), t['cycLR'], _real(r, 'cycLeft', '%+.2f'),
            t['coll'], t['tq'] * 100, _real(r, 'torque', '%5.1f'), '' if t['ok'] else 'NO: ' + t['why']))


def args(ap):
    """The arguments every six-axis tool takes."""
    ap.add_argument('--targets', help='the aircraft\'s targets file: conditions and the real numbers by airspeed')
    ap.add_argument('--gwt', type=float, default=None, help='kg')
    ap.add_argument('--pa', type=float, default=None, help='pressure altitude, ft')
    ap.add_argument('--fat', type=float, default=None, help='air temperature, C')
    ap.add_argument('--bc', nargs=3, type=float, default=None, help='boundingCenter vehicle player')
    ap.add_argument('--cg', nargs=3, type=float, default=None, help='getCenterOfMass vehicle player')
    ap.add_argument('--wings-level-from', type=float, default=40.0, help='kt: below it the trim holds no sideslip, from it wings level')
    return ap


def torque_side(af):
    """The pedal held against the main rotor's torque: -1 left (counter-clockwise rotor), +1 right (clockwise)."""
    main = [r for r in af.rotors if r['type'].lower() == 'main'][0]
    return 1.0 if main['direction'].lower() == 'cw' else -1.0


def hover_pedal(af, margin):
    """The hover's pedal that leaves `margin` percent of the torque side's travel to its stop: 40 is -0.6 or +0.6."""
    return torque_side(af) * (1.0 - margin / 100.0)


def setup(a):
    """(airframe, targets or None, gwt, pa, rho) for parsed arguments. The targets' pedalMargin gives the
    hover's pedal, the pack's rotors the turn rates."""
    targets = load_targets(a.targets) if a.targets else None
    gwt, pa, rho, bc, cg = conditions(a, targets)
    af = A.Airframe(bc, cg)
    if targets:
        for k, kind in RATES:
            of = [r for r in af.rotors if r['type'].lower() == kind and k in r]
            if of:
                targets['cond'][k] = float(of[0][k])
    if targets and 'pedalMargin' in targets['cond']:
        hover = targets['rows'].get(0.0)
        if hover is None or hover.get('pedal') is not None:
            raise SystemExit('The targets file gives pedalMargin: it needs a 0 kt row with "-" for the pedal, which the margin sets')
        hover['pedal'] = hover_pedal(af, targets['cond']['pedalMargin'])
    return af, targets, gwt, pa, rho


if __name__ == '__main__':
    ap = args(argparse.ArgumentParser(description=__doc__.split('\n')[0]))
    ap.add_argument('--kt', type=float, nargs='*', default=None, help='airspeeds; default: the targets file\'s')
    ap.add_argument('--hold', default=None, help='name=value, one of ' + ' '.join(NAMES))
    ap.add_argument('--no-tail-rotor', action='store_true', help='each speed\'s trim, then the tail rotor taken off and the trim solved again')
    a = ap.parse_args()
    af, targets, gwt, pa, rho = setup(a)
    kts = a.kt or (sorted(targets['rows']) if targets else [0, 40, 70, 90, 120, 140])
    if a.no_tail_rotor:
        print('%.0f kg (%.0f lb), %.0f ft. No tail rotor: each speed\'s trim with the tail, then without it, the pedal held' % (
            gwt, gwt / LB_TO_KG, pa))
        print('   kt | with the tail: sideslip  bank | without: sideslip   bank   pitch   coll  cyc fwd  cyc left  torque')
        for kt, (w, t) in sorted(no_tail(af, [k for k in kts if k > 0.0], gwt, rho, pa, a.wings_level_from).items()):
            print('  %3.0f |              %+6.2f  %+5.2f | %s' % (kt, w['beta'], w['bank'], '         %+6.2f  %+6.2f  %+6.2f  %.3f  %+.3f   %+.3f   %5.1f%%' % (
                t['beta'], t['bank'], t['pitch'], t['coll'], t['cyc'], t['cycLR'], t['tq'] * 100) if t['ok'] else 'NO: ' + t['why']))
        raise SystemExit(0)
    if a.hold:
        k, v = a.hold.split('=')
        trims = {kt: at(af, kt, gwt, rho, pa, {k: float(v)}, a.wings_level_from) for kt in kts}
    else:
        trims = sweep(af, kts, gwt, rho, pa, a.wings_level_from)
    print('%.0f kg (%.0f lb), %.0f ft, density %.4f. Hold: %s' % (gwt, gwt / 0.45359237, pa, rho, a.hold or
          'no sideslip below %.0f kt, wings level from it' % a.wings_level_from))
    report(trims, targets)
    for kt in sorted(trims):
        if abs(trims[kt]['ball']) > 5e-4:
            print('  %3.0f kt: ball %+.4f g (lateral force over the weight - not centered at this hold)' % (kt, trims[kt]['ball']))
