"""The shared-axis solve (docs/TUNING_LOOP_PLAN.md, section 4): the settings with no airspeed in them on one step's axis
(scales.py) moved together, each miss split between them by how far each moves it; then the setting by airspeed on that
axis takes what is left at each speed.

Run it:  set BMKHS_CONFIG=<pack>\\config\\bmkhs_config
         python python/dev/axisfit.py --step 3 --targets python/dev/fits/<pack>_targets.txt --wings-level-from 20 --log <file>

    step  axis         scales                                         read against
    3     pitch        top CL, top CM, stabilator lift, wings lift    the nose attitude, every targets speed that gives one
    4     front drag   top CD, side CD; then drag_trim.py's rows      the torque at max range speed, each maxRangeAlt
    5     side         side CL; then sidefit.py's rows                the sideslip from --wings-level-from
    6     yaw          fin lift, side CM                              no tail rotor: holds from noTailRotorFrom, not below

Each pass moves every scale SENS_STEP on its own and reads every number again with the rest in place: its sensitivities.
The scales then move together by the least-squares step on the misses, each over its tolerance; with one number and several
scales, each takes the miss in proportion to how far it moves it. A step that does not shrink the misses is halved, up to
HALVINGS times. It ends SETTLED (every number inside its tolerance) or STOPPED (the misses stop shrinking, a number loses its
trim, or a scale would reach 0, which turns its source's shape over). Step 6 moves the scales along that step until the
heading holds at the first targets speed from noTailRotorFrom, then halves back to where it just holds; the speed below
is checked not to hold.

Every scale stays inside its limits (limits.py: published section and fuselage data). A scale at a limit that the step
would push past is held there and the rest solved again without it; a step that puts a fuselage measure outside its span
is halved. Where it stops, each scale at its limit is named with the limit and its source.

The scales reached are written into the pack (scales.write), every change logged to --log, then the setting by airspeed is
fitted and written on top (steps 4 and 5). There the scales' best fit over every speed is where they stop, and the step is
judged after the setting by airspeed; only a scale turning over, or nothing trimming, stops it before. --check solves and
prints everything, the setting by airspeed on the rig too, and writes nothing. Exit 1 when a number misses at the end.
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
import engine as E  # noqa: E402 - reads BMKHS_CONFIG at import
import airframe as A  # noqa: E402
import trim6 as T  # noqa: E402
import tailfit as TF  # noqa: E402
import drag_trim as DT  # noqa: E402
import sidefit as SF  # noqa: E402
import diagnose as D  # noqa: E402
import scales as S  # noqa: E402
import limits as L  # noqa: E402

SENS_STEP = 0.05  # a scale's fractional move to read its sensitivity
EDGE = 1e-9  # a scale this close to its limit is at it
PASS_MAX = 10
HALVINGS = 5
RIDGE = 1e-9  # of the largest diagonal: the step stays solvable when a scale moves nothing (then it does not move)
ONSET_DOUBLINGS = 6  # step 6: the step along the sensitivities doubled this often at most to find where it holds
ONSET_HALVINGS = 10  # then halved back this often to where it just holds

STEPS = {3: ('pitch axis', ['top CL', 'top CM', 'stabilator lift', 'wings lift']),
         4: ('front drag', ['top CD', 'side CD']),
         5: ('side axis', ['side CL']),
         6: ('yaw axis', ['fin lift', 'side CM'])}


class Ctx:
    def __init__(self, af, targets, gwt, rho, pa, fat, wlf):
        self.af, self.targets, self.gwt, self.rho, self.pa, self.fat, self.wlf = af, targets, gwt, rho, pa, fat, wlf
        self.chartTop = max(TF.powered(targets))


def numbers(step, c):
    """[(label, got or None, want, tol)] of the step's numbers on the rig as it is."""
    rows = c.targets['rows']
    if step == 4:
        out = []
        for alt, kt, tq in DT.targets_by_alt(c.targets):
            t = DT.torque_at(c.af, alt, kt, c.gwt, c.fat, c.wlf)
            out.append(('%5.0f ft %5.1f kt torque' % (alt, kt), t['tq'] if t['ok'] else None, tq, D.TORQUE_TOL))
        return out
    col, key = ('pitch', 'pitch') if step == 3 else ('sideslip', 'beta')
    kts = [kt for kt, r in sorted(rows.items()) if r.get(col) is not None and kt <= c.chartTop + 1e-6
           and (step == 3 or kt >= c.wlf)]
    if not kts:
        return []
    trims = T.sweep(c.af, kts, c.gwt, c.rho, c.pa, c.wlf)
    return [('%3.0f kt %s' % (kt, 'nose attitude' if step == 3 else 'sideslip'), trims[kt][key] if trims[kt]['ok'] else None,
             rows[kt][col], D.ANGLE_TOL) for kt in kts]


def read(step, c, s):
    with S.tried(c.af, s):
        return numbers(step, c)


def cost(nums, live):
    return sum(((nums[k][1] - nums[k][2]) / nums[k][3]) ** 2 for k in live)


def lsq(J, r):
    """The least-squares step on J (numbers by scales) for r: (J'J + RIDGE)x = J'r."""
    n = len(J[0])
    M = [[sum(J[k][i] * J[k][j] for k in range(len(J))) for j in range(n)] for i in range(n)]
    ridge = RIDGE * max([M[i][i] for i in range(n)] + [1e-30])
    for i in range(n):
        M[i][i] += ridge
    return A._solve(M, [sum(J[k][i] * r[k] for k in range(len(J))) for i in range(n)])


def fmt_scales(s):
    return '  '.join('%s x%.4f' % (n, v) for n, v in s.items())


def at_limit(n, v, b):
    """How a scale sits on its limit (limits.bounds' entry b), '' when it does not."""
    lo, hi, why = b
    if v >= hi - EDGE:
        return '%s x%.4f, its highest: %s' % (n, v, why)
    if v <= lo + EDGE:
        return '%s x%.4f, its lowest: %s' % (n, v, why)
    return ''


def limit_note(s, B):
    lines = [x for x in (at_limit(n, v, B[n]) for n, v in s.items()) if x]
    return '; at its limit: %s' % '; '.join(lines) if lines else ''


def bounded_step(J, r, names, s, B):
    """The least-squares step with each scale at a limit that it would push past held where it is, the rest solved again
    without it. ({name: fractional move}, [the held scales' limits]); None for the move when nothing is left free."""
    free, held = list(names), []
    while free:
        cols = [names.index(n) for n in free]
        dx = lsq([[row[j] for j in cols] for row in J], r)
        if dx is None:
            return None, held
        d = dict.fromkeys(names, 0.0)
        d.update(zip(free, dx))
        out = [n for n in free if (d[n] > 0.0 and s[n] >= B[n][1] - EDGE) or (d[n] < 0.0 and s[n] <= B[n][0] + EDGE)]
        if not out:
            return d, held
        held += [at_limit(n, s[n], B[n]) for n in out]
        free = [n for n in free if n not in out]
    return None, held


def settle(step, c):
    """(scales, the numbers on them, 'SETTLED' or 'STOPPED', why)."""
    names = STEPS[step][1]
    s = {n: 1.0 for n in names}
    base = read(step, c, s)
    D.say('pass 0: %s' % ', '.join('%s %s' % (l.strip(), 'no trim' if g is None else '%.3f for %.3f' % (g, w)) for l, g, w, _ in base))
    for p in range(1, PASS_MAX + 1):
        live = [k for k, n in enumerate(base) if n[1] is not None]
        if not live:
            return s, base, 'STOPPED', 'no number trims'
        if all(abs(base[k][1] - base[k][2]) <= base[k][3] for k in live):
            return s, base, 'SETTLED', ''
        J = {k: [None] * len(names) for k in live}
        for j, n in enumerate(names):
            moved = read(step, c, dict(s, **{n: s[n] * (1.0 + SENS_STEP)}))
            for k in live:
                if moved[k][1] is not None:
                    J[k][j] = (moved[k][1] - base[k][1]) / base[k][3] / SENS_STEP
            D.say('pass %d: %s moved %+.0f%%: %s' % (p, n, SENS_STEP * 100, ', '.join(
                'no trim' if J[k][j] is None else '%+.4f' % J[k][j] for k in live)))
        #A number that loses its trim when a scale moves has no sensitivity to it: it is left out of this pass's step, and
        #still judged by the misses the step leaves
        used = [k for k in live if None not in J[k]]
        if not used:
            return s, base, 'STOPPED', 'every number loses its trim when a scale moves'
        B = L.bounds(c.af, s, c.targets)
        d, held = bounded_step([J[k] for k in used], [(base[k][2] - base[k][1]) / base[k][3] for k in used], names, s, B)
        if d is None:
            return s, base, 'STOPPED', ('every scale that moves a miss is at its limit: %s' % '; '.join(held)
                                        if held else 'the sensitivities give no step')
        was, why = cost(base, live), 'the misses stop shrinking'
        for h in range(HALVINGS + 1):
            t = 0.5 ** h
            new = {n: min(max(s[n] * (1.0 + t * d[n]), B[n][0]), B[n][1]) for n in names}
            flat = [n for n in names if new[n] <= 0.0]
            if flat:
                why = '%s would go to %.4f, turning its source\'s shape over' % (flat[0], new[flat[0]])
                continue
            bad = L.outside(c.af, new, s, c.targets)
            if bad:
                why = 'the step puts the fuselage outside its published span: %s' % '; '.join(bad)
                continue
            nums = read(step, c, new)
            lost = [nums[k][0].strip() for k in live if nums[k][1] is None]
            if lost:
                why = 'the step loses the trim at %s' % ', '.join(lost)
                continue
            if cost(nums, live) < was:
                s, base = new, nums
                D.say('pass %d: %s; misses %s' % (p, fmt_scales(s), ', '.join(
                    '%+.3f' % (g - w) if g is not None else 'no trim' for _, g, w, _ in base)))
                break
        else:
            return s, base, 'STOPPED', why + limit_note(s, B)
    return s, base, 'STOPPED', 'not settled in %d passes' % PASS_MAX + limit_note(s, L.bounds(c.af, s, c.targets))


def onset(c):
    """Step 6. (scales, {kt: no tail row} at the speed it must hold from and the one below, 'SETTLED' or 'STOPPED', why)."""
    names = STEPS[6][1]
    frm = c.targets['cond'].get('noTailRotorFrom')
    if frm is None:
        return {}, {}, 'STOPPED', 'the targets file gives no noTailRotorFrom'
    kts = [kt for kt in sorted(c.targets['rows']) if kt >= c.wlf and kt > 0.0]
    at = next((kt for kt in kts if kt >= frm), None)
    below = max([kt for kt in kts if kt < at], default=None) if at is not None else None
    if at is None:
        return {}, {}, 'STOPPED', 'no targets speed from %.0f kt' % frm
    probe = [kt for kt in (below, at) if kt is not None]

    def look(s):
        with S.tried(c.af, s):
            return D.no_tail_at(c.af, probe, c.gwt, c.rho, c.pa, c.wlf)

    s = {n: 1.0 for n in names}
    rows = look(s)
    if rows[at]['leftYaw'] is None:
        return s, rows, 'STOPPED', '%.0f kt does not trim with the tail rotor either' % at
    if rows[at]['holds']:
        if below is not None and rows[below]['holds']:
            return s, rows, 'STOPPED', 'it holds at %.0f kt already: less fin lift is not fitted yet' % below
        return s, rows, 'SETTLED', ''
    if rows[at]['trim']['ok']:
        return s, rows, 'STOPPED', '%.0f kt trims with no tail rotor and is not stable in yaw' % at
    held = []
    #Each round goes along the step until it holds or a scale reaches its limit; that scale is held there and the
    #rest go on in the next round
    for _ in range(len(names) + 1):
        left = rows[at]['leftYaw']
        if left is None:
            return s, rows, 'STOPPED', '%.0f kt does not trim with the tail rotor either at %s' % (at, fmt_scales(s))
        B = L.bounds(c.af, s, c.targets)
        J = []
        for n in names:
            moved = look(dict(s, **{n: s[n] * (1.0 + SENS_STEP)}))[at]
            J.append(((moved['leftYaw'] or 0.0) - left) / SENS_STEP)
            D.say('%s moved %+.0f%%: the yaw left over at %.0f kt %+.0f Nm per unit' % (n, SENS_STEP * 100, at, J[-1]))
        d, h = bounded_step([J], [-left], names, s, B)
        held += [x for x in h if x not in held]
        if d is None or not any(d.values()):
            return s, rows, 'STOPPED', '%.0f kt does not hold: %s' % (at, '; '.join(held) if held else
                                                                     'neither %s moves the yaw left over' % ' nor '.join(names))
        ray = lambda t, s=s, d=d: {n: s[n] * (1.0 + t * d[n]) for n in names}
        #The farthest along the step every scale stays inside its limits
        tmax = min(((B[n][1] if d[n] > 0.0 else B[n][0]) / s[n] - 1.0) / d[n] for n in names if d[n])
        lo, hi, t = 0.0, None, min(1.0, tmax)
        for _ in range(ONSET_DOUBLINGS + 1):
            if any(v <= 0.0 for v in ray(t).values()):
                return s, rows, 'STOPPED', 'a scale reaches 0 before %.0f kt holds: %s' % (at, fmt_scales(ray(t)))
            r = look(ray(t))
            D.say('along the step x%.3g: %s; %.0f kt %s' % (t, fmt_scales(ray(t)), at, 'holds' if r[at]['holds'] else 'does not hold'))
            if r[at]['holds']:
                hi, rows = t, r
                break
            if t >= tmax:
                break
            lo, t = t, min(t * 2.0, tmax)
        if hi is not None:
            break
        if t < tmax:
            return ray(lo), r, 'STOPPED', '%.0f kt does not hold at %s' % (at, fmt_scales(ray(lo)))
        s, rows = ray(tmax), r
    else:
        return s, rows, 'STOPPED', '%.0f kt does not hold%s' % (at, limit_note(s, L.bounds(c.af, s, c.targets)))
    for _ in range(ONSET_HALVINGS):
        mid = 0.5 * (lo + hi)
        r = look(ray(mid))
        if r[at]['holds']:
            hi, rows = mid, r
        else:
            lo = mid
    s = ray(hi)
    D.say('just holds at %.0f kt: %s' % (at, fmt_scales(s)))
    if below is not None and rows[below]['holds']:
        return s, rows, 'STOPPED', 'it holds at %.0f kt too, the speed below' % below
    return s, rows, 'SETTLED', ''


def main():
    ap = T.args(argparse.ArgumentParser(description=__doc__.split('\n')[0]))
    ap.add_argument('--step', type=int, required=True, choices=sorted(STEPS))
    ap.add_argument('--log', help='the file every write to the pack is logged to')
    ap.add_argument('--check', action='store_true', help='solve and print, the setting by airspeed too; write nothing')
    a = ap.parse_args()
    if not a.targets:
        raise SystemExit('axisfit needs --targets')
    if not a.check and not a.log:
        raise SystemExit('axisfit needs --log, or --check to write nothing')
    af, targets, gwt, pa, rho = T.setup(a)
    fat = a.fat if a.fat is not None else targets['cond'].get('fat', 15.0)
    c = Ctx(af, targets, gwt, rho, pa, fat, a.wings_level_from)
    name, names = STEPS[a.step]
    D.say('step %d, %s: %s; %.0f kg, %.0f ft, %.0f C, wings level from %.0f kt' % (a.step, name, ', '.join(names), gwt, pa, fat, c.wlf))
    print('Limits (limits.py), as a factor on the pack as it is:')
    for n, (lo, hi, why) in L.bounds(af, {n: 1.0 for n in names}, targets).items():
        print('  %-16s x%.4f to x%.4f   %s' % (n, lo, hi, why))
    byAirspeed = a.step in (4, 5)
    if a.step == 6:
        s, rows, state, why = onset(c)
    else:
        s, nums, state, why = settle(a.step, c)
    #Steps 4 and 5: where the scales stop is their best fit over every speed; the setting by airspeed takes the rest and
    #the step is judged after it. Only a scale that would turn over, or no number trimming, stops the step there.
    stop = state != 'SETTLED' and not (byAirspeed and state == 'STOPPED' and 'shape over' not in why and why != 'no number trims')
    problems = ['%s: %s' % (state, why)] if stop else []

    print('\nScales, on the pack as it was:')
    for n, v in s.items():
        print('  %-16s x%.4f' % (n, v))
    if byAirspeed and state != 'SETTLED':
        print('  their best fit over every speed: %s' % why)
    if a.step == 6:
        for kt, r in sorted(rows.items()):
            print('  no tail rotor %3.0f kt: %s' % (kt, 'holds' if r['holds'] else 'does not hold'))

    def table(nums, head):
        print('\n  %-26s %9s %9s %9s   %s' % ('number', 'target', 'rig', 'error', head))
        for l, g, w, tol in nums:
            print('  %-26s %9.3f %9s %9s%s' % (l, w, 'no trim' if g is None else '%.3f' % g, '' if g is None else '%+.3f' % (g - w),
                                              '' if g is not None and abs(g - w) <= tol else '  MISS'))

    if a.step != 6:
        table(nums, 'on the scales')
    S.apply(af, s)
    if a.step == 4 and not stop:
        r = DT.fit(af, targets, gwt, fat, c.wlf, D.say)
        problems += r['problems']
    elif a.step == 5 and not stop:
        out = SF.fit(af, targets, gwt, rho, pa, c.wlf)
        problems += ['%.0f kt does not solve: %s' % (kt, t['why']) for kt, _, _, t, ok, _ in out if not ok]
    if byAirspeed and not stop:
        nums = numbers(a.step, c)
        table(nums, 'and %s by airspeed' % ('drag_trim.py' if a.step == 4 else 'sidefit.py'))
        problems += ['%s %s for %.3f' % (l.strip(), 'no trim' if g is None else '%.3f' % g, w)
                     for l, g, w, tol in nums if g is None or abs(g - w) > tol]
    if a.check:
        print('\n--check: nothing written.%s' % ''.join('\n  - ' + p for p in problems))
        sys.exit(1 if problems else 0)
    for n, v in s.items():
        if abs(v - 1.0) > 1e-12:
            k = S.write(n, v, a.log)
            print('%s written, %d cell%s changed' % (n, k, '' if k == 1 else 's'))
    if a.step == 4 and not stop:
        k = DT.write(r['table'], a.log)
        print('fuselageFront dragCoefTable[] written, %d cell%s changed' % (k, '' if k == 1 else 's'))
    elif a.step == 5 and not stop:
        k = SF.write(out, a.log)
        print('sideForceCorrection[] written, %d cell%s changed' % (k, '' if k == 1 else 's'))
    print('Every write logged to %s' % a.log)
    if problems:
        print('\n%d PROBLEM%s - written as reached:' % (len(problems), '' if len(problems) == 1 else 'S'))
        for p in problems:
            print('  - ' + p)
        sys.exit(1)
    print('\nSETTLED: every number inside its tolerance.')


if __name__ == '__main__':
    main()
