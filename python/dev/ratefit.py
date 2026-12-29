"""The cyclic's lift tables, so full stick turns the aircraft at the pack author's rate at every collective and airspeed.

A rate is how fast the aircraft is turning one second after full stick goes in from level flight, deg/s, the SAS off, as
tailfit.py's is for the pedals. The net torque that takes is inertia x rate / time. There is no other reading of it.

pitchLiftCoefTable and rollLiftCoefTable (the main rotor's, helisim_simpleRotor.hpp) are the aircraft's pitch
and roll control power: the cyclic's coefficient by collective (rows) and airspeed (columns), each cell a pair, {-1 stick,
+1 stick}: {aft, forward} and {right, left}. The stick times it is the blades' lift coefficient change. The stick tilts the disc too, and the
tilt turns the aircraft by the thrust; what the thrust is off the weight's, Core makes up at the blades. The coefficient is what
is left to make up to the rate. No cell is under LEAST: the stick never works against itself.

Run it:  set BMKHS_CONFIG=<pack>\\config\\bmkhs_config
         python python/dev/ratefit.py --targets python/dev/fits/<pack>_targets.txt --check
         python python/dev/ratefit.py --targets python/dev/fits/<pack>_targets.txt --log <file>

It starts from the pack's own tables and solves the rows and columns they have. --check prints the pack as written and stops.
Otherwise both are written into the main rotor's class in helisim_simpleRotor.hpp, logged cell by cell (hpp.write_table).

From the pack's main rotor, helisim_simpleRotor.hpp:
  pitchRate, rollRate     the rates at full stick, both ways, at every collective and airspeed: the pack author's.

How:
1. At each airspeed the aircraft is in level flight. The collective goes to the row's and the stick from its trim to the stop, on
   Core's rigid body (sixdof.py). The rate is what the stick adds TF.RATE_SECS later to what the nose does without it.
2. Every cell is flown with the whole table in place, the tilt in it: as the nose swings the rotor reads the cells beside it.
   What each cell does to each flight is measured, and a row's cells are solved for together, the trims flown again each pass.
3. Solved is every cell within TF.RATE_TOL of the rate. A cell at LEAST and still over it is reported.

The collective on the floor has to keep its control. If a way comes out under both the rate and what the pack had, by more
than TF.RATE_TOL, nothing is written, exit 1: with the collective down there is nothing else to fly the aircraft with.

These tables move everything else the cyclic touches. After changing them: rotortables.py, then sidefit.py and
tailfit.py, then trim6.py and windtunnel.py. See the guide, "Refitting an aircraft, start to finish". One main
rotor only. If this file and the SQF ever disagree, the SQF is right.
"""
import argparse
import contextlib
import io
import os
import sys
from multiprocessing import Pool

sys.path.insert(0, os.path.dirname(__file__))
import engine as E  # noqa: E402 - reads BMKHS_CONFIG at import
import airframe as A  # noqa: E402
import trim6 as T  # noqa: E402
import sixdof as S  # noqa: E402
import tailfit as TF  # noqa: E402
import hpp as H  # noqa: E402

#axis, its table, the real trim stick's column in the targets, and what + and - stick do
AXES = (('pitch', 'pitchLiftCoefTable', 'cycFwd', 'forward', 'aft'), ('roll', 'rollLiftCoefTable', 'cycLeft', 'left', 'right'))
WAYS = ((0, 1.0), (0, -1.0), (1, 1.0), (1, -1.0))  # axis and stick: forward, aft, left, right
PASSES = 12  # the most goes over the table
STUCK = 2  # passes in a row that bring the misses down by less than a fiftieth, and it stops at the best
LEAST = 0.005  # the least a cell may be
SPAN = (LEAST, 0.25)  # the coefficients a cell may have
NUDGE = 0.002  # what a cell is moved by to see what it does to a flight
MOST_MOVE = 0.03  # the most a cell moves in a pass
EVEN = 700.0  # deg/s per unit: how much a bend in the table counts against the rates. An uneven table has a dead spot between its cells


def main_rotor(af):
    mains = [r for r in af.rotors if r['type'].lower() == 'main']
    if len(mains) != 1:
        raise SystemExit('ratefit fits one main rotor, this aircraft has %d' % len(mains))
    return mains[0]


def way(ax, s):
    return AXES[ax][3 if s > 0 else 4]


# ---------------------------------------------------------------------------------------------
# The tables
# ---------------------------------------------------------------------------------------------

def layout(main):
    """(airspeed columns kt, collective rows) of the pack's tables, the same for both."""
    got = []
    for ax in AXES:
        t = main.get(ax[1])
        if not t or not all(isinstance(c, list) and len(c) == 2 for r in t[1:] for c in r[1:]):
            raise SystemExit('%s[] has to be there, every cell a pair, {-1 stick, +1 stick}, by collective and airspeed' % ax[1])
        got.append(([round(v * A.MPS_TO_KNOTS, 1) for v in t[0][1:]], [r[0] for r in t[1:]]))
    if got[0] != got[1]:
        raise SystemExit('pitchLiftCoefTable[] and rollLiftCoefTable[] need the same rows and columns')
    return got[0]


def cells_of(main):
    """{(axis, way, row, column): coefficient}"""
    return {(ax, s, j, i): c[int(s > 0)] for ax, s in WAYS for j, r in enumerate(main[AXES[ax][1]][1:]) for i, c in enumerate(r[1:])}


def set_cells(main, cells):
    for (ax, s, j, i), v in cells.items():
        main[AXES[ax][1]][j + 1][i + 1][int(s > 0)] = v


def rows_of(main, ax):
    """An axis's table as written, header first."""
    kts, _ = layout(main)
    return [['A/S'] + kts] + [[r[0]] + [list(c) for c in r[1:]] for r in main[AXES[ax][1]][1:]]


# ---------------------------------------------------------------------------------------------
# One flight
# ---------------------------------------------------------------------------------------------

def rate(af, t, ax, s, gwt, rho, pa, coll=None):
    """How fast the stick turns the aircraft TF.RATE_SECS after it goes from the trim t to its stop, deg/s the way the stick goes,
    s + forward or left, the SAS off. coll: the collective put there with it; what the nose does by itself is taken off."""
    key, moved = ('pitchRate', 'rollRate')[ax], coll is not None and abs(coll - t['coll']) > 1e-6
    trimmed = S.held(dict(t, coll=coll) if moved else t, sas=False)

    def fly(size):
        def controls(sec, obs, b):
            c = list(trimmed(sec, obs, b))
            c[ax] = A.input_interp(s * size, c[ax])
            return tuple(c)
        return -s * S.fly(af, S.from_trim(t, t['kt']), controls, gwt, rho, pa, TF.RATE_SECS, every=TF.RATE_SECS)[-1][key]
    af.stickTrim = (t['cyc'], t['cycLR'])
    try:
        return fly(1.0) - (fly(0.0) if moved else 0.0)
    finally:
        af.stickTrim = None


_rig = {}


def _start(argv):
    """A worker's own rig, as the main one's."""
    with contextlib.redirect_stdout(io.StringIO()):
        a = args_all().parse_args(argv)
        af, _, gwt, pa, rho = T.setup(a)
    _rig.update(af=af, main=main_rotor(af), air=(gwt, rho, pa))


def _flown(job):
    """The rate of one flight. job: (cells, trim, axis, way, collective)"""
    cells, t, ax, s, coll = job
    set_cells(_rig['main'], cells)
    return rate(_rig['af'], t, ax, s, *_rig['air'], coll=coll)


def _row(job):
    """One side's row, at one collective: ((axis, way, row), each speed's miss, what each cell does to each flight,
    deg/s per unit). The collective holds through a flight and the speed the rotor reads does not, so a flight reads
    the cells of slower speeds too, and the next faster one."""
    cells, trims, (ax, s, j), coll, want = job
    own = [cells[ax, s, j, i] for i in range(len(trims))]

    def off(i, n=None):
        cells.update({(ax, s, j, m): v + (NUDGE if m == n else 0.0) for m, v in enumerate(own)})
        set_cells(_rig['main'], cells)
        return rate(_rig['af'], trims[i], ax, s, *_rig['air'], coll=coll) - want
    e = [off(i) for i in range(len(trims))]
    does = [[(off(i, n) - e[i]) / NUDGE if n <= i + 1 else 0.0 for n in range(len(trims))] for i in range(len(trims))]
    return (ax, s, j), e, does


# ---------------------------------------------------------------------------------------------
# The fit
# ---------------------------------------------------------------------------------------------

def bends(kts):
    """The rows of a second difference over the speeds, each summing to nothing: how far a cell is off the line of the two beside it."""
    out = []
    for i in range(1, len(kts) - 1):
        u, row = (kts[i] - kts[i - 1]) / (kts[i + 1] - kts[i - 1]), [0.0] * len(kts)
        row[i - 1], row[i], row[i + 1] = -(1.0 - u), 1.0, -u
        out.append(row)
    return out


def moves(own, beside, e, does, kts):
    """What a row's cells move by: least squares on the flights' misses, each cell in each flight that reads it, with a little against
    a bend in the row and in the column. beside: what the rows either side have there. A cell at LEAST that would go under it is left there and the rest solved again."""
    n, stay = len(own), set()
    while True:
        eq = []
        for i in range(n):
            row = [0.0] * n
            row[i] = 1e4 if i in stay else EVEN
            eq += [(does[i], -E.clamp(e[i], -30.0, 30.0)), (row, row[i] * ((LEAST if i in stay else beside[i]) - own[i]))]
        eq += [([EVEN * v for v in b], -EVEN * sum(v * x for v, x in zip(b, own))) for b in bends(kts)]
        a = [[sum(r[p] * r[q] for r, _ in eq) for q in range(n)] for p in range(n)]
        x = A._solve(a, [sum(r[p] * v for r, v in eq) for p in range(n)])
        under = {i for i in range(n) if own[i] + x[i] < LEAST - 1e-6} - stay
        if not under:
            return x
        stay |= under


def fit(af, want, gwt, rho, pa, wingsLevelFrom, pool):
    """(the cells, {key: miss} of the best pass)."""
    main = main_rotor(af)
    kts, colls = layout(main)
    cells, best, since = {k: E.clamp(v, *SPAN) for k, v in cells_of(main).items()}, None, 0
    for n in range(PASSES):
        set_cells(main, cells)
        trims = T.sweep(af, kts, gwt, rho, pa, wingsLevelFrom)
        lost = [kt for kt in kts if not trims[kt]['ok']]
        if lost:
            raise SystemExit('\nSTOPPED on pass %d, nothing written:\n%s' % (n + 1, '\n'.join('  %.0f kt has no trim: %s' % (kt, trims[kt]['why']) for kt in lost)))
        fly = [trims[kt] for kt in kts]
        got = pool.map(_row, [(cells, fly, (ax, s, j), c, want[ax]) for ax, s in WAYS for j, c in enumerate(colls)], chunksize=1)
        off = {(ax, s, j, i): v for (ax, s, j), e, _ in got for i, v in enumerate(e)}
        score = (sum(abs(e) >= TF.RATE_TOL for e in off.values()), sum(e * e for e in off.values()))
        worst = max(off, key=lambda k: abs(off[k]))
        print('Pass %2d: %d of %d within %g deg/s. The worst is %+.1f, %s at %.0f kt on %.2f collective.' % (
            n + 1, len(off) - score[0], len(off), TF.RATE_TOL, off[worst], way(*worst[:2]), kts[worst[3]], colls[worst[2]]), flush=True)
        since = 0 if best is None or score[1] < 0.98 * best[0][1] else since + 1
        if best is None or score[1] < best[0][1]:
            best = (score, dict(cells), off)
        if not score[0] or since >= STUCK:
            break
        was = dict(cells)
        for (ax, s, j), e, does in got:
            own = [cells[ax, s, j, i] for i in range(len(kts))]
            up, down = max(j - 1, 0), min(j + 1, len(colls) - 1)
            u = (colls[j] - colls[up]) / (colls[down] - colls[up])
            beside = [was[ax, s, up, i] * (1.0 - u) + was[ax, s, down, i] * u if up < j < down else 0.5 * (own[i] + was[ax, s, down if up == j else up, i]) for i in range(len(kts))]
            for i, x in enumerate(moves(own, beside, e, does, kts)):
                cells[ax, s, j, i] = E.clamp(own[i] + E.clamp(x, -MOST_MOVE, MOST_MOVE), *SPAN)
    _, cells, off = best
    cells = {k: round(v, 4) for k, v in cells.items()}
    set_cells(main, cells)
    return cells, {k: e for k, e in off.items() if abs(e) >= TF.RATE_TOL}


# ---------------------------------------------------------------------------------------------
# The check
# ---------------------------------------------------------------------------------------------

def report_check(af, targets, gwt, rho, pa, wingsLevelFrom, pool):
    """Prints the trim stick, and every way's rate by collective and airspeed. Returns {(axis, way, kt): the rate on the floor}."""
    main = main_rotor(af)
    kts, colls = layout(main)
    cells = cells_of(main)
    trims = {kt: t for kt, t in T.sweep(af, kts, gwt, rho, pa, wingsLevelFrom).items()}
    print('   kt | coll  | fwd stick (real) | left stick (real)')
    for kt in kts:
        t, r0 = trims[kt], targets['rows'].get(kt)
        print('  %3.0f | does not trim: %s' % (kt, t['why']) if not t['ok'] else '  %3.0f | %.3f | %+.3f    (%s) | %+.3f     (%s)' % (
            kt, t['coll'], t['cyc'], T._real(r0, 'cycFwd', '%+.2f'), t['cycLR'], T._real(r0, 'cycLeft', '%+.2f')))
    fly = [kt for kt in kts if trims[kt]['ok']]
    rows = [('level', None)] + [('%.2f' % c, c) for c in sorted(set(colls) | {0.0})]
    got = iter(pool.map(_flown, [(cells, trims[kt], ax, s, c) for ax, s in WAYS for _, c in rows for kt in fly], chunksize=4))
    print('\nTurn rate one second after full stick, deg/s, the SAS off, by collective: what the stick adds. level: level flight\'s own collective.')
    floor, want = {}, [targets['cond'].get(k) for k in ('pitchRate', 'rollRate')]
    for ax, s in WAYS:
        print('%-8s%s\n   coll | %s' % (way(ax, s), ', asked %g, %.0f N m' % (want[ax], TF.net_torque(ax, want[ax])) if want[ax] else '', ' '.join('%5.0f ' % kt for kt in fly)))
        for name, c in rows:
            v = [next(got) for _ in fly]
            print('  %5s | %s' % (name, ' '.join('%5.1f ' % r for r in v)))
            if c == 0.0:
                floor.update({(ax, s, kt): r for kt, r in zip(fly, v)})
    return floor


def lost_control(was, now, want):
    """[(axis, way, kt, was, now)] where the collective on the floor has less control than both the rate and the pack had."""
    return [k + (was[k], v) for k, v in now.items() if k in was and v < want[k[0]] - TF.RATE_TOL and v < was[k] - TF.RATE_TOL]


def write(main, log):
    """Both tables into the main rotor's class in the pack, logged. {table: cells changed}."""
    path = os.path.join(E.AH64_CONFIG, 'helisim_simpleRotor.hpp')
    return {AXES[ax][1]: H.write_table(path, AXES[ax][1], rows_of(main, ax), log, ('%.2f', '%.4f'), where=('type', 'main')) for ax in (0, 1)}


def args(ap):
    """The what-if rates, gone 2026-12-26. windtunnel.py still takes the options: what_if() says so."""
    for name in ('--pitch', '--roll', '--stick'):
        ap.add_argument(name, type=float, default=None, help='gone: fit the pack with ratefit.py and run on it')
    return ap


def wanted(targets):
    """(pitchRate, rollRate) of the pack's main rotor, deg/s at full stick."""
    c = targets['cond']
    for k in ('pitchRate', 'rollRate'):
        if c.get(k) is None:
            raise SystemExit('The pack\'s main rotor gives no ' + k)
    return c['pitchRate'], c['rollRate']


def what_if(a, af, targets, gwt, rho, pa):
    if not (a.pitch is None and a.roll is None and a.stick is None):
        raise SystemExit('--pitch, --roll and --stick are gone: the cyclic is fitted in the pack, by ratefit.py')
    print('Cyclic tables as the pack has them.')


def args_all():
    ap = T.args(argparse.ArgumentParser(description=__doc__.split('\n')[0]))
    ap.add_argument('--check', action='store_true', help='the pack as written, and stop')
    ap.add_argument('--log', help='the file every write to the pack is logged to; needed unless --check')
    return ap


if __name__ == '__main__':
    a = args_all().parse_args()
    if not a.targets:
        raise SystemExit('ratefit needs --targets: the conditions it is fitted at')
    if not a.check and not a.log:
        raise SystemExit('ratefit writes the pack: give --log, the file every write is logged to')
    af, targets, gwt, pa, rho = T.setup(a)
    layout(main_rotor(af))
    want = None if a.check else wanted(targets)
    print('%.0f kg, %.0f ft.\n\nAs written:' % (gwt, pa))
    with Pool(max((os.cpu_count() or 2) - 1, 1), _start, (sys.argv[1:],)) as pool:
        was = report_check(af, targets, gwt, rho, pa, a.wings_level_from, pool)
        if a.check:
            raise SystemExit(0)
        print('\nThe fit, %g deg/s in pitch and %g in roll:' % want)
        cells, missed = fit(af, want, gwt, rho, pa, a.wings_level_from, pool)
        print('\nThe new tables:')
        now = report_check(af, targets, gwt, rho, pa, a.wings_level_from, pool)
    main = main_rotor(af)
    kts, colls = layout(main)
    for ax in (0, 1):
        print('\n' + H.paste(AXES[ax][1], rows_of(main, ax), ('%.2f', '%.4f')))
    lost = lost_control(was, now, want)
    if lost:
        print('\nNOT WRITTEN: with the collective on the floor the stick has less than it had, and less than its rate:')
        for ax, s, kt, u, v in lost:
            print('  - %s at %.0f kt: %.0f deg/s, was %.0f' % (way(ax, s), kt, v, u))
        raise SystemExit(1)
    for key, n in write(main, a.log).items():
        print('helisim_simpleRotor.hpp: %s[] (type main) written, %d cell%s changed, logged to %s' % (key, n, '' if n == 1 else 's', a.log))
    if missed:
        print('\n%d MISSED by %g deg/s or more, written as reached:' % (len(missed), TF.RATE_TOL))
        for k, e in sorted(missed.items(), key=lambda v: -abs(v[1])):
            print('  - %s at %.0f kt on %.2f collective: %+.1f' % (way(*k[:2]), kts[k[3]], colls[k[2]], e))
        raise SystemExit(1)
