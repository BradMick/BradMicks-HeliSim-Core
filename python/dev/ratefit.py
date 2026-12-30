"""The main rotor's cyclic, so full stick turns the aircraft at the pack author's rate in the hover.

lonCyclic and latCyclic (the main rotor's, helisim_simpleRotor.hpp) are the blade pitch a full input puts in, deg, one number an
axis for every airspeed and collective. The trim is the input's zero: a full input is the same blade pitch either way from any
trim. The blades flap from it, and what the rotor turns the aircraft with comes out of that. Nothing else is fitted here: how the
rate changes with airspeed and collective is the rotor, the tail and the fuselage working together.

Run it:  set BMKHS_CONFIG=<pack>\\config\\bmkhs_config
         python python/dev/ratefit.py --targets python/dev/fits/<pack>_targets.txt --check
         python python/dev/ratefit.py --targets python/dev/fits/<pack>_targets.txt --log <file>

--check prints the pack as written and stops. Otherwise both numbers are written into the main rotor's class, logged.

It prints, by airspeed, at level flight's collective, on the floor and at 0.85:
  the main rotor's moment for a full input from the trim, N m, the disc settled: what the stick puts in. Even, both ways, is right.
  the rate TF.RATE_SECS after full stick goes in, deg/s, the SAS off, and twice as long after: what the aircraft does with it.

From the pack's main rotor:
  pitchRate, rollRate     the rates at full stick, the pack author's.

These numbers move everything else the cyclic touches. After changing them: rotortables.py, then sidefit.py and tailfit.py, then
trim6.py and windtunnel.py. One main rotor only. If this file and the SQF ever disagree, the SQF is right.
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

#axis, its blade pitch, the real trim stick's column in the targets, and what + and - stick do
AXES = (('pitch', 'lonCyclic', 'cycFwd', 'forward', 'aft'), ('roll', 'latCyclic', 'cycLeft', 'left', 'right'))
WAYS = ((0, 1.0), (0, -1.0), (1, 1.0), (1, -1.0))  # axis and stick: forward, aft, left, right
KTS = (0.0, 20.0, 40.0, 60.0, 80.0, 100.0, 120.0)
COLLS = (('level', None), ('0.00', 0.0), ('0.85', 0.85))
PASSES = 8  # the most goes at the two numbers


def main_rotor(af):
    mains = [r for r in af.rotors if r['type'].lower() == 'main']
    if len(mains) != 1:
        raise SystemExit('ratefit fits one main rotor, this aircraft has %d' % len(mains))
    return mains[0]


def way(ax, s):
    return AXES[ax][3 if s > 0 else 4]


def moment(af, t, ax, s, gwt, rho, pa, coll=None):
    """The main rotor's moment about the center of mass for a full input from the trim t, N m the way the stick goes, the disc settled."""
    b, c = S.from_trim(t, t['kt']), t['coll'] if coll is None else coll

    def main(stick):
        parts = af.forces(b.vel_model(), stick[0], stick[1], t['pedal'], c, rho, pa, gwt=gwt, parts=True)[3]
        return next(m for k, (_, m) in parts.items() if k.startswith('main'))[ax]
    full = [t['cyc'], t['cycLR']]
    full[ax] += s
    return -s * (main(full) - main((t['cyc'], t['cycLR'])))


def rates(af, t, ax, s, gwt, rho, pa, coll=None):
    """How fast a full input turns the aircraft TF.RATE_SECS after it goes in from the trim t and twice as long after, deg/s the way
    the stick goes, the SAS off. coll: the collective put there with it; what the nose does by itself is taken off."""
    key, moved = ('pitchRate', 'rollRate')[ax], coll is not None and abs(coll - t['coll']) > 1e-6
    trimmed = S.held(dict(t, coll=coll) if moved else t, sas=False)

    def fly(size):
        def controls(sec, obs, b):
            c = list(trimmed(sec, obs, b))
            c[ax] += s * size
            return tuple(c)
        o = S.fly(af, S.from_trim(t, t['kt']), controls, gwt, rho, pa, 2.0 * TF.RATE_SECS, every=TF.RATE_SECS)
        return [-s * o[n][key] for n in (1, 2)]
    on, off = fly(1.0), fly(0.0) if moved else (0.0, 0.0)
    return [a - b for a, b in zip(on, off)]


def rate(af, t, ax, s, gwt, rho, pa, coll=None):
    return rates(af, t, ax, s, gwt, rho, pa, coll)[0]


# ---------------------------------------------------------------------------------------------
# The workers
# ---------------------------------------------------------------------------------------------

_rig = {}


def _start(argv):
    """A worker's own rig, as the main one's."""
    with contextlib.redirect_stdout(io.StringIO()):
        a = args_all().parse_args(argv)
        af, _, gwt, pa, rho = T.setup(a)
    _rig.update(af=af, main=main_rotor(af), air=(gwt, rho, pa), level=a.wings_level_from)


def _flown(job):
    """(the moment, the rates) of one full input. job: (the two numbers, trim, axis, way, collective)"""
    cyclic, t, ax, s, coll = job
    _rig['main'].update(cyclic)
    return moment(_rig['af'], t, ax, s, *_rig['air'], coll=coll), rates(_rig['af'], t, ax, s, *_rig['air'], coll=coll)


# ---------------------------------------------------------------------------------------------
# The check and the fit
# ---------------------------------------------------------------------------------------------

def report_check(af, targets, gwt, rho, pa, wingsLevelFrom, pool):
    """Prints the trim stick, every way's moment for a full input and the rates it gives."""
    main, want = main_rotor(af), [targets['cond'].get(k) for k in ('pitchRate', 'rollRate')]
    cyclic = {ax[1]: main[ax[1]] for ax in AXES}
    print('lonCyclic %.3f deg, latCyclic %.3f deg' % (main['lonCyclic'], main['latCyclic']))
    trims = T.sweep(af, list(KTS), gwt, rho, pa, wingsLevelFrom)
    print('   kt | coll  | fwd stick (real) | left stick (real)')
    for kt in KTS:
        t, r0 = trims[kt], targets['rows'].get(kt)
        print('  %3.0f | does not trim: %s' % (kt, t['why']) if not t['ok'] else '  %3.0f | %.3f | %+.3f    (%s) | %+.3f     (%s)' % (
            kt, t['coll'], t['cyc'], T._real(r0, 'cycFwd', '%+.2f'), t['cycLR'], T._real(r0, 'cycLeft', '%+.2f')))
    fly = [kt for kt in KTS if trims[kt]['ok']]
    got = pool.map(_flown, [(cyclic, trims[kt], ax, s, c) for ax, s in WAYS for _, c in COLLS for kt in fly], chunksize=2)
    for title, pick, fmt in (('The main rotor\'s moment for a full input from the trim, N m', lambda g: g[0], '%6.0f'),
                             ('Turn rate %g s after, deg/s' % TF.RATE_SECS, lambda g: g[1][0], '%6.1f'),
                             ('Turn rate %g s after, the stick still held, deg/s' % (2.0 * TF.RATE_SECS), lambda g: g[1][1], '%6.1f')):
        print('\n%s\n   way     coll  | %s' % (title, ' '.join('%6.0f' % kt for kt in fly)))
        it = iter(got)
        for ax, s in WAYS:
            for name, _ in COLLS:
                print('  %-8s %5s | %s%s' % (way(ax, s), name, ' '.join(fmt % pick(next(it)) for _ in fly), '   asked %g' % want[ax] if want[ax] and name == 'level' and 'rate' in title else ''))


def fit(af, want, gwt, rho, pa, wingsLevelFrom):
    """The two numbers, scaled until neither way of an axis can come closer to its rate in the hover without the other going further
    off. Set on the main rotor. Returns the ways still off by TF.RATE_TOL or more: one number cannot set each way by itself."""
    main = main_rotor(af)
    for n in range(PASSES):
        t = T.sweep(af, [0.0], gwt, rho, pa, wingsLevelFrom)[0.0]
        if not t['ok']:
            raise SystemExit('\nSTOPPED, nothing written: the hover has no trim: %s' % t['why'])
        got = [[rate(af, t, ax, s, gwt, rho, pa) for s in (1.0, -1.0)] for ax in (0, 1)]
        off = [sum(g) / 2.0 - w for g, w in zip(got, want)]
        print('Pass %d: lonCyclic %.3f, latCyclic %.3f: forward %.1f, aft %.1f, left %.1f, right %.1f' % (
            (n + 1, main['lonCyclic'], main['latCyclic']) + tuple(got[0]) + tuple(got[1])), flush=True)
        if all(abs(e) < 0.5 for e in off):
            return [(way(ax, s), g, want[ax]) for ax in (0, 1) for s, g in zip((1.0, -1.0), got[ax]) if abs(g - want[ax]) >= TF.RATE_TOL]
        for ax in (0, 1):
            main[AXES[ax][1]] = round(main[AXES[ax][1]] * want[ax] * 2.0 / max(sum(got[ax]), 1.0), 3)
    raise SystemExit('\nSTOPPED, nothing written: the hover does not settle on the rates in %d passes' % PASSES)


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
    print('Cyclic as the pack has it.')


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
    main = main_rotor(af)
    print('%.0f kg, %.0f ft.\n' % (gwt, pa))
    if not a.check:
        want = wanted(targets)
        print('The fit, %g deg/s in pitch and %g in roll, in the hover:' % want)
        missed = fit(af, want, gwt, rho, pa, a.wings_level_from)
        path = os.path.join(E.AH64_CONFIG, 'helisim_simpleRotor.hpp')
        for ax in AXES:
            n = H.write_field(path, ax[1], main[ax[1]], a.log, where=('type', 'main'))
            print('helisim_simpleRotor.hpp: %s (type main) %.3f, %s, logged to %s' % (ax[1], main[ax[1]], 'written' if n else 'as it was', a.log))
        for name, got, asked in missed:
            print('MISSED in the hover: %s %.1f deg/s, asked %g' % (name, got, asked))
        print()
    with Pool(max((os.cpu_count() or 2) - 1, 1), _start, (sys.argv[1:],)) as pool:
        report_check(af, targets, gwt, rho, pa, a.wings_level_from, pool)
