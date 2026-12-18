"""Is the aircraft stable? Pitch and yaw at each speed, measured two ways on the rig.

A fit that lands every trim target can still be an aircraft that will not stay there: the trim says
the forces balance, not that they push back when the balance is disturbed. Run this after every
change to a rotor row, a wing, the stabilator or the fuselage - before the pack is built - and do
not write a fit that turns a line UNSTABLE.

Run it:  set BMKHS_CONFIG=<pack>\\config\\bmkhs_config
         python python/dev/stability.py --targets python/dev/fits/<pack>_targets.txt
         python python/dev/stability.py --targets <file> --kt 90 120 --secs 60
         python python/dev/stability.py --targets <file> --pitch 120 --roll 120 --stick 0.7

--pitch / --roll / --stick check the cyclic tables ratefit.py would write, before they are in the pack.
--parts prints what each part of the aircraft gives of the pitch stability and damping, and flies nothing. Then the main rotor
alone: its lift, its disc's coning and tilt and its pitching moment at the trim, and how much each moves per deg of angle of
attack and per deg of forward cyclic blade pitch (Padfield eqs 4.61 and 4.101 give what a rotor should do).

At each speed's six-axis trim (trim6.py, wings level):

    static  - the moment the airframe makes when it is turned off trim, controls fixed
        pitch per deg   pitching moment per deg of angle of attack. NEGATIVE = stable (nose up
                        brings a nose-down moment). Positive: the nose keeps going.
        yaw per deg     yawing moment per deg of sideslip - the weathercock. NEGATIVE = stable.
        damping         moment per deg/s of pitch / roll / yaw rate. NEGATIVE = the turn is resisted.
    flown   - the 6-DOF (sixdof.py) flown from the trim with the controls held and the SAS damping:
        pitch           from a 1 deg/s pitch kick: degrees off trim through the flight
        sideslip        started 5 deg of sideslip off: degrees off trim through the flight
      A trace that dies away is stable; one that grows is not, whatever the static numbers say.

The slow pitch wander of a helicopter held controls-fixed (the phugoid) is real: a trace that
drifts a few degrees over tens of seconds and comes back is normal. UNSTABLE is printed for a
flown trace that ends further out than it began or leaves by 25 deg. A positive static number
whose flown trace still comes back is printed as a note: the damping is carrying it - look at
the trace, and treat it as the first place the aircraft will go wrong if a later change eats the
margin.

Forward flight only by default (from --wings-level-from): a hovering helicopter is not stable
controls-fixed, the real one included. If this file and the SQF ever disagree, the SQF is right.
"""
import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
import airframe as A  # noqa: E402
import trim6 as T  # noqa: E402
import sixdof as S  # noqa: E402
import ratefit as R  # noqa: E402


def static(af, t, gwt, rho, pa):
    """Moments (kNm) per deg of angle of attack and sideslip, and per deg/s of each rate, at a trim."""
    v = t['vel']

    def M(alpha=0.0, beta=0.0, rate=(0.0, 0.0, 0.0)):
        a, b = math.radians(alpha), math.radians(beta)
        #nose up by alpha on the same flight path, then the air turned to come from the right by beta
        w = [v[0], v[1] * math.cos(a) + v[2] * math.sin(a), v[2] * math.cos(a) - v[1] * math.sin(a)]
        w = [w[0] * math.cos(b) + w[1] * math.sin(b), w[1] * math.cos(b) - w[0] * math.sin(b), w[2]]
        return af.forces(w, t['cyc'], t['cycLR'], t['pedal'], t['coll'], rho, pa, gwt=gwt, angVel=[-math.radians(r) for r in rate])[1]
    k = 1e-3
    return dict(pitchPerDeg=(M(alpha=1.0)[0] - M(alpha=-1.0)[0]) / 2.0 * k,
                yawPerDeg=(M(beta=1.0)[2] - M(beta=-1.0)[2]) / 2.0 * k,
                pitchDamp=(M(rate=(5.0, 0.0, 0.0))[0] - M(rate=(-5.0, 0.0, 0.0))[0]) / 10.0 * k,
                rollDamp=(M(rate=(0.0, 5.0, 0.0))[1] - M(rate=(0.0, -5.0, 0.0))[1]) / 10.0 * k,
                yawDamp=(M(rate=(0.0, 0.0, 5.0))[2] - M(rate=(0.0, 0.0, -5.0))[2]) / 10.0 * k)


def by_part(af, t, gwt, rho, pa):
    """{part: (pitching moment Nm at the trim, per deg of angle of attack, per deg/s of pitch rate)}, controls fixed."""
    v = t['vel']

    def M(alpha=0.0, rate=0.0):
        a = math.radians(alpha)
        w = [v[0], v[1] * math.cos(a) + v[2] * math.sin(a), v[2] * math.cos(a) - v[1] * math.sin(a)]
        parts = af.forces(w, t['cyc'], t['cycLR'], t['pedal'], t['coll'], rho, pa, parts=True, gwt=gwt, angVel=[-math.radians(rate), 0.0, 0.0])[3]
        return {k: m[0] for k, (_, m) in parts.items()}
    at, up, dn, qu, qd = M(), M(alpha=1.0), M(alpha=-1.0), M(rate=5.0), M(rate=-5.0)
    return {k: (at[k], (up[k] - dn[k]) / 2.0, (qu[k] - qd[k]) / 10.0) for k in at}


def main_rotor_response(af, t, gwt, rho, pa):
    """The main rotor alone at a trim, aircraft held: its lift, disc and pitching moment there, and their change per deg of angle
    of attack and per deg of forward cyclic blade pitch. Rows of (name, at the trim, per deg nose up, per deg forward cyclic)."""
    main, v = R.main_rotor(af), t['vel']
    name = next(k for k in af.forces(v, t['cyc'], t['cycLR'], t['pedal'], t['coll'], rho, pa, parts=True, gwt=gwt)[3] if k.lower().startswith('main'))
    pitchOf = lambda u: A.FO.math_linear_interp_from_center(-1, 1, u, main['lonCyclicMin'], main['lonCyclicMid'], main['lonCyclicMax'])

    speed = math.sqrt(sum(x * x for x in v))
    along = [x / speed for x in v] if speed > 0.1 else [0.0, 1.0, 0.0]

    def state(alpha=0.0, cyc=None, dKt=0.0):
        a = math.radians(alpha)
        u = [x + y * dKt * A.KNOTS_TO_MPS for x, y in zip(v, along)]
        w = [u[0], u[1] * math.cos(a) + u[2] * math.sin(a), u[2] * math.cos(a) - u[1] * math.sin(a)]
        f, m = af.forces(w, t['cyc'] if cyc is None else cyc, t['cycLR'], t['pedal'], t['coll'], rho, pa, parts=True, gwt=gwt)[3][name]
        #flapAngles [coning, longitudinal, lateral]: the longitudinal is + with the blade up over the tail, the disc tilted forward
        coning, forward, side = main['flapAngles']
        return [math.sqrt(sum(x * x for x in f)), f[2], m[0], coning, forward, side]
    at, up, dn = state(), state(alpha=1.0), state(alpha=-1.0)
    d = 0.02
    fw, bk = state(cyc=t['cyc'] + d), state(cyc=t['cyc'] - d)
    deg = pitchOf(t['cyc'] + d) - pitchOf(t['cyc'] - d)
    fast, slow = state(dKt=1.0), state(dKt=-1.0) if speed > A.KNOTS_TO_MPS else at
    perKt = 2.0 if speed > A.KNOTS_TO_MPS else 1.0
    names = ('lift, N', 'lift up the airframe, N', 'pitching moment, Nm', 'coning, deg', 'disc forward, deg', 'disc left, deg')
    return [(n, at[i], (up[i] - dn[i]) / 2.0, (fw[i] - bk[i]) / deg, (fast[i] - slow[i]) / perKt) for i, n in enumerate(names)], deg / (2.0 * d)


def flown(af, t, kt, gwt, rho, pa, secs):
    """(pitch off trim after a 1 deg/s kick, sideslip off trim from 5 deg off), sampled through the flight."""
    b = S.from_trim(t, kt)
    b.rate[0] = math.radians(1.0)
    p = [o['pitch'] - t['pitch'] for o in S.fly(af, b, S.held(t), gwt, rho, pa, secs, every=secs / 10.0)]
    b = S.from_trim(t, kt, sideslipOff=5.0)
    s = [o['beta'] - t['beta'] for o in S.fly(af, b, S.held(t), gwt, rho, pa, min(secs, 20.0), every=min(secs, 20.0) / 10.0)]
    return p, s


def diverges(trace, start):
    """A flown trace that leaves: past 25 deg, or ending further out than the disturbance put it."""
    worstLate = max(abs(v) for v in trace[len(trace) * 2 // 3:])
    return any(abs(v) > 25.0 or v != v for v in trace) or worstLate > max(start, max(abs(v) for v in trace[:len(trace) // 3]))


def how_it_leaves(trace, every):
    """A diverging trace in words: how far off trim and when, the first time past 25 deg or else the furthest."""
    i = next((n for n, v in enumerate(trace) if abs(v) > 25.0 or v != v), None)
    if i is None:
        i = max(range(len(trace)), key=lambda n: abs(trace[n]))
        return '%+.1f deg off at the most, at %.0f s, and %+.1f at the end' % (trace[i], i * every, trace[-1])
    return '%+.1f deg off by %.0f s, from %+.1f at %.0f s' % (trace[i], i * every, trace[max(i - 1, 0)], max(i - 1, 0) * every)


if __name__ == '__main__':
    ap = R.args(T.args(argparse.ArgumentParser(description=__doc__.split('\n')[0])))
    ap.add_argument('--kt', type=float, nargs='*', default=None, help='airspeeds; default: the targets file\'s, forward flight')
    ap.add_argument('--secs', type=float, default=40.0, help='length of the pitch flight')
    ap.add_argument('--parts', action='store_true', help='pitch stability and damping by part of the aircraft')
    a = ap.parse_args()
    af, targets, gwt, pa, rho = T.setup(a)
    kts = a.kt or [k for k in (sorted(targets['rows']) if targets else [70, 90, 120, 140]) if k >= a.wings_level_from]
    R.what_if(a, af, targets, gwt, rho, pa)
    trims = T.sweep(af, kts, gwt, rho, pa, a.wings_level_from)
    if a.parts:
        for kt in kts:
            t = trims[kt]
            if not t['ok']:
                print('%.0f kt: does not trim, %s' % (kt, t['why']))
                continue
            rows = by_part(af, t, gwt, rho, pa)
            print('%.0f kt, pitch %+.2f. Pitching moment, Nm, + nose up: at the trim | per deg nose up | per deg/s nose up' % (kt, t['pitch']))
            for k, r in list(rows.items()) + [('all', tuple(sum(v) for v in zip(*rows.values())))]:
                print('  %-22s %+8.0f | %+8.1f | %+7.1f' % ((k,) + r))
            rotor, perInput = main_rotor_response(af, t, gwt, rho, pa)
            print('  The main rotor alone, aircraft held (%.2f deg of blade pitch per unit of stick here): at the trim | per deg nose up'
                  ' | per deg forward cyclic | per kt faster' % perInput)
            for r in rotor:
                print('    %-26s %+9.2f | %+8.3f | %+8.3f | %+8.4f' % r)
        raise SystemExit(0)
    print('%.0f kg, %.0f ft. Static: moments in kNm, negative = stable / damped. Flown: degrees off trim, controls held, SAS damping.' % (gwt, pa))
    bad = []
    for kt in kts:
        t = trims[kt]
        if not t['ok']:
            print('  %3.0f kt: does not trim, %s' % (kt, t['why']))
            continue
        s = static(af, t, gwt, rho, pa)
        p, y = flown(af, t, kt, gwt, rho, pa, a.secs)
        flags = [n for n, f in (('pitch', diverges(p, 1.0)), ('sideslip', diverges(y, 5.0))) if f]
        notes = [n for n, f in (('pitch', s['pitchPerDeg'] > 0.0), ('yaw', s['yawPerDeg'] > 0.0)) if f and n not in flags]
        leaves = {'pitch': how_it_leaves(p, a.secs / 10.0), 'sideslip': how_it_leaves(y, min(a.secs, 20.0) / 10.0)}
        bad += [(kt, f, leaves[f]) for f in flags]
        print('  %3.0f kt | pitch per deg %+6.2f, yaw per deg %+6.2f | damping per deg/s: pitch %+.3f roll %+.3f yaw %+.3f%s%s' % (
            kt, s['pitchPerDeg'], s['yawPerDeg'], s['pitchDamp'], s['rollDamp'], s['yawDamp'],
            ('  UNSTABLE flown: ' + ', '.join(flags)) if flags else '', ('  note: static ' + ', '.join(notes) + ' positive') if notes else ''))
        print('         | pitch, every %.0f s: %s' % (a.secs / 10.0, ' '.join('%+.1f' % v for v in p)))
        print('         | sideslip, every %.0f s: %s' % (min(a.secs, 20.0) / 10.0, ' '.join('%+.1f' % v for v in y)))
    print('Flown stable at every speed checked.' if not bad else 'UNSTABLE: ' + '; '.join('%.0f kt %s, %s' % b for b in bad))
