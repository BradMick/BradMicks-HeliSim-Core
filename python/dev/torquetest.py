"""The BET rotor's torque against a flight test's, and in steady turns.

What the main rotor asks of the engines comes in four parts, each % per engine as the gauge reads:

    induced   the lift leaned back by the induced flow
    drag      the blades' drag
    air       the lift leaned by the air through the disc, square to the mast: + climbing or nose low, - coming up through it
    flap      the lift leaned by the blades' own motion, the disc's tilt off the mast, its flapping and the aircraft's turning, and what the
              blades' momentum gives back

The pack's torque correction is on all four, as Core has it.

Run it:  set BMKHS_CONFIG=<pack>\\config\\bmkhs_config
         set BMKHS_ROTOR_MODEL=1
         python python/dev/torquetest.py --targets python/dev/fits/<pack>_targets.txt --flight python/dev/fits/ah64a_doublet72.txt
         python python/dev/torquetest.py --targets <file> --demo
         python python/dev/torquetest.py --targets <file> --turns 90 1 1.2 1.4 1.6 1.8
         python python/dev/torquetest.py --targets <file> --turns 90 1 1.2 1.4 1.6 1.8 --level
         python python/dev/torquetest.py --targets <file> --turns 80 1 1.2 1.4 --coll 0

--flight: from the level trim at the test's speed, weight and air (sixdof.py), the fore and aft stick is the test's, as a change in blade
pitch, with nothing helping it. The collective and pedal stay at trim, the hands hold the bank and the SAS damps the yaw. The engines,
governor and rotor speed run as in Core (engine.py). Torques are compared as a change from each one's own trim, in % of it. --rows
prints the flight through time.

--demo: the high and low g demonstration, wings level, the collective never moved. In at 130 kt, up to 2 g and held to 110 kt, over to 0.2 g
for a second, and back to 1. The hands hold the g on the stick. The aircraft's own, from its pilot: g within 0.2, rotor speed within about
2% and torque within about 5% of where they started.

--pull RPT T0 SECS: a logged pull on the pilot's own stick, no hands. Run it before the demonstration's torque is believed: the demonstration's
hands hide an aircraft that pitches up by itself.

--turns KT G...: steady right turns. The collective is held where level flight has it, so the aircraft comes down as it pulls; with
--level it is what holds the height; with --coll it is held there. --coll 0 is an autorotation: under 0 the air drives the rotor.

--try NAME=VALUE...: the same with one thing changed, in memory: delta3, the main rotor's; low, its pitch with the collective down; drag, a
share of the fuselage front's; gov, a share of the governor's gains. The torque correction is solved again (torquefit.py) so level flight is
on the curve.

Nothing is written.
"""
import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
import engine as E  # noqa: E402 - reads BMKHS_CONFIG at import
import rotor as R  # noqa: E402
import sixdof as S  # noqa: E402
import torquefit as TF  # noqa: E402
import loopbench as LB  # noqa: E402
import trim6 as T  # noqa: E402

DT = 0.02  # s, a frame
TORQUE_TAU = 0.1  # s, fn_rotor's smoothing of the torque it asks for
SETTLE = 20.0  # s the engines are given to settle on the trim's load
PARTS = ('induced', 'drag', 'air', 'flap')


class Split(R.Rotor):
    """A rotor that also keeps its torque in PARTS, Nm at the rotor, summed over a frame's blades."""

    def settled(self, *a, **k):
        #It works its blades many times over: no frame's parts
        keep = self.__dict__.pop('parts', None)
        out = super().settled(*a, **k)
        if keep is not None:
            self.parts = keep
        return out

    def step(self, *a, **k):
        self.parts = dict.fromkeys(PARTS, 0.0)
        out = super().step(*a, **k)
        self.torque = out[3]
        return out

    def _blade(self, *a):
        out = super()._blade(*a)
        if not hasattr(self, 'parts'):
            return out
        psi, _, _, *rest = a
        v, omega, ground, scale = a[10], a[15], a[19], a[20]
        #The same blade at the flow it ended on, its drag taken off
        n = max(len(self.machs), 1)
        table, self.table = self.table, [row[:1 + n] + [0.0] * n for row in self.table]
        try:
            thrust, lift, _, _ = super()._blade(psi, out[2], 0, *rest[:-5], [0.0] * 3, [0.0] * 3, *rest[-3:])
        finally:
            self.table = table
        side = -1.0 if self.dir == R.CW else 1.0
        lever = thrust * self.r75 / max(omega * self.r75 + v[0] * side * math.cos(psi) + v[1] * math.sin(psi), 1.0)
        induced, air = lever * ground * out[2] * scale, lever * v[2] * scale
        for p, q in zip(PARTS, (induced, out[1] - lift, air, lift - induced - air)):
            self.parts[p] += q
        return out


def at(points, t):
    return E.math_linear_interp(points, t)[1] if t > points[0][0] else points[0][1]


def to_degrees(stick, ends):
    return R._from_center(stick, *ends)


def to_stick(deg, ends):
    lo, mid, hi = ends
    return (deg - mid) / (mid - lo) if deg < mid else (deg - mid) / (hi - mid)


def steady(af, controls, vel, angVel, rho):
    """(the main rotor's parts, the tail rotor's torque), % per engine as the gauge reads, averaged as the disc goes round."""
    mixed, coll = af.control_outputs(*controls, vel), controls[3]
    scale = 100.0 / (af.numEngines * af.refTq)
    parts, tail, n = dict.fromkeys(PARTS, 0.0), 0.0, 200
    for r in af.bet:
        flown = (mixed, vel, angVel, rho, af.rpm, af.cg, coll)
        r.settled(*flown)
        for i in range(2 * n):
            r.step(*flown, DT)
            if i < n:
                continue
            if r.type == R.TAIL:
                tail += r.torque / r.gearRatio * scale / n
            else:
                for p in PARTS:
                    parts[p] += r.parts[p] / r.gearRatio * scale / n
    return parts, tail


def disc(af):
    """The main rotor's cone and its disc's tilt off the mast, aft and right, deg."""
    r = [r for r in af.bet if r.type == R.MAIN][0]
    side = 1.0 if r.dir == R.CW else -1.0
    return math.degrees(r.cone), -math.degrees(r.flap[0]), side * math.degrees(r.flap[1])


def level(af, kt, gwt, rho, pa, wingsLevelFrom):
    t = T.sweep(af, [kt], gwt, rho, pa, wingsLevelFrom)[kt]
    if not t['ok']:
        raise SystemExit('%.0f kt does not trim: %s' % (kt, t['why']))
    return t


# ---------------------------------------------------------------------------------------------
# Turns
# ---------------------------------------------------------------------------------------------

def turns(af, kt, gs, gwt, rho, pa, wingsLevelFrom, hold, coll=None):
    t = level(af, kt, gwt, rho, pa, wingsLevelFrom)
    V, W = kt * S.A.KNOTS_TO_MPS, gwt * E.GRAVITY
    extra = 100.0 * float(E.CFG.get('drivetrainDrag', 0.0))
    print('%.0f kt, %.0f lb. %s. %% per engine as the gauge reads' % (
        kt, gwt / T.LB_TO_KG, 'Height held on the collective' if hold else 'Collective held at %.3f' % t['coll']))
    print('    g  bank | torque | induced   drag    air   flap | coll   ft/min  stick fwd | cone  tilt aft   right | mast to the air')
    #pitch, sideslip, flight path or collective, stick fore and aft, left, pedal
    x = [t['pitch'], t['beta'], t['coll'] if hold else 0.0, t['cyc'], t['cycLR'], t['pedal']]
    #Down to the collective asked for in steps, level flight's solution carried along
    steps = [t['coll'] + (coll - t['coll']) * i / 8.0 for i in range(1, 9)] if coll is not None else []
    for g, at_ in [(1.0, c) for c in steps[:-1]] + [(g, None) for g in gs]:
        t['coll'] = at_ if at_ is not None else (coll if coll is not None else t['coll'])
        bank = math.acos(1.0 / max(g, 1.0))
        rate = E.GRAVITY * math.tan(bank) / V
        #Left-handed, as Arma's: nose up and right
        angVel = [-rate * math.sin(bank), 0.0, rate * math.cos(bank)]
        split = lambda y: (0.0, y[2]) if hold else (y[2], t['coll'])

        def state(y):
            return T.level_state(V, y[0] - split(y)[0], 0.0, y[1])[0], T.level_state(V, y[0], 0.0, y[1])[1]

        def res(y):
            #In a turn the weight felt is g times as much, straight down through the floor
            vel, down = state(y)
            F, M, _ = af.forces(vel, y[3], y[4], y[5], split(y)[1], rho, pa, gwt=gwt, angVel=angVel)
            return [(F[i] + g * W * down[i]) / W for i in range(3)] + [v / W for v in M]
        small = 1e-5 if hold else 1e-3
        y, left = T.newton(res, x, [1e-3, 1e-3, small, 1e-5, 1e-5, 1e-5], [2.0, 2.0, 0.05 if hold else 2.0, 0.1, 0.1, 0.1])
        path, held = split(y)
        if max(abs(v) for v in left) > 1e-4 or max(abs(v) for v in y[3:]) > 1.0 or held > 1.0:
            if at_ is None:
                print('  %4.2f  %3.0f | does not balance: %.4f left, collective %.2f, stick %+.2f %+.2f, pedal %+.2f' % (
                    g, math.degrees(bank), max(abs(v) for v in left), split(y)[1], *y[3:]))
            continue
        x = y
        if at_ is not None:
            continue
        p, tail = steady(af, (y[3], y[4], y[5], held), state(y)[0], angVel, rho)
        print('  %4.2f  %3.0f | %5.1f  |  %5.1f  %5.1f  %5.1f  %5.1f | %.2f    %+5.0f    %+.2f    | %4.1f    %+4.1f   %+4.1f |  %+5.1f' % (
            g, math.degrees(bank), sum(p.values()) + tail + extra,
            *(p[n] for n in PARTS), held, V * math.sin(math.radians(path)) * 196.85, y[3],
            *disc(af), math.degrees(math.atan2(-state(y)[0][2], state(y)[0][1]))))


# ---------------------------------------------------------------------------------------------
# The flight test
# ---------------------------------------------------------------------------------------------

def engines(load, coll, V, pa):
    """engine.py's aircraft with its engines settled on load, Nm at the engines per rotor."""
    h = E.twin_to_fly()
    while h.t < 40.0:
        h.frame(DT)
    h.H['baroAltM'] = pa * 0.3048
    end = h.t + SETTLE
    while h.t < end:
        turn(h, load, coll, V, DT)
    return h


def turn(h, load, coll, V, dt):
    """One frame of the engines, the governor and the drivetrain, in Core's order: load is last frame's."""
    H = h.H
    H['bmkhs_deltaTime'] = dt
    H['bmkhs_collectiveOutput'] = coll
    H['bmkhs_velModelSpace'] = [0.0, V, 0.0]
    H['bmkhs_reqEngTorque'] = list(load)
    E.environment(H)
    E.engine_controller(H, E.CFG)
    E.transmission_update(H)
    h.t += dt


def fly(af, t, kt, gwt, rho, pa, secs, stick):
    """Rows of the rig's flight every 0.1 s. stick(t, obs, body) is the fore and aft cyclic."""
    scale = 100.0 / (af.numEngines * af.refTq)
    gain, auth = S.sas_rows()
    b = S.from_trim(t, kt)
    af.rpm = E.CFG['Engines']['Engine01']['designRpm'] * E.CFG['Engines']['Engine01']['npFly']
    vel = b.vel_model()
    p, tail = steady(af, (t['cyc'], t['cycLR'], t['pedal'], t['coll']), vel, [0.0, 0.0, 0.0], rho)
    st = dict(parts=p, tail=tail, rInt=0.0, n=0)
    #As fn_rotorUpdate keeps them, a load a rotor
    loads = lambda: [(st['tail'] if r.type == R.TAIL else sum(st['parts'].values())) / scale for r in af.bet]
    eng = engines(loads(), t['coll'], vel[1], pa)
    rows = []

    def step(now, obs, body):
        if st['n']:
            keep = math.exp(-DT / TORQUE_TAU)
            for r in af.bet:
                if r.type == R.TAIL:
                    st['tail'] = st['tail'] * keep + (1.0 - keep) * r.torque / r.gearRatio * scale
                else:
                    for n, v in r.parts.items():
                        st['parts'][n] = st['parts'][n] * keep + (1.0 - keep) * v / r.gearRatio * scale
        st['n'] += 1
        turn(eng, loads(), t['coll'], body.vel_model()[1], DT)
        af.rpm = eng.H['bmkhs_xmsnOutputRpm']
        cyc = stick(now, obs, body)
        roll = obs['bank'] - t['bank']
        st['rInt'] += roll * DT
        lat = t['cycLR'] + 0.02 * roll + 0.02 * st['rInt'] + 0.01 * math.degrees(body.rate[1])
        yaw = max(-auth[2], min(auth[2], gain[2] * math.degrees(body.rate[2])))
        if (st['n'] - 1) % 5 == 0:
            rows.append(dict(t=now, cyc=cyc, pitch=obs['pitch'], tq=eng.tq() * 100.0, nr=eng.nrFrac(), g=obs['g'], pitchRate=obs['pitchRate'],
                             kts=obs['kts'], fpm=obs['fpm'], cone=disc(af)[0], **st['parts']))
        return cyc, lat, t['pedal'] + yaw, t['coll'], t['pedal']
    S.fly(af, b, step, gwt, rho, pa, secs, dt=DT)
    return rows


def report_flight(af, kt, gwt, rho, pa, flight, a):
    t = level(af, kt, gwt, rho, pa, a.wings_level_from)
    secs = flight['stick'][-1][0]
    tqBase, rpmBase = flight['torque'][0][1], flight['rotor'][0][1]
    real = lambda s: (at(flight['torque'], s) / tqBase - 1.0) * 100.0
    #The quickest half second
    fast = lambda f: max(abs(f(s / 10.0 + 0.5) - f(s / 10.0)) for s in range(int((secs - 0.5) * 10)))
    spots = [s / 10.0 for s in range(int(secs * 10) + 1)]
    print('%.0f kt, %.0f lb, %.0f ft, density %.4f, collective %.3f. Torque, change from trim, %% of it' % (kt, gwt / T.LB_TO_KG, pa, rho, t['coll']))
    print('              trim |   most   least   most in 0.5 s   off the flight, rms | rotor speed most  least')
    print('  flight  %4.0f ft-lb | %+5.1f   %+5.1f       %5.1f                          |      %+5.2f  %+5.2f' % (
        tqBase, max(map(real, spots)), min(map(real, spots)), fast(real), *(f(v / rpmBase * 100.0 - 100.0 for _, v in flight['rotor']) for f in (max, min))))
    ends = af.bet[0].pitch
    trimDeg, trimPct = to_degrees(t['cyc'], ends), flight['stick'][0][1]
    #Less of the travel is further forward
    moved = lambda s: (trimPct - at(flight['stick'], s)) / 100.0 * flight['stickDeg']
    rows = fly(af, t, kt, gwt, rho, pa, secs, lambda s, obs, body: to_stick(trimDeg + moved(s), ends))
    base = rows[40]['tq']
    rig = lambda s: (rows[min(int(round(s * 10)), len(rows) - 1)]['tq'] / base - 1.0) * 100.0
    nr = [(r['nr'] / rows[40]['nr'] - 1.0) * 100.0 for r in rows]
    seen = [s for s in spots if s >= 5.0]
    print('  rig        %5.1f%%  | %+5.1f   %+5.1f       %5.1f                %5.1f     |      %+5.2f  %+5.2f' % (
        base, max(map(rig, seen)), min(map(rig, seen)), fast(rig), math.sqrt(sum((rig(s) - real(s)) ** 2 for s in seen) / len(seen)), max(nr), min(nr)))
    if a.rows:
        print('    t  stick deg | torque       | rotor speed  | g           | pitch rate    | induced   drag    air   flap |  kt   ft/min   (flight | rig)')
        for r, n in zip(rows, nr):
            if r['t'] < 5.4 or round(r['t'] * 10) % 2:
                continue
            print('  %4.1f   %+5.1f    | %+5.1f %+5.1f  | %+5.2f %+5.2f  | %5.2f %5.2f | %+5.1f  %+5.1f  | %5.1f  %5.1f  %5.1f  %5.1f | %3.0f  %+5.0f' % (
                r['t'], moved(r['t']), real(r['t']), rig(r['t']), (at(flight['rotor'], r['t']) / rpmBase - 1.0) * 100.0, n, at(flight['g'], r['t']), r['g'],
                at(flight['noseRate'], r['t']), r['pitchRate'], r['induced'], r['drag'], r['air'], r['flap'], r['kts'], r['fpm']))


# ---------------------------------------------------------------------------------------------
# The high and low g demonstration
# ---------------------------------------------------------------------------------------------

DEMO_KT, DEMO_OUT_KT = 130.0, 110.0
DEMO_HIGH_G, DEMO_LOW_G, DEMO_LOW_SECS = 2.0, 0.2, 1.0
DEMO_RAMP = 1.0  # g a second the hands ask for
DEMO_LONGEST = 25.0  # s


def report_demo(af, gwt, rho, pa, a):
    t = level(af, DEMO_KT, gwt, rho, pa, a.wings_level_from)
    st = dict(leg='enter', want=1.0, g=1.0, sum=0.0, since=0.0, legs={})
    goal = dict(enter=1.0, high=DEMO_HIGH_G, low=DEMO_LOW_G, out=1.0)

    def to(leg, now):
        st['leg'], st['since'] = leg, now
        st['legs'][leg] = now

    def stick(now, obs, body):
        st['g'] += (obs['g'] - st['g']) * DT / 0.1
        if st['leg'] == 'enter' and now >= 3.0:
            to('high', now)
        elif st['leg'] == 'high' and obs['kts'] <= DEMO_OUT_KT:
            to('low', now)
        elif st['leg'] == 'low':
            if st['g'] > DEMO_LOW_G + 0.2:
                st['since'] = now
            elif now - st['since'] >= DEMO_LOW_SECS:
                to('out', now)
        aim = goal[st['leg']]
        st['want'] += max(-DEMO_RAMP * DT, min(DEMO_RAMP * DT, aim - st['want']))
        if st['leg'] == 'enter':
            return t['cyc']
        off = st['want'] - st['g']
        st['sum'] = max(-1.0, min(1.0, st['sum'] + 0.45 * off * DT))
        return max(-1.0, min(1.0, t['cyc'] - 0.25 * off - st['sum'] + 0.008 * obs['pitchRate']))
    rows = fly(af, t, DEMO_KT, gwt, rho, pa, DEMO_LONGEST, stick)
    base, nrBase = rows[20]['tq'], rows[20]['nr']
    end = st['legs'].get('out', DEMO_LONGEST - 1.5) + 1.5
    seen = [r for r in rows if 2.0 <= r['t'] <= end]
    print('%.0f lb, collective held at %.3f, torque %.1f%% in level flight at %.0f kt' % (gwt / T.LB_TO_KG, t['coll'], base, DEMO_KT))
    print('    t |   g    kt   torque  from the start   Nr %   from the start | stick fwd  nose  climb ft/min | induced   drag    air   flap | cone')
    for r in seen:
        if round(r['t'] * 10) % 5:
            continue
        print('  %4.1f | %4.2f  %4.0f   %5.1f       %+5.1f       %5.1f     %+4.1f        |  %+.2f    %+4.0f    %+6.0f     | %5.1f   %5.1f  %5.1f  %5.1f | %4.1f' % (
            r['t'], r['g'], r['kts'], r['tq'], r['tq'] - base, r['nr'] * 101.0, (r['nr'] / nrBase - 1.0) * 100.0, r['cyc'], r['pitch'], r['fpm'],
            r['induced'], r['drag'], r['air'], r['flap'], r['cone']))
    for leg in ('high', 'low'):
        if leg not in st['legs']:
            print('It never got to the %s g.' % leg)
    if 'low' in st['legs']:
        print('2 g from %.1f s, 110 kt at %.1f s: %.1f s to lose 20 kt' % (st['legs']['high'], st['legs']['low'], st['legs']['low'] - st['legs']['high']))
    tq, nr = [r['tq'] - base for r in seen], [(r['nr'] / nrBase - 1.0) * 100.0 for r in seen]
    print('g %.2f to %.2f. Torque %+.1f to %+.1f points (the aircraft about 5 each way). Rotor speed %+.1f to %+.1f%% (about 2)' % (
        min(r['g'] for r in seen), max(r['g'] for r in seen), min(tq), max(tq), min(nr), max(nr)))


def apply_tries(af, tried):
    """The --try values put on an airframe, in memory."""
    main = [r for r in af.bet if r.type == R.MAIN][0]
    for name, value in tried:
        if name == 'delta3':
            main.delta3 = value
        elif name == 'low':
            main.coll[0] = value
        elif name == 'gov':
            #The Np governor's gains, a share of the pack's
            kp, ki, kd, limit = E.CFG['Engines']['Engine01']['Governor']['pid']
            E.OVERRIDES['pid'] = [kp * value, ki * value, kd * value, limit / value]
        elif name == 'drag':
            front = af.fus['fuselageFront']
            front['dragCoefTable'] = [[alt, cd * value] for alt, cd in front['dragCoefTable']]
        else:
            raise SystemExit('--try takes delta3=, low=, gov= and drag=')
    return main


def report_pull(rpt, t0, secs, tried, correction):
    """A logged pull on the pilot's own stick, nothing helping it (loopbench.py), beside the flight. The rig's controls
    are shifted by what balances it at the start, the moments nothing and the g the log's, so only the pilot's movements are flown."""
    rows = LB.load(rpt)
    f = lambda r, k: float(r[k])
    whole, bench = LB.A.Airframe, LB.bench

    def changed(bc, cg):
        af = whole(bc, cg)
        if tried:
            apply_tries(af, tried).torqueCorrection = correction
        return af

    def balanced(af, b, gwt, rho, pa, length, sched, cyc0, lat0, *rest, **named):
        s, W = sched(0.0), gwt * E.GRAVITY
        g = f(min(rows, key=lambda q: abs(f(q, 't') - t0)), 'loadFactorG')

        def res(y):
            F, M, _ = af.forces(b.vel_model(), y[1], y[2], y[3], y[0], rho, pa, gwt=gwt, angVel=[-v for v in b.rate], mixPedal=y[3])
            return [F[2] / W - g] + [v / W for v in M]
        was = [s['coll'], s['cyc'], s['cycLR'], s['foot']]
        y, left = T.newton(res, was, [1e-5] * 4, [0.05, 0.1, 0.1, 0.1])
        if max(abs(v) for v in left) > 1e-4:
            raise SystemExit('The start of the pull does not balance: %.4f left' % max(abs(v) for v in left))
        d = [p - q for p, q in zip(y, was)]
        print('Shifted to balance: collective %+.3f, stick fwd %+.3f, left %+.3f, pedal %+.3f' % tuple(d))

        def shifted(t):
            q = dict(sched(t))
            q['coll'], q['cyc'], q['cycLR'], q['foot'] = q['coll'] + d[0], q['cyc'] + d[1], q['cycLR'] + d[2], q['foot'] + d[3]
            return q
        return bench(af, b, gwt, rho, pa, length, shifted, cyc0 + d[1], lat0 + d[2], *rest, **named)
    LB.A.Airframe, LB.bench = changed, balanced
    try:
        out, _ = LB.window(rows, t0, secs, every=0.1, stick=True)
    finally:
        LB.A.Airframe, LB.bench = whole, bench
    print('The pull at t %.1f: flight | rig' % t0)
    print('    t | pitch rate    | nose        | g           | kt')
    for o in out:
        if round(o['t'] * 10) % 2:
            continue
        r = min(rows, key=lambda q: abs(f(q, 't') - t0 - o['t']))
        print('  %3.1f | %+5.0f %+5.0f   | %+4.0f %+4.0f   | %4.2f %4.2f  | %3.0f %3.0f' % (
            o['t'], -f(r, 'pRateDps'), o['pitchRate'], f(r, 'pitch'), o['pitch'], f(r, 'loadFactorG'), o['g'], f(r, 'kts'), o['kts']))


if __name__ == '__main__':
    ap = T.args(argparse.ArgumentParser(description=__doc__.split('\n')[0]))
    ap.add_argument('--flight', help='the flight test: its conditions, stick and what the aircraft did')
    ap.add_argument('--try', nargs='+', default=[], dest='tried', metavar='NAME=VALUE', help='changed in memory: delta3=, low=, gov=, drag=')
    ap.add_argument('--demo', action='store_true', help='the high and low g demonstration')
    ap.add_argument('--pull', nargs=3, metavar=('RPT', 'T0', 'SECS'), help='a logged pull on the pilot\'s own stick')
    ap.add_argument('--rows', action='store_true', help='with --flight: the flight through time')
    ap.add_argument('--turns', nargs='+', type=float, help='KT G...: steady turns')
    ap.add_argument('--level', action='store_true', help='with --turns: the collective holds the height')
    ap.add_argument('--coll', type=float, help='with --turns: the collective held, in place of level flight\'s. 0 is an autorotation: its torque is what is left to slow the rotor')
    a = ap.parse_args()
    if sum(map(bool, (a.turns, a.flight, a.demo, a.pull))) != 1 or not a.targets:
        ap.error('give --targets, and one of --flight, --demo, --pull and --turns')
    if a.flight:
        flight = T.load_targets(a.flight)['cond']
        a.gwt, a.pa, a.fat = (flight[n] if getattr(a, n) is None else getattr(a, n) for n in ('gwt', 'pa', 'fat'))
    af, targets, gwt, pa, rho = T.setup(a)
    if af.bet is None:
        raise SystemExit('torquetest is the BET rotor\'s: set BMKHS_ROTOR_MODEL=1')
    for r in af.bet:
        r.__class__ = Split
    if a.tried:
        tried = [(n, float(v)) for n, v in (s.split('=') for s in a.tried)]
        apply_tries(af, tried)
        c = targets['cond']
        fitPa = c.get('pa', 0.0)
        found = TF.fit_torque(af, targets, c['gwt'], S.A.density(fitPa, c.get('fat', 15.0)), fitPa, a.wings_level_from)
        print('Tried: %s. Correction: %s' % (' '.join(a.tried), ' '.join('%.0f:%.2f' % (kt, k) for kt, k, _, _ in found)))
    if a.pull:
        report_pull(a.pull[0], float(a.pull[1]), float(a.pull[2]), tried if a.tried else [], af.bet[0].torqueCorrection)
        raise SystemExit(0)
    if a.demo:
        report_demo(af, gwt, rho, pa, a)
        raise SystemExit(0)
    kt = a.turns[0] if a.turns else flight['kt']
    if a.turns:
        turns(af, kt, a.turns[1:], gwt, rho, pa, a.wings_level_from, a.level, a.coll)
    else:
        report_flight(af, kt, gwt, rho, pa, flight, a)
