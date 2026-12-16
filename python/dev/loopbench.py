"""A control law flown on the rig in the pilot's place - a stretch of a logged flight, or a held trim.

Tuning a loop by flying it is slow and tells you little: every flight is different. Tuning it on
paper misses what the aircraft does. This takes a window out of a real flight - the collective the
pilot moved, the attitude they held - starts the rig's rigid body from the logged state, and flies
it with the pilot's own logged pedal and with each law you give it. The first run is the check that
the bench is honest; the others are the tuning.

Run it:  set BMKHS_CONFIG=<pack>\\config\\bmkhs_config
         python python/dev/loopbench.py [Arma3.rpt] --t0 131.5 --secs 16 --rows 2.4,8,0.03,0.5 2.4,4,0.03,0.5
         python python/dev/loopbench.py --t0 125.5 --secs 14 --step 0.5 --rows 2.4,8,0.03,0.5
         python python/dev/loopbench.py [Arma3.rpt] --t0 198 --settle 10 --secs 16 --laws switch A B B:8
         python python/dev/loopbench.py --trim 60 --hold-ft 120 --secs 120 --targets python/dev/fits/<pack>_targets.txt --laws A B
         python python/dev/loopbench.py [Arma3.rpt] --t0 169 --secs 6 --step 0.2 --stick

The RPT must hold a flight log (CBA setting Enable Flight Log) flown on Core's rigid body; with
none given, the newest in %LOCALAPPDATA%\\Arma 3 is read. --t0 is the log's own time (its `t`
column - read it with flightlog.py), at a moment the aircraft is steady.

What is replayed from the log: the collective, and the pitch and bank the pilot held (a plain hold
on the cyclic stands in for the hands - it is test equipment, not a Core loop). The weight, center
of mass, bounding center and air come from the log too. What is flown fresh: the pedal. The
aircraft's control mixing acts on it as in Core: the foot is the pilot's pedal the mixing reads.

    logged foot   the pedal as the log has it - the pilot's own feet, or auto pedal's foot if it
                  was on. If the rig's ball and sideslip follow the flight's, the bench is good
                  for that window. If they do not, do not tune on it: find out why first.
    each --rows   pidAutoPedalAero[] {kp, ki, kd, limit}: the forward-flight law as
                  fn_inputAutoPedal runs it on the rigid body - the ball through its deadband,
                  the take-over from the foot, kd on the yaw rate, and the foot's stroke.
    each --laws   the forward-flight pedal on the pack's pidAutoPedalNtt[] and pidAutoPedalAero[],
                  from nose-to-tail low to the ball centered high:
                    switch   as fn_inputAutoPedal does today: one loop at a time, the ball above
                             AUTOPEDAL_AERO_IN_FT and _KTS, nose-to-tail below _OUT_FT or _OUT_KTS
                    A        candidate: the two loops' pedals weighted by height - all nose-to-tail
                             at BLEND_FT[0] and under, all ball at BLEND_FT[1] and over - each loop
                             running while it has weight, as the heading hold blends heading and ball
                    B        candidate: the same weight on one integral - each frame the pedal moves
                             by each loop's push, weighted, and both carry on from the pedal the
                             blend gave, so a change of weight never steps the pedal
                    A:T B:T  the same, the weight crossing the band no faster than T seconds
                  The speed gate is today's in every law: under AUTOPEDAL_AERO_OUT_KTS nose-to-tail
                  alone. The height and ground speed the laws schedule on are the flight's (the rig
                  has no ground).

--settle S starts the rig S seconds before --t0, so a law has settled by --t0; only --t0 on is
printed and summed.

--trim KT flies from the rig's level trim at KT (trim6: ball centered, wings level) in place of a
log, held at --hold-ft: the collective at trim, the hands on the trim's pitch and bank, the foot
starting on the trim's pedal. It takes --targets, or --gwt, --bc and --cg, as trim6 does. It is the
case a window rarely holds long enough: level flight inside the band. With --ramp-ft FROM TO the
height the laws schedule on runs from FROM to TO at --fpm once --settle is flown, the aircraft
still level at trim: the blend alone, without the collective a real climb moves.

--stick flies the pilot's logged cyclic over the logged force trim in place of the hands, from the
logged pitch, roll and yaw rates, and prints pitch and the three rates beside the flight's. Nothing
holds the attitude, so the rig drifts off the flight in time: keep the window to a few seconds, and
fly one the change does not touch first - if the rig does not follow that one, do not trust the next.

The SAS's yaw row damps throughout, inside its authority, as in the aircraft; with --stick its pitch
and roll rows do too.

Printed: the flight, the logged foot on the rig and each law side by side through the window
(foot / ball / sideslip / yaw rate), then per run the largest yaw rate and sideslip, the time the
ball spent outside 0.006 g, how far the foot went, and its fastest stroke over 0.1 s.

Pick windows that cover what the loop has to do, and judge a row on ALL of them at once: a steady
collective change at speed (how quickly the ball comes back - compare with a pilot's own flight),
an upset (collective dumped and pulled back - does it stay calm), a full-power climb-out (does the
foot run to its limit), a turn. A row that wins one window and loses another is not the answer.

In the air only, out of ground effect; forward flight only (no hover regime). If this file and the
SQF ever disagree, the SQF is right - A and B are candidates the SQF does not run yet.
"""
import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
import airframe as A  # noqa: E402
import flightlog as FL  # noqa: E402
import sixdof as S  # noqa: E402
import trim6 as T  # noqa: E402

AERO_DEADBAND_G = 0.004  # core.hpp AUTOPEDAL_AERO_DEADBAND_G
NTT_DEADBAND_DEG = 0.750  # core.hpp AUTOPEDAL_NTT_DEADBAND_DEG
AERO_IN = (50.0, 50.0)  # core.hpp AUTOPEDAL_AERO_IN_FT / _KTS - the ball above both
AERO_OUT = (45.0, 45.0)  # core.hpp AUTOPEDAL_AERO_OUT_FT / _KTS - nose-to-tail below either
BLEND_FT = (50.0, 200.0)  # candidate: all nose-to-tail at and under the first, all ball at and over the second
FOOT_RATE = (8.0, 0.2, 1.0)  # core.hpp AUTOPEDAL_FOOT_RATE_PER / _MIN / _MAX
D_COEF = 0.3  # fn_pidRun's derivative low-pass
BALL_BAND = 0.006  # g - the ball counted as out past this
STROKE_SECS = 0.1  # s - the foot's stroke measured over this, about the flight log's interval

_f = lambda r, k: float(r[k])
_vec = lambda s: [float(v) for v in s.split('|')]
_clamp = lambda v, lo, hi: max(lo, min(hi, v))


def foot_of(r):
    """The pedal the log row had going out, before the SAS: auto pedal's foot, or the pilot's over the trim
    with the heading hold's command."""
    if r.get('apOn') == '1':
        return _f(r, 'apPos')
    return A.input_interp(_f(r, 'pedal'), _f(r, 'ftYaw')) + _f(r, 'hdgY')


def load(path):
    """The longest flight-log table of an RPT, rows as dicts."""
    tabs = [rs for _, rs in FL.tables(path)]
    if not tabs:
        raise SystemExit('No flight log in ' + path)
    return max(tabs, key=len)


def band(v, width):
    """fn_inputAutoPedal's pilot deadband: nothing inside it, the band taken off outside."""
    return 0.0 if abs(v) <= width else v - math.copysign(width, v)


def weight(ft):
    """The candidate blend's share for the ball: 0 at BLEND_FT[0] and under, 1 at BLEND_FT[1] and over."""
    return _clamp((ft - BLEND_FT[0]) / (BLEND_FT[1] - BLEND_FT[0]), 0.0, 1.0)


class Pid:
    """fn_pidCreate / fn_pidRun / fn_pidReset on a {kp, ki, kd, limit} row, with fn_inputAutoPedal's take-over."""

    def __init__(self, row):
        self.kp, self.ki, self.kd, limit = row
        self.clamp = limit / self.ki if self.ki else 0.0
        self.reset()

    def reset(self):
        self.i, self.d, self.prev, self.out = 0.0, 0.0, None, 0.0

    def take_over(self, pedal, err):
        """_takeOver: a loop fresh from reset starts from the pedal given."""
        if self.prev is None:
            self.i = _clamp((pedal - self.kp * err) / self.ki if self.ki else 0.0, -self.clamp, self.clamp)
            self.prev = err

    def carry_on(self, pedal, err):
        """The take-over every frame: the loop carries on from the pedal given, not its own last output."""
        if self.prev is None:
            self.take_over(pedal, err)
        elif self.ki:
            self.i = _clamp(self.i + (pedal - self.out) / self.ki, -self.clamp, self.clamp)

    def run(self, err, dt):
        prev = err if self.prev is None else self.prev
        self.i = _clamp(self.i + err * dt, -self.clamp, self.clamp)
        self.d += D_COEF * ((err - prev) / dt - self.d)
        self.prev = err
        self.out = self.kp * err + self.ki * self.i + self.kd * self.d
        return self.out


class Feet:
    """Auto pedal's foot in forward flight, the pilot off the pedals: the loops' pedal, and the foot that
    strokes to it. law 'aero' is one row alone (--rows); 'switch', 'A' and 'B' are --laws on the pack's two
    rows. floor: the fewest seconds the weight takes across the band, 0 to follow the height."""

    def __init__(self, law, foot, aeroRow, nttRow=None, floor=0.0, ft=0.0, gs=0.0, regime=''):
        self.law, self.foot, self.floor = law, foot, floor
        self.aero, self.ntt = Pid(aeroRow), Pid(nttRow or aeroRow)
        self.regime = regime if regime in ('ntt', 'aero') else ('aero' if ft > AERO_IN[0] and gs > AERO_IN[1] else 'ntt')
        self.fast = gs > AERO_IN[1] or regime == 'aero'
        self.w = weight(ft) if self.fast else 0.0
        self.pedal = foot  # the loops' pedal last frame

    def _aero(self, err, yaw, dt, pedal, carry):
        """The ball's loop. On the rigid body its kd damps the yaw rate, not the ball's rate."""
        p = self.aero
        (p.carry_on if carry else p.take_over)(pedal, err)
        p.out = p.run(err, dt) - p.kd * (p.d + yaw)
        return p.out

    def _ntt(self, err, dt, pedal, carry):
        """The nose-to-tail loop."""
        (self.ntt.carry_on if carry else self.ntt.take_over)(pedal, err)
        return self.ntt.run(err, dt)

    def _weight(self, ft, gs, dt):
        """The ball's share. The speed gate is today's: under it nose-to-tail alone, over it the height's share at once."""
        if self.fast and gs < AERO_OUT[1]:
            self.fast = False
        elif not self.fast and gs > AERO_IN[1]:
            self.fast, self.w = True, weight(ft)
        want = weight(ft) if self.fast else 0.0
        if not self.fast or self.floor <= 0.0:
            self.w = want
        else:
            self.w += _clamp(want - self.w, -dt / self.floor, dt / self.floor)
        return self.w

    def step(self, obs, body, ft, gs, dt):
        """One frame: the rig's state, the height and ground speed the law schedules on. Returns the foot."""
        #The ground track off the nose (the rig's air is still) and the ball, each as its PID's error
        vm = body.vel_model()
        h = math.hypot(vm[0], vm[1])
        eN = band(math.degrees(math.asin(vm[0] / h)) if h > 0.0 else 0.0, NTT_DEADBAND_DEG)
        eA = -band(obs['ball'], AERO_DEADBAND_G)
        yaw = obs['yawRate']
        if self.law == 'aero':
            pedal = self._aero(eA, yaw, dt, self.foot, False)
        elif self.law == 'switch':
            if self.regime == 'ntt' and ft > AERO_IN[0] and gs > AERO_IN[1]:
                self.regime = 'aero'
                self.ntt.reset()
            if self.regime == 'aero' and (ft < AERO_OUT[0] or gs < AERO_OUT[1]):
                self.regime = 'ntt'
                self.aero.reset()
            pedal = self._aero(eA, yaw, dt, self.foot, False) if self.regime == 'aero' else self._ntt(eN, dt, self.foot, False)
        else:
            w = self._weight(ft, gs, dt)
            if w <= 0.0:
                self.aero.reset()
            if w >= 1.0:
                self.ntt.reset()
            if self.law == 'A':
                #Each loop from the foot, its own pedal weighted
                pA = _clamp(self._aero(eA, yaw, dt, self.foot, False), -1.0, 1.0) if w > 0.0 else 0.0
                pN = _clamp(self._ntt(eN, dt, self.foot, False), -1.0, 1.0) if w < 1.0 else 0.0
            else:
                #B: with both weighted, both carry on from the pedal the blend gave
                both = 0.0 < w < 1.0
                start = self.pedal if both else self.foot
                pA = self._aero(eA, yaw, dt, start, both) if w > 0.0 else 0.0
                pN = self._ntt(eN, dt, start, both) if w < 1.0 else 0.0
            pedal = w * pA + (1.0 - w) * pN
        self.pedal = _clamp(pedal, -1.0, 1.0)
        #The foot strokes to it, faster the further it has to go, and stops on it
        toGo = self.pedal - self.foot
        rate = _clamp(FOOT_RATE[0] * abs(toGo), FOOT_RATE[1], FOOT_RATE[2])
        self.foot += math.copysign(min(rate * dt, abs(toGo)), toGo)
        return self.foot


def bench(af, b, gwt, rho, pa, secs, sched, cyc0, lat0, feet=None, settle=0.0, dt=0.025, every=0.5, ball0=None, stick=False):
    """Flies settle + secs. sched(t) gives the hands' pitch and bank, the collective, the height (ft) and ground
    speed (kt) the laws schedule on, and the logged foot. feet None: that foot. stick: sched's own cyclic, cyc and
    cycLR, in place of the hands. Returns the observations from settle on, t counted from there, and the foot's
    fastest stroke over STROKE_SECS from settle on."""
    gain, auth = S.sas_rows()
    st = dict(pInt=0.0, rInt=0.0, feet=[])

    def controls(t, obs, body):
        s = sched(t)
        if stick:
            cyc = s['cyc'] + _clamp(gain[0] * math.degrees(body.rate[0]), -auth[0], auth[0])
            lat = s['cycLR'] + _clamp(gain[1] * math.degrees(body.rate[1]), -auth[1], auth[1])
        else:
            #The hands: the pitch and bank held on the cyclic - test equipment
            ep, er = obs['pitch'] - s['pitch'], obs['bank'] - s['bank']
            st['pInt'] += ep * dt
            st['rInt'] += er * dt
            cyc = cyc0 + 0.06 * ep + 0.06 * st['pInt'] + 0.012 * math.degrees(body.rate[0])
            lat = lat0 + 0.02 * er + 0.02 * st['rInt'] + 0.01 * math.degrees(body.rate[1])
        foot = s['foot'] if feet is None else feet.step(obs, body, s['ft'], s['gs'], dt)
        st['feet'].append((t, foot))
        sas = _clamp(gain[2] * math.degrees(body.rate[2]), -auth[2], auth[2])
        obs['foot'] = foot
        return cyc, lat, foot + sas, s['coll'], foot
    out = S.fly(af, b, controls, gwt, rho, pa, settle + secs, dt=dt, every=every, ball0=ball0)
    out = [o for o in out if o['t'] >= settle - 1e-9]
    for o in out:
        o['t'] -= settle
    n, fs = max(1, round(STROKE_SECS / dt)), st['feet']
    stroke = max((abs(fs[i][1] - fs[i - n][1]) / (fs[i][0] - fs[i - n][0]) for i in range(n, len(fs)) if fs[i - n][0] >= settle - 1e-9), default=0.0)
    return out, stroke


def window(rows, t0, secs, feet=None, settle=0.0, dt=0.025, every=0.5, stick=False):
    """Flies t0..t0+secs from the logged state at t0 - settle. feet None: the logged foot. Otherwise
    feet(foot, ft, gs, regime) makes the Feet, from the row the rig starts on. stick: the logged cyclic, from the
    logged rates."""
    start = t0 - settle
    at = lambda t: max((r for r in rows if _f(r, 't') <= t), key=lambda r: _f(r, 't'))
    r0 = min(rows, key=lambda r: abs(_f(r, 't') - start))
    gwt, rho = _f(r0, 'massKg'), _f(r0, 'rho')
    af = A.Airframe(_vec(r0['bc']), _vec(r0['com']))
    trim = dict(pitch=_f(r0, 'pitch'), bank=_f(r0, 'bank'), beta=_f(r0, 'betaDeg'))
    b = S.from_trim(trim, _f(r0, 'kts'), climbFpm=_f(r0, 'vsFpm'))
    if stick:
        #The log's rates are + nose down, + roll left, + nose right; the body's + nose up, + roll right, + nose left
        b.rate = [-math.radians(_f(r0, k)) for k in ('pRateDps', 'rRateDps', 'yRateDps')]
    #The cyclic the log row had going out, before the SAS: the pilot's over the trim, with the attitude hold's command
    cyclic = lambda r: (A.input_interp(_f(r, 'cyc'), _f(r, 'ftPitch')) + _f(r, 'attP'), A.input_interp(_f(r, 'cycLR'), _f(r, 'ftRoll')) + _f(r, 'attR'))
    cyc0, lat0 = cyclic(r0)[0] + _f(r0, 'sasP'), cyclic(r0)[1] + _f(r0, 'sasR')

    def sched(t):
        r = at(start + t)
        cyc, lat = cyclic(r)
        return dict(pitch=_f(r, 'pitch'), bank=_f(r, 'bank'), cyc=cyc, cycLR=lat, coll=_f(r, 'coll'), ft=_f(r, 'radAltFt'), gs=_f(r, 'gsKts'), foot=foot_of(r))
    if feet is not None:
        feet = feet(foot_of(r0), _f(r0, 'radAltFt'), _f(r0, 'gsKts'), r0['apMode'] if r0.get('apOn') == '1' else '')
    return bench(af, b, gwt, rho, 0.0, secs, sched, cyc0, lat0, feet, settle, dt, every, _f(r0, 'betaG'), stick)


def summary(run):
    out, stroke = run
    return (max(abs(o['yawRate']) for o in out), max(abs(o['beta']) for o in out), max(abs(o['ball']) for o in out),
            sum(1 for o in out if abs(o['ball']) > BALL_BAND) * (out[1]['t'] - out[0]['t']), min(o['foot'] for o in out), max(o['foot'] for o in out), stroke)


def makers(a):
    """(name, make(foot, ft, gs, regime)) for each --rows and --laws entry."""
    out = [('%g %g %g %g' % row, lambda foot, ft, gs, regime, row=row: Feet('aero', foot, row))
           for row in (tuple(float(v) for v in s.split(',')) for s in a.rows)]
    if a.laws:
        fc = A._load('helisim_flightControls.hpp')
        missing = [k for k in ('pidAutoPedalNtt', 'pidAutoPedalAero') if k not in fc]
        if missing:
            raise SystemExit('The pack declares no ' + ' or '.join(k + '[]' for k in missing) + ' (helisim_flightControls.hpp)')
    for s in a.laws:
        law, _, floor = s.partition(':')
        if law not in ('switch', 'A', 'B') or (floor and law == 'switch'):
            raise SystemExit('--laws takes switch, A, B, A:T or B:T, not ' + s)
        out.append((s, lambda foot, ft, gs, regime, law=law, floor=float(floor or 0.0):
                    Feet(law, foot, fc['pidAutoPedalAero'], fc['pidAutoPedalNtt'], floor, ft, gs, regime)))
    return out


if __name__ == '__main__':
    ap = T.args(argparse.ArgumentParser(description=__doc__.split('\n')[0]))
    ap.add_argument('rpt', nargs='?')
    ap.add_argument('--t0', type=float, help='the log\'s t at the start of the window')
    ap.add_argument('--secs', type=float, default=16.0)
    ap.add_argument('--step', type=float, default=2.0, help='seconds between printed lines')
    ap.add_argument('--settle', type=float, default=0.0, help='seconds flown before --t0, not printed - to the half second')
    ap.add_argument('--rows', nargs='*', default=[], help='pidAutoPedalAero rows to fly: kp,ki,kd,limit')
    ap.add_argument('--laws', nargs='*', default=[], help='forward-flight laws on the pack\'s rows: switch, A, B, A:T, B:T')
    ap.add_argument('--stick', action='store_true', help='with --t0: the pilot\'s logged cyclic in place of the hands, from the logged rates')
    ap.add_argument('--trim', type=float, default=None, help='kt: fly from the rig\'s level trim, not a log')
    ap.add_argument('--hold-ft', type=float, default=120.0, help='with --trim: the radar altitude held, ft')
    ap.add_argument('--ramp-ft', type=float, nargs=2, default=None, help='with --trim: the radar altitude run FROM TO, ft')
    ap.add_argument('--fpm', type=float, default=1000.0, help='with --ramp-ft: how fast, ft/min')
    a = ap.parse_args()
    made = makers(a)
    names = [n for n, _ in made]
    settle = round(a.settle / 0.5) * 0.5
    if a.trim is None:
        if a.t0 is None:
            ap.error('give --t0, or --trim')
        rows = load(a.rpt or FL.newest_rpt())
        every = min(0.5, a.step)
        runs = [window(rows, a.t0, a.secs, m, settle, every=every, stick=a.stick) for m in [None] + [m for _, m in made]]
        at = lambda t: max((r for r in rows if _f(r, 't') <= t), key=lambda r: _f(r, 't'))
        r0 = at(a.t0)
        print('From t %.1f%s: %.0f kt, %.0f ft, %.0f kg, torque %.0f%%. foot / ball / sideslip / yaw rate (deg/s, + nose right)' % (
            a.t0, ' (settled from %.1f)' % (a.t0 - settle) if settle else '', _f(r0, 'kts'), _f(r0, 'radAltFt'), _f(r0, 'massKg'), _f(r0, 'tq1') * 100))
        names = ['logged foot on rig'] + names
        print('      t  coll torque    ft | flight                    | ' + ' | '.join(n.ljust(25) for n in names))
        for i, o in enumerate(runs[0][0]):
            if abs(o['t'] / a.step - round(o['t'] / a.step)) > 1e-6:
                continue
            r = at(a.t0 + o['t'])
            print('  %6.1f %.2f %4.0f%% %5.0f | %+.2f %+.4f %+5.1f %+5.1f | ' % (
                a.t0 + o['t'], _f(r, 'coll'), _f(r, 'tq1') * 100, _f(r, 'radAltFt'), foot_of(r), _f(r, 'betaG'), _f(r, 'betaDeg'), _f(r, 'yRateDps'))
                + ' | '.join('%+.2f %+.4f %+5.1f %+5.1f' % (u[0][i]['foot'], u[0][i]['ball'], u[0][i]['beta'], u[0][i]['yawRate']) for u in runs))
        if a.stick:
            print('The logged cyclic. pitch / pitch rate / roll rate / yaw rate (deg, deg/s: + nose up, + roll right, + nose right) / kt')
            print('      t  cyc fwd left | flight                          | ' + ' | '.join(n.ljust(31) for n in names))
            for i, o in enumerate(runs[0][0]):
                if abs(o['t'] / a.step - round(o['t'] / a.step)) > 1e-6:
                    continue
                r = at(a.t0 + o['t'])
                print('  %6.1f   %+.2f %+.2f | %+6.1f %+6.1f %+6.1f %+6.1f %4.0f | ' % (
                    a.t0 + o['t'], o['cyc'], o['cycLR'], _f(r, 'pitch'), -_f(r, 'pRateDps'), -_f(r, 'rRateDps'), _f(r, 'yRateDps'), _f(r, 'kts'))
                    + ' | '.join('%+6.1f %+6.1f %+6.1f %+6.1f %4.0f' % (u[0][i]['pitch'], u[0][i]['pitchRate'], u[0][i]['rollRate'], u[0][i]['yawRate'], u[0][i]['kts']) for u in runs))
    else:
        af, targets, gwt, pa, rho = T.setup(a)
        t = T.sweep(af, [a.trim], gwt, rho, pa, a.wings_level_from)[a.trim]
        if not t['ok']:
            raise SystemExit('%.0f kt does not trim' % a.trim)
        ft0, ft1 = a.ramp_ft or (a.hold_ft, a.hold_ft)
        height = lambda s: ft0 + math.copysign(min(max(s - settle, 0.0) * a.fpm / 60.0, abs(ft1 - ft0)), ft1 - ft0)
        sched = lambda s: dict(pitch=t['pitch'], bank=t['bank'], coll=t['coll'], ft=height(s), gs=a.trim, foot=t['pedal'])
        runs = [bench(af, S.from_trim(t, a.trim), gwt, rho, pa, a.secs, sched, t['cyc'], t['cycLR'],
                      None if m is None else m(t['pedal'], ft0, a.trim, ''), settle, ball0=t['ball']) for m in [None] + [m for _, m in made]]
        print('From the %.0f kt trim, %s: pitch %+.2f bank %+.2f sideslip %+.2f pedal %+.3f.' % (
            a.trim, 'held at %.0f ft' % ft0 if ft0 == ft1 else '%.0f to %.0f ft at %.0f ft/min' % (ft0, ft1, a.fpm),
            t['pitch'], t['bank'], t['beta'], t['pedal']))
        print('foot / ball / sideslip / yaw rate (deg/s, + nose right)')
        names = ['trim pedal held'] + names
        print('      t     ft | ' + ' | '.join(n.ljust(25) for n in names))
        for i, o in enumerate(runs[0][0]):
            if abs(o['t'] / a.step - round(o['t'] / a.step)) > 1e-6:
                continue
            print('  %6.1f %6.0f | ' % (o['t'], height(o['t'] + settle)) + ' | '.join(
                '%+.2f %+.4f %+5.1f %+5.1f' % (u[0][i]['foot'], u[0][i]['ball'], u[0][i]['beta'], u[0][i]['yawRate']) for u in runs))
    print('largest yaw rate deg/s | largest sideslip deg | largest ball g | seconds the ball is outside %.3f | foot range | fastest stroke pedal/s' % BALL_BAND)
    for n, u in zip(names, runs):
        print('  %-25s %5.0f | %5.1f | %.3f | %5.1f | %+.2f .. %+.2f | %.2f' % ((n,) + summary(u)))
