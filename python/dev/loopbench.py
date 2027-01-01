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
         python python/dev/loopbench.py [Arma3.rpt] --t0 175.6 --secs 12 --hover pack 0.01,0.01,0.0001,1/pack
         python python/dev/loopbench.py --trim 0 --secs 16 --keys 0:1 R:1.5 0:4 L:1.5 0:4 --targets python/dev/fits/<pack>_targets.txt --hover pack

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
                    switch   one loop at a time, the ball at any g and bank, above
                             AUTOPEDAL_AERO_IN_FT and _KTS, nose-to-tail below _OUT_FT or _OUT_KTS
                    A        candidate: the two loops' pedals weighted by height - all nose-to-tail
                             at BLEND_FT[0] and under, all ball at BLEND_FT[1] and over - each loop
                             running while it has weight, as the heading hold blends heading and ball
                    B        candidate: the same weight on one integral - each frame the pedal moves
                             by each loop's push, weighted, and both carry on from the pedal the
                             blend gave, so a change of weight never steps the pedal
                    P        as Core flies it: 'switch', but the ball is only steered by near 1 g. A pull or a push moves the
                             ball with no slip there, so away from 1 g its loop waits, and the nose is kept on the
                             flight path it had in trim: pidAutoPedalNtt's kp on the slip off it, the yaw damped
                             The ball is let go by the bank too, by the g a level turn at that bank pulls, and only the
                             yaw over that turn's own is damped, so no pedal is stored for the roll out
                    A:T B:T  the same, the weight crossing the band no faster than T seconds
                  The speed gate is today's in every law: under AUTOPEDAL_AERO_OUT_KTS nose-to-tail
                  alone. The height and ground speed the laws schedule on are the flight's (the rig
                  has no ground).
    each --hover  auto pedal whole, as fn_inputAutoPedal runs it in the air: the heading held under
                  AUTOPEDAL_NTT_SPD, the pilot's pedal key, the rate command it works
                  (fn_inputRateCommand), the stroke that stops the turn and the heading taken after
                  it, then nose-to-tail and the ball as 'P'. 'pack' is the pack's rows;
                  YAW/HDG is a row for pidRateCommandYaw[] and one for pidAutoPedalHdg[], {kp, ki, kd,
                  limit}, either of them 'pack'. 'set' for YAW is a candidate for the hover: a held key puts the foot
                  on one pedal and leaves it there, the pedal whose yaw moment is zero with the aircraft turning at
                  yawRate, the SAS off, and what the SAS takes out added to it; let go, the foot goes to the same pedal the other way, by the share of
                  yawRate the nose still has, and so back to the trim as it stops. The rates are the tail rotor's yawRate. The key
                  is the log's, or --keys with --trim. Start it where the heading is held and the
                  aircraft steady: the log does not carry the loop's state. It prints the yaw rate,
                  then for each press what it asked, the most it reached, what the nose did after
                  the release, and how far it had moved by the next press. In the hover a tap
                  moves the heading held.
    each --ntt    the same, auto pedal whole on the pack's rows, with this pidAutoPedalNtt[] {kp, ki, kd,
                  limit} in place of the pack's: slowing to the hover and leaving it. Beside --hover pack.
    each --feed   every --hover and --ntt run again with this autoPedalCollective[] {pedal per collective, kt}
                  in place of the pack's, which they fly otherwise: 0,40 is no feed.

--settle S starts the rig S seconds before --t0, so a law has settled by --t0; only --t0 on is
printed and summed.

--trim KT flies from the rig's level trim at KT (trim6: ball centered, wings level) in place of a
log, held at --hold-ft: the collective at trim, the hands on the trim's pitch and bank, the foot
starting on the trim's pedal. It takes --targets, or --gwt, --bc and --cg, as trim6 does. It is the
case a window rarely holds long enough: level flight inside the band. With --ramp-ft FROM TO the
height the laws schedule on runs from FROM to TO at --fpm once --settle is flown, the aircraft
still level at trim: the blend alone, without the collective a real climb moves. --keys works the pedal key
for --hover: L:S a left key held S seconds, R:S a right one, 0:S none.

--cyclic flies the cyclic on the keys, fn_inputRateCommand whole with its trim and the pack's lag, in place of the hands: --axis pitch with --keys F:S B:S
0:S, or roll with L:S R:S 0:S. --mouse takes it as the mouse does, F0.3:S a share of its travel. Per press it prints the rate at the release and
the most, the seconds to stop in, how far it went and came back, the rate left in the last 1.5 s and the stick's range.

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

In the air only, out of ground effect: no wheels, so no taxi, and no skids, so none of the feet's lift-off. A key is down or up: an analog pedal's spring-back is
not here. If this file and the SQF ever disagree, the SQF is right - A and B are candidates the SQF does not run yet.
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
NTT_SPD = 5.144  # core.hpp AUTOPEDAL_NTT_SPD, m/s forward - the heading held under it
FEEL = 0.01  # core.hpp AUTOPEDAL_FEEL - pedal per deg/s of yaw left, easing a turn to a stop
FOOT_ARRIVED = 0.01  # core.hpp AUTOPEDAL_FOOT_ARRIVED
HDG_SETTLE_DPS = 2.0  # core.hpp AUTOPEDAL_HDG_SETTLE_DPS
TAP_TIME = 0.15  # core.hpp RATECMD_TAP_TIME
TAP_SHARE = 0.25  # core.hpp RATECMD_TAP_SHARE
HDG_TAP = (1.0, 0.25)  # core.hpp AUTOPEDAL_TAP_DEG / _TIME - in the hover a key down no longer moves the heading held
EASE_YAW = 80.0  # core.hpp RATECMD_EASE_YAW, deg/s2 - in the hover a held key's rate builds from nothing at this
SET_SECS = (0.2, 0.25)  # candidate: s the foot takes to the set pedal, and back to the trim
COASTED = (10.0, 3.0)  # candidate: under the first, deg/s, and slowing by less than the second, deg/s2, a coast is over: the heading is held
TRIM_SETTLED = (1.0, 0.5)  # core.hpp RATECMD_TRIM_RATE / _TIME - the foot is the trim once the yaw is under the first for the second
G_BAND = (0.15, 0.40)  # core.hpp AUTOPEDAL_AERO_G_IN / _OUT: g off 1, the ball's loop whole inside the first, none of it past the second
PATH_SECS = 2.0  # core.hpp AUTOPEDAL_AERO_PATH_TIME - s the trimmed slip is smoothed over, near 1 g
D_COEF = 0.3  # fn_pidRun's derivative low-pass
BALL_BAND = 0.006  # g - the ball counted as out past this
#core.hpp RATECMD_DEADBAND, _EASE_CYCLIC, _HOLD_GAIN, _COAST, _TRIM_RATE, _TRIM_TIME
RC_DEADBAND, RC_EASE, RC_HOLD, RC_COAST, RC_TRIM_RATE, RC_TRIM_TIME = 0.02, 1.0, 2.0, 0.2, 1.0, 0.5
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


def key_of(r):
    """The pilot's pedal key in the log row, + right: 0 when the pedals are not the keys'."""
    return _f(r, 'kbGamepadPedal') if r.get('pedalScheme') == 'kbGamepad' else 0.0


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

    def take_over(self, pedal, err, turned=False):
        """_takeOver: a loop fresh from reset starts from the pedal given. turned: that pedal is the trim, a turn let go - its error moves the foot."""
        if self.prev is None:
            self.i = _clamp((pedal - (0.0 if turned else self.kp * err)) / self.ki if self.ki else 0.0, -self.clamp, self.clamp)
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


class Stick:
    """The cyclic on the keys or the mouse, fn_inputRateCommand on both axes, its trim with it. rows: pidRateCommandPitch[] and
    pidRateCommandRoll[]. rates: pitchRate and rollRate. In the cyclic's sense: + nose down, + roll left."""

    def __init__(self, cyc, lat, rows, rates, lag, mouse=False):
        self.trim, self.at, self.lag, self.mouse = [cyc, lat], [cyc, lat], lag, mouse
        self.pid, self.rates = [Pid(r) for r in rows], rates
        self.ref, self.held, self.rate, self.settled = [None, None], [0.0, 0.0], [0.0, 0.0], [0.0, 0.0]
        self.was = [cyc, lat]
        self.trims = [0, 0]

    def _axis(self, i, key, measured, attitude, dt):
        full = self.rates[i]
        if abs(key) < RC_DEADBAND:
            key = 0.0
        if self.ref[i] is None:
            self.ref[i] = attitude
        released = self.held[i] > 0.0 and key == 0.0
        self.held[i] = self.held[i] + dt if key else 0.0
        if key:
            command = key * full
            if not self.mouse:
                sense = math.copysign(1.0, command)
                command = sense * min(abs(command), max(sense * self.rate[i], 0.0) + full * dt / RC_EASE)
        else:
            if released:
                self.ref[i] = attitude - self.rate[i] * RC_COAST
            command = _clamp(RC_HOLD * wrap(attitude - self.ref[i]), -full, full)
        self.rate[i] = command
        out = _clamp(self.pid[i].run(command - measured, dt), -1.0, 1.0)
        calm = key == 0.0 and abs(measured) < RC_TRIM_RATE and abs(command) < RC_TRIM_RATE
        self.settled[i] = self.settled[i] + dt if calm else 0.0
        if self.settled[i] > RC_TRIM_TIME and abs(out) > RC_DEADBAND:
            self.trim[i] = A.input_cyclic(out, self.trim[i])
            self.pid[i].reset()
            out, self.settled[i] = 0.0, 0.0
            self.trims[i] += 1
        #The pack's lag, on the trim and the stick
        place = A.input_cyclic(out, self.trim[i])
        if self.lag > 0.0:
            self.at[i] = (dt * (place + self.was[i]) + (2.0 * self.lag - dt) * self.at[i]) / (2.0 * self.lag + dt)
            self.was[i] = place
        else:
            self.at[i] = place
        return self.at[i]

    def step(self, obs, keys, dt):
        return (self._axis(0, keys[0], -obs['pitchRate'], obs['pitch'], dt), self._axis(1, keys[1], -obs['rollRate'], obs['bank'], dt))


def wrap(deg):
    """An angle within half a turn."""
    return (deg + 180.0) % 360.0 - 180.0


class Feet:
    """Auto pedal's foot in the air: the loops' pedal, or the one a held key's rate command asks for, and the foot
    that strokes to it. law 'aero' is one row alone (--rows); 'switch', 'A' and 'B' are --laws on the pack's two
    rows, and 'P' with a hdgRow, a yawRow and the key's rates {tap, held} is --hover. floor: the fewest seconds
    the weight takes across the band, 0 to follow the height. off: the heading held, deg right of the nose."""

    def __init__(self, law, foot, aeroRow, nttRow=None, floor=0.0, ft=0.0, gs=0.0, regime='', hdgRow=None, yawRow=None, rates=(0.0, 0.0), off=0.0):
        self.law, self.foot, self.floor = law, foot, floor
        self.aero, self.ntt = Pid(aeroRow), Pid(nttRow or aeroRow)
        self.hdg, self.yaw, self.rates = Pid(hdgRow) if hdgRow else None, Pid(yawRow) if yawRow else None, rates
        self.trim, self.off, self.held = foot, off, None  # the pedal that holds the heading; the heading held
        self.hdgSet, self.settled = True, 0.0
        self.keyOn, self.keyTime, self.ask = False, 0.0, 0.0  # ask: the rate the key asks for, deg/s
        self.set, self.balance, self.over, self.pace = False, None, 0.0, 0.0  # 'set': on; the pedal that balances a turn; that pedal over the trim; pedal/s
        self.catch = 0.0  # 'set': pedal per deg/s of yaw left, against it, as a turn is let go: the turn's own over its rate
        self.sas = 0.0  # the SAS's pedal this frame
        self.yawWas, self.slowing = 0.0, 0.0  # yaw rate last frame; how fast the turn is slowing, smoothed, deg/s2
        self.let = False  # a turn let go on the ball's loop this frame: it starts from the trim
        self.down, self.tapDeg = 0.0, 0.0  # s the key has been down; deg tapped, not yet in the heading held
        if self.hdg and regime not in ('hdg', 'ntt', 'aero') and gs * A.KNOTS_TO_MPS < NTT_SPD:
            regime = 'hdg'
        self.regime = regime if regime in ('hdg', 'ntt', 'aero') else ('aero' if ft > AERO_IN[0] and gs > AERO_IN[1] else 'ntt')
        self.fast = gs > AERO_IN[1] or regime == 'aero'
        self.path, self.g = None, 1.0  # P: the slip in trim, deg; the load factor
        self.bank, self.turn = 0.0, 0.0  # P: bank, deg; the yaw rate of a level turn at that bank and speed, deg/s, + nose right
        self.w = weight(ft) if self.fast else 0.0
        self.pedal = foot  # the loops' pedal last frame
        self.feedRow, self.side, self.feed = (0.0, 0.0), 1.0, None  # autoPedalCollective[]; the pedal against the torque; last frame's feed

    def _feed(self, fwd, coll):
        """The collective's pedal, fading out with forward speed: what it moved since the last frame moves the pedal the
        running loop carries, and the one that holds the heading."""
        gain, kt, flat = (list(self.feedRow) + [0.0])[:3]
        if not gain or kt <= 0.0:
            return
        feed = _clamp((flat + self.side * gain * coll) * _clamp(1.0 - fwd / (kt * A.KNOTS_TO_MPS), 0.0, 1.0), -1.0, 1.0)
        d = feed - self.feed if self.feed is not None else 0.0
        self.feed = feed
        self.trim = _clamp(self.trim + d, -1.0, 1.0)
        for p in (self.hdg, self.ntt, self.aero):
            if p.prev is not None and p.ki:
                p.i = _clamp(p.i + d / p.ki, -p.clamp, p.clamp)

    def _aero(self, err, yaw, dt, pedal, carry):
        """The ball's loop. On the rigid body its kd damps the yaw rate, not the ball's rate."""
        p = self.aero
        if self.law == 'P':
            #The g a level turn at this bank pulls, whether it is pulled yet or not
            off = max(abs(self.g - 1.0), 1.0 / max(math.cos(math.radians(self.bank)), 0.05) - 1.0)
            w = _clamp((G_BAND[1] - off) / (G_BAND[1] - G_BAND[0]), 0.0, 1.0)
            if self.path is None:
                self.path = self.slip
            self.path += (self.slip - self.path) * min(dt / PATH_SECS, 1.0) * w
            p.take_over(self.trim if self.let else pedal, err * w, self.let)
            p.out = p.run(err * w, dt) - p.kd * (p.d + yaw - self.turn) + (1.0 - w) * self.ntt.kp * (self.slip - self.path)
            return p.out
        if carry:
            p.carry_on(pedal, err)
        else:
            p.take_over(self.trim if self.let else pedal, err, self.let)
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

    def _hover(self, yaw, hdg, fwd, key, dt):
        """The heading's regime and setpoint: in and out of it by forward speed, the heading taken once the yaw has
        stopped or the foot is on its pedal, the hold starting on the trim with its derivative on the yaw rate, and a
        tap's move of it. Returns the key the rate command has: none in a tap."""
        if self.regime == 'hdg' and fwd >= NTT_SPD:
            self.regime = 'ntt'
            self.hdg.reset()
        if self.regime != 'hdg' and fwd < NTT_SPD:
            self.regime = 'hdg'
            self.ntt.reset()
            self.aero.reset()
        if self.held is None:
            self.held = hdg + self.off
        was, self.down = self.down, self.down + dt if key else 0.0
        if key and self.regime == 'hdg' and self.down <= HDG_TAP[1] + 1e-9:
            if was == 0.0:
                self.tapDeg += math.copysign(HDG_TAP[0], key)
            key = 0.0
        on = key != 0.0
        if on or fwd > NTT_SPD:
            if not on and self.regime != 'aero':
                self.trim = self.foot
            self.held, self.hdgSet, self.tapDeg = hdg, not on, 0.0
        elif not self.hdgSet:
            slow = abs(yaw) < HDG_SETTLE_DPS or (self.set and abs(self.foot - self.trim + self.catch * yaw) < FOOT_ARRIVED and abs(yaw) < COASTED[0] and self.slowing < COASTED[1])
            arrived = not self.set and abs(self.foot - _clamp(self.trim - FEEL * yaw, -1.0, 1.0)) < FOOT_ARRIVED
            if slow or arrived:
                self.held, self.hdgSet = hdg, True
                self.hdg.i = _clamp(self.trim / self.hdg.ki if self.hdg.ki else 0.0, -self.hdg.clamp, self.hdg.clamp)
                self.hdg.prev, self.hdg.d = 0.0, -yaw
        if self.hdgSet and self.tapDeg:
            self.held, self.tapDeg = self.held + self.tapDeg, 0.0
        return key

    def _heading(self, yaw, hdg, dt):
        """The heading held, or the pedal that eases the turn to a stop."""
        if not self.hdgSet:
            return self.trim - self.catch * yaw if self.set else self.trim - FEEL * yaw
        err = -wrap(hdg - self.held)
        self.hdg.take_over(self.foot, err)
        return self.hdg.run(err, dt)

    def _key(self, yaw, key, dt):
        """fn_inputRateCommand on the pedal, over the trim, its rate eased in when the heading's regime has it. The holds
        start afresh after it."""
        if self.set and self.regime == 'hdg':
            for p in (self.hdg, self.ntt, self.aero):
                p.reset()
            return self.trim + self.over - self.sas
        if not self.keyOn:
            self.yaw.reset()
            #A key held past a tap is as far along as if it had eased in from the press
            self.keyTime, self.ask = 0.0, key * EASE_YAW * (self.down - dt)
        self.keyTime += dt
        ask = key * self.rates[0 if self.keyTime <= TAP_TIME else 1]
        self.ask = self.ask + _clamp(ask - self.ask, -EASE_YAW * dt, EASE_YAW * dt) if self.regime == 'hdg' else ask
        self.path = self.slip
        for p in (self.hdg, self.ntt, self.aero):
            p.reset()
        return self.trim + _clamp(self.yaw.run(self.ask - yaw, dt), -1.0, 1.0)

    def step(self, obs, body, ft, gs, dt, key=0.0, coll=0.0):
        """One frame: the rig's state, the height and ground speed the law schedules on, the pilot's pedal key and
        collective. Returns the foot."""
        #The ground track off the nose (the rig's air is still) and the ball, each as its PID's error
        vm = body.vel_model()
        self._feed(vm[1], coll)
        h = math.hypot(vm[0], vm[1])
        eN = band(math.degrees(math.asin(vm[0] / h)) if h > 0.0 else 0.0, NTT_DEADBAND_DEG)
        eA = -band(obs['ball'], AERO_DEADBAND_G)
        yaw = obs['yawRate']
        self.slip, self.g = math.degrees(math.asin(vm[0] / h)) if h > 0.0 else 0.0, obs['g']
        self.bank = obs['bank']
        self.turn = math.degrees(A.E.GRAVITY * math.sin(math.radians(self.bank)) * math.cos(math.radians(obs['pitch'])) / max(math.hypot(h, vm[2]), 1.0))
        self.slowing += ((abs(self.yawWas) - abs(yaw)) / dt - self.slowing) * min(dt / 0.25, 1.0)
        self.yawWas = yaw
        if self.law == 'aero':
            pedal = self._aero(eA, yaw, dt, self.foot, False)
        elif self.law in ('switch', 'P'):
            if self.hdg:
                key = self._hover(yaw, obs['hdg'], vm[1], key, dt)
            if self.regime == 'ntt' and ft > AERO_IN[0] and gs > AERO_IN[1]:
                self.regime = 'aero'
                self.ntt.reset()
            if self.regime == 'aero' and (ft < AERO_OUT[0] or gs < AERO_OUT[1]):
                self.regime = 'ntt'
                self.aero.reset()
            self.let = self.keyOn and not key and self.regime == 'aero'
            if self.regime == 'hdg':
                pedal = self._heading(yaw, obs['hdg'], dt)
            else:
                pedal = self._aero(eA, yaw, dt, self.foot, False) if self.regime == 'aero' else self._ntt(eN, dt, self.foot, False)
            if self.hdg:
                if self.set and self.regime == 'hdg' and (key != 0.0) != self.keyOn:
                    #Taken or let go: where the foot is to go, and its pace there
                    if key:
                        self.over = self.balance(body, coll, key * self.rates[1]) - self.trim
                        self.catch = abs(self.over) / self.rates[1]
                    self.pace = abs(self.trim + (self.over if key else -self.catch * yaw) - self.foot) / SET_SECS[0 if key else 1]
                if key:
                    pedal = self._key(yaw, key, dt)
                self.keyOn = key != 0.0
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
        if self.set and self.regime == 'hdg' and (self.keyOn or not self.hdgSet):
            rate = max(self.pace, FOOT_RATE[1])
        self.foot += math.copysign(min(rate * dt, abs(toGo)), toGo)
        #Settled with no key, the foot is the trim
        self.settled = self.settled + dt if not key and not (self.set and self.down) and abs(yaw) < TRIM_SETTLED[0] else 0.0
        if self.settled > TRIM_SETTLED[1]:
            self.trim = self.foot
        return self.foot


def bench(af, b, gwt, rho, pa, secs, sched, cyc0, lat0, feet=None, settle=0.0, dt=0.025, every=0.5, ball0=None, stick=False, sas=True, keyed=None):
    """Flies settle + secs. sched(t) gives the hands' pitch and bank, the collective, the height (ft) and ground
    speed (kt) the laws schedule on, and the logged foot. feet None: that foot. stick: sched's own cyclic, cyc and
    cycLR, in place of the hands. Returns the observations from settle on, t counted from there, and the foot's
    fastest stroke over STROKE_SECS from settle on."""
    gain, auth = S.sas_rows() if sas else ((0.0,) * 3, (0.0,) * 3)
    st = dict(pInt=0.0, rInt=0.0, feet=[])
    lag = float(A._load('helisim_flightControls.hpp').get('MechanicalControls', {}).get('lagPedals', 0.0))
    if feet is not None:
        feet.side = T.torque_side(af)

        def balance(body, coll, rate):
            """The pedal whose yaw moment is zero turning at rate deg/s, + nose right, the SAS off."""
            left = lambda p: af.forces(body.vel_model(), cyc0, lat0, p, coll, rho, pa, gwt=gwt, angVel=[0.0, 0.0, math.radians(rate)], mixPedal=p)[1][2]
            lo, hi = -1.0, 1.0
            for _ in range(20):
                p = 0.5 * (lo + hi)
                lo, hi = (p, hi) if left(p) > 0.0 else (lo, p)
            return 0.5 * (lo + hi)
        feet.balance = balance

    def controls(t, obs, body):
        s = sched(t)
        if keyed is not None:
            cyc, lat = keyed.step(obs, s['cyclic'], dt)
            cyc += _clamp(gain[0] * math.degrees(body.rate[0]), -auth[0], auth[0])
            lat += _clamp(gain[1] * math.degrees(body.rate[1]), -auth[1], auth[1])
            obs['stick'] = (cyc, lat)
        elif stick:
            cyc = s['cyc'] + _clamp(gain[0] * math.degrees(body.rate[0]), -auth[0], auth[0])
            lat = s['cycLR'] + _clamp(gain[1] * math.degrees(body.rate[1]), -auth[1], auth[1])
        else:
            #The hands: the pitch and bank held on the cyclic - test equipment
            ep, er = obs['pitch'] - s['pitch'], obs['bank'] - s['bank']
            st['pInt'] += ep * dt
            st['rInt'] += er * dt
            cyc = cyc0 + 0.06 * ep + 0.06 * st['pInt'] + 0.012 * math.degrees(body.rate[0])
            lat = lat0 + 0.02 * er + 0.02 * st['rInt'] + 0.01 * math.degrees(body.rate[1])
        sas = _clamp(gain[2] * math.degrees(body.rate[2]), -auth[2], auth[2])
        if feet is not None:
            feet.sas = sas
        foot = s['foot'] if feet is None else feet.step(obs, body, s['ft'], s['gs'], dt, s.get('key', 0.0), s['coll'])
        st['feet'].append((t, foot))
        obs['foot'] = foot
        #The pack's MechanicalControls: the pedals at the tail rotor lag the foot, as fn_actuatorLag steps it
        pedal = foot + sas
        if lag > 0.0:
            was, out = st.get('lag', (pedal, pedal))
            st['lag'] = (pedal, (dt * (pedal + was) + (2.0 * lag - dt) * out) / (2.0 * lag + dt))
            pedal = st['lag'][1]
        return cyc, lat, pedal, s['coll'], foot
    out = S.fly(af, b, controls, gwt, rho, pa, settle + secs, dt=dt, every=every, ball0=ball0)
    out = [o for o in out if o['t'] >= settle - 1e-9]
    for o in out:
        o['t'] -= settle
    n, fs = max(1, round(STROKE_SECS / dt)), st['feet']
    stroke = max((abs(fs[i][1] - fs[i - n][1]) / (fs[i][0] - fs[i - n][0]) for i in range(n, len(fs)) if fs[i - n][0] >= settle - 1e-9), default=0.0)
    return out, stroke


def window(rows, t0, secs, feet=None, settle=0.0, dt=0.025, every=0.5, stick=False):
    """Flies t0..t0+secs from the logged state at t0 - settle. feet None: the logged foot. Otherwise
    feet(foot, ft, gs, regime, off) makes the Feet, from the row the rig starts on. stick: the logged cyclic, from the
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
    cyclic = lambda r: (A.input_cyclic(_f(r, 'cyc'), _f(r, 'ftPitch')) + _f(r, 'attP'), A.input_cyclic(_f(r, 'cycLR'), _f(r, 'ftRoll')) + _f(r, 'attR'))
    cyc0, lat0 = cyclic(r0)[0] + _f(r0, 'sasP'), cyclic(r0)[1] + _f(r0, 'sasR')

    def sched(t):
        r = at(start + t)
        cyc, lat = cyclic(r)
        return dict(pitch=_f(r, 'pitch'), bank=_f(r, 'bank'), cyc=cyc, cycLR=lat, coll=_f(r, 'coll'), ft=_f(r, 'radAltFt'), gs=_f(r, 'gsKts'), foot=foot_of(r), key=key_of(r))
    if feet is not None:
        ap = r0.get('apOn') == '1'
        feet = feet(foot_of(r0), _f(r0, 'radAltFt'), _f(r0, 'gsKts'), r0['apMode'] if ap else '', wrap(_f(r0, 'apHdg') - _f(r0, 'hdg')) if ap else 0.0)
    return bench(af, b, gwt, rho, 0.0, secs, sched, cyc0, lat0, feet, settle, dt, every, _f(r0, 'betaG'), stick)


def summary(run):
    out, stroke = run
    return (max(abs(o['yawRate']) for o in out), max(abs(o['beta']) for o in out), max(abs(o['ball']) for o in out),
            sum(1 for o in out if abs(o['ball']) > BALL_BAND) * (out[1]['t'] - out[0]['t']), min(o['foot'] for o in out), max(o['foot'] for o in out), stroke)


def presses(keyAt, secs, dt=0.025):
    """(side, start, end) of each key press in secs: keyAt(t) is the key, + right."""
    out, i = [], 0
    while i * dt <= secs:
        k = keyAt(i * dt)
        if k:
            j = i
            while j * dt <= secs and keyAt(j * dt) == k:
                j += 1
            out.append((math.copysign(1.0, k), i * dt, j * dt))
            i = j
        else:
            i += 1
    return out


def turn(track, side, on, off, end):
    """One press on a track of (t, yaw rate, heading): the most yaw rate its way up to a second after the release, then up
    to end, the next press, the seconds to stop in (None: not stopped), how far the nose then came back and went, and how
    far it was from the press's heading at end."""
    most = max((side * y for t, y, _ in track if on <= t <= min(off + 1.0, end)), default=0.0)
    whole = [h for t, _, h in track if t <= on + 1e-9][-1:] + [h for t, _, h in track if on < t <= end + 1e-9]
    net = side * wrap(whole[-1] - whole[0]) if whole else 0.0
    after = [(t, y, h) for t, y, h in track if off <= t <= end]
    stop = next((i for i, (_, y, _) in enumerate(after) if side * y < HDG_SETTLE_DPS), None)
    if stop is None or len(after) - stop < 2:
        return most, None, 0.0, 0.0, net
    moved = [side * wrap(h - after[stop][2]) for _, _, h in after[stop:]]
    return most, after[stop][0] - off, -min(moved), max(moved), net


def print_turns(keyAt, secs, rates, tracks):
    """Per press and track: what was asked against what was reached, and the nose after the release. tracks: (name, track)."""
    ps = presses(keyAt, secs)
    print('Each press: most yaw rate its way, deg/s; after the release, seconds to stop in, then deg the nose came back and went on; deg moved by the next press')
    print('  press             asks | ' + ' | '.join(n.ljust(32) for n, _ in tracks))
    for i, (side, on, off) in enumerate(ps):
        end = ps[i + 1][1] if i + 1 < len(ps) else secs
        cells = []
        for _, tr in tracks:
            most, stop, back, went, net = turn(tr, side, on, off, end)
            cells.append(('%5.1f ' % most + ('still turning' if stop is None else '%4.1f s %5.1f %5.1f' % (stop, back, went)).ljust(19) + '%+6.1f' % net).ljust(32))
        print('  %s %5.1f for %4.2f s %4.0f | ' % ('R' if side > 0 else 'L', on, off - on, rates[0 if off - on <= TAP_TIME + 1e-6 else 1]) + ' | '.join(cells))


def key_rates():
    """(tap, held) deg/s of the pedal key: the tail rotor's yawRate, as fn_rotorVariables has it."""
    held = [r['yawRate'] for r in A.E.CFG['Rotors'].values() if isinstance(r, dict) and r['type'].lower() == 'tail'][0]
    return held * TAP_SHARE, held


def makers(a):
    """(name, make(foot, ft, gs, regime, off)) for each --rows, --laws and --hover entry."""
    out = [('%g %g %g %g' % row, lambda foot, ft, gs, regime, off, row=row: Feet('aero', foot, row))
           for row in (tuple(float(v) for v in s.split(',')) for s in a.rows)]
    if a.laws or a.hover or a.ntt:
        fc = A._load('helisim_flightControls.hpp')
        if os.path.exists(os.path.join(os.environ['BMKHS_CONFIG'], 'helisim_wheels.hpp')) and A._load('helisim_wheels.hpp').get('Wheels'):
            fc.setdefault('autoPedalCollective', [0.0, 40.0])  # skids need the row; on wheels Core takes none as no feed
        need = ('pidAutoPedalNtt', 'pidAutoPedalAero') + (('pidAutoPedalHdg', 'pidRateCommandYaw', 'autoPedalCollective') if a.hover or a.ntt else ())
        missing = [k for k in need if k not in fc]
        if missing:
            raise SystemExit('The pack declares no ' + ' or '.join(k + '[]' for k in missing) + ' (helisim_flightControls.hpp)')
    for s in a.laws:
        law, _, floor = s.partition(':')
        if law not in ('switch', 'P', 'A', 'B') or (floor and law in ('switch', 'P')):
            raise SystemExit('--laws takes switch, P, A, B, A:T or B:T, not ' + s)
        out.append((s, lambda foot, ft, gs, regime, off, law=law, floor=float(floor or 0.0):
                    Feet(law, foot, fc['pidAutoPedalAero'], fc['pidAutoPedalNtt'], floor, ft, gs, regime)))
    for s in a.hover:
        yaw, _, hdg = s.partition('/')
        row = lambda v, k: fc[k] if v in ('', 'pack') or v.startswith('set') else [float(x) for x in v.split(',')]
        out.append((s, lambda foot, ft, gs, regime, off, yaw=row(yaw, 'pidRateCommandYaw'), hdg=row(hdg, 'pidAutoPedalHdg'):
                    Feet('P', foot, fc['pidAutoPedalAero'], fc['pidAutoPedalNtt'], 0.0, ft, gs, regime, hdg, yaw, key_rates(), off)))
    for s in a.ntt:
        out.append(('ntt ' + s, lambda foot, ft, gs, regime, off, ntt=[float(x) for x in s.split(',')]:
                    Feet('P', foot, fc['pidAutoPedalAero'], ntt, 0.0, ft, gs, regime, fc['pidAutoPedalHdg'], fc['pidRateCommandYaw'], key_rates(), off)))

    def fed(make, row, onSet):
        def made(*state):
            feet = make(*state)
            feet.feedRow, feet.set = row, onSet
            return feet
        return made
    whole = [(n, m) for n, m in out if n in a.hover or n.startswith('ntt ')]
    out = [(n, fed(m, fc['autoPedalCollective'], n.startswith('set')) if (n, m) in whole else m) for n, m in out]
    out += [('%s feed %s' % (n, s), fed(m, [float(x) for x in s.split(',')], n.startswith('set'))) for s in a.feed for n, m in whole]
    return out

def cyclic_keys(a, af, t, gwt, rho, pa):
    """--cyclic: the pitch or roll key flown from the trim, each row in turn: the rate, the bank or pitch, and the stick."""
    fc = A._load('helisim_flightControls.hpp')
    main = [r for r in A.E.CFG['Rotors'].values() if isinstance(r, dict) and r['type'].lower() == 'main'][0]
    lag = float(fc.get('MechanicalControls', {}).get('lagCyclic', 0.0))
    i = 0 if a.axis == 'pitch' else 1
    plan, at = [], 0.0
    for s in a.keys:
        k, _, secs = s.partition(':')
        share = {'F': 1.0, 'B': -1.0, 'L': 1.0, 'R': -1.0, '0': 0.0}.get(k[:1])
        if share is None or not secs or (k[:1] in 'FB' and i == 1) or (k[:1] in 'LR' and i == 0):
            raise SystemExit('--cyclic takes --keys F:S, B:S and 0:S in pitch, L:S, R:S and 0:S in roll, F0.3:S a share of the mouse, not ' + s)
        at += float(secs)
        plan.append((at, share * (float(k[1:]) if k[1:] else 1.0)))
    key = lambda s: next((k for end, k in plan if s < end - 1e-9), 0.0)
    rate, where, name = ('pitchRate', 'pitch', 'nose down') if i == 0 else ('rollRate', 'bank', 'left')
    full = main['pitchRate' if i == 0 else 'rollRate']
    print('%s keys from the %.0f kt trim, %g deg/s asked at full. Rates and angles + %s.' % (a.axis, a.trim, full, name))
    for row in a.cyclic:
        rows = [fc['pidRateCommandPitch'], fc['pidRateCommandRoll']]
        if row != 'pack':
            rows[i] = [float(x) for x in row.split(',')]
        keyed = Stick(t['cyc'], t['cycLR'], rows, (main['pitchRate'], main['rollRate']), lag, a.mouse)
        sched = lambda s: dict(pitch=t['pitch'], bank=t['bank'], coll=t['coll'], ft=a.hold_ft, gs=a.trim, foot=t['pedal'], key=0.0,
                               cyclic=(key(s), 0.0) if i == 0 else (0.0, key(s)))
        feet = Feet('P', t['pedal'], fc['pidAutoPedalAero'], fc['pidAutoPedalNtt'], 0.0, a.hold_ft, a.trim, '', fc['pidAutoPedalHdg'],
                    fc['pidRateCommandYaw'], key_rates(), 0.0)
        feet.feedRow, feet.set = fc.get('autoPedalCollective', [0.0, 40.0]), True
        out, _ = bench(af, S.from_trim(t, a.trim), gwt, rho, pa, a.secs, sched, t['cyc'], t['cycLR'], feet, every=0.05, ball0=t['ball'],
                       sas=not a.no_sas, keyed=keyed)
        q = [(o['t'], -o[rate], -(o[where] - t[where]), o['cyc' if i == 0 else 'cycLR']) for o in out]
        edges = [(plan[n - 1][0] if n else 0.0, end, k) for n, (end, k) in enumerate(plan) if k] or [(0.0, 0.0, 1.0)]
        for n, (on, off, k) in enumerate(edges):
            end = edges[n + 1][0] if n + 1 < len(edges) else a.secs
            side, want = math.copysign(1.0, k), abs(k) * full
            held = [side * r for s, r, _, _ in q if on <= s <= off]
            after = [(s, side * r, side * w) for s, r, w, _ in q if off <= s <= end]
            most = max(held + [r for _, r, _ in after])
            top = max(after, key=lambda o: o[1])[0] if after else off  # a tap's rate is still building as it is let go
            stop = next((s - off for s, r, _ in after if s >= top and r < 2.0), None)
            peak = max((w for _, _, w in after), default=0.0)
            back = peak - min((w for s, _, w in after if stop is not None and s >= off + stop), default=peak)
            late = [r for s, r, _ in after if s >= end - 1.5]
            stick = [p for s, _, _, p in q if on <= s <= end]
            print('  %-34s %s %4.2f s: %5.1f at release, %5.1f most for %3.0f | stops in %s | went %5.1f, came back %4.1f | last 1.5 s %4.1f | stick %+.2f to %+.2f' % (
                row if n == 0 else '', '+' if side > 0 else '-', off - on, held[-1] if held else 0.0, most, want, 'never ' if stop is None else '%4.2f s' % stop, peak, back,
                max(map(abs, late), default=0.0), min(stick), max(stick)))
        if a.step < a.secs:
            print('      ' + ' '.join('%.0f' % r for s, r, _, _ in q if abs(s / a.step - round(s / a.step)) < 1e-6))


def key_plan(items):
    """--keys as key(t), + right: L:S, R:S, 0:S one after the other."""
    plan, t = [], 0.0
    for s in items:
        k, _, secs = s.partition(':')
        if k not in ('L', 'R', '0') or not secs:
            raise SystemExit('--keys takes L:S, R:S or 0:S, not ' + s)
        t += float(secs)
        plan.append((t, {'L': -1.0, 'R': 1.0, '0': 0.0}[k]))
    return lambda at: next((k for end, k in plan if at < end - 1e-9), 0.0)


if __name__ == '__main__':
    ap = T.args(argparse.ArgumentParser(description=__doc__.split('\n')[0]))
    ap.add_argument('rpt', nargs='?')
    ap.add_argument('--t0', type=float, help='the log\'s t at the start of the window')
    ap.add_argument('--secs', type=float, default=16.0)
    ap.add_argument('--step', type=float, default=2.0, help='seconds between printed lines')
    ap.add_argument('--settle', type=float, default=0.0, help='seconds flown before --t0, not printed - to the half second')
    ap.add_argument('--rows', nargs='*', default=[], help='pidAutoPedalAero rows to fly: kp,ki,kd,limit')
    ap.add_argument('--laws', nargs='*', default=[], help='forward-flight laws on the pack\'s rows: switch, P, A, B, A:T, B:T')
    ap.add_argument('--hover', nargs='*', default=[], help='auto pedal whole, with the pedal key: pack, or YAW/HDG rows kp,ki,kd,limit, either of them pack')
    ap.add_argument('--ntt', nargs='*', default=[], help='auto pedal whole on the pack\'s rows but this pidAutoPedalNtt: kp,ki,kd,limit')
    ap.add_argument('--feed', nargs='*', default=[], help='with --hover or --ntt: each again with this autoPedalCollective: pedal per collective,kt')
    ap.add_argument('--keys', nargs='*', default=[], help='with --trim and --hover or --ntt: the pedal key, L:S, R:S or 0:S in turn')
    ap.add_argument('--cyclic', nargs='*', default=[], help='with --trim and --keys: the pitch or roll key, pack or a pidRateCommandPitch or Roll row kp,ki,kd,limit')
    ap.add_argument('--axis', choices=('pitch', 'roll'), default='roll', help='with --cyclic: which key')
    ap.add_argument('--mouse', action='store_true', help='with --cyclic: the mouse, its rate asked at once')
    ap.add_argument('--stick', action='store_true', help='with --t0: the pilot\'s logged cyclic in place of the hands, from the logged rates')
    ap.add_argument('--trim', type=float, default=None, help='kt: fly from the rig\'s level trim, not a log')
    ap.add_argument('--no-sas', action='store_true', help='with --trim: the SAS off, as the rates are read')
    ap.add_argument('--hold-ft', type=float, default=120.0, help='with --trim: the radar altitude held, ft')
    ap.add_argument('--ramp-ft', type=float, nargs=2, default=None, help='with --trim: the radar altitude run FROM TO, ft')
    ap.add_argument('--fpm', type=float, default=1000.0, help='with --ramp-ft: how fast, ft/min')
    a = ap.parse_args()
    made = makers(a)
    names = [n for n, _ in made]
    settle = round(a.settle / 0.5) * 0.5
    #A key's turn is read every 0.1 s
    fine = min(0.1, a.step) if a.hover or a.ntt else min(0.5, a.step)
    track = lambda run: [(o['t'], o['yawRate'], o['hdg']) for o in run[0]]
    if a.trim is None:
        if a.t0 is None:
            ap.error('give --t0, or --trim')
        rows = load(a.rpt or FL.newest_rpt())
        runs = [window(rows, a.t0, a.secs, m, settle, every=fine, stick=a.stick) for m in [None] + [m for _, m in made]]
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
        if a.hover or a.ntt:
            flight = [(_f(r, 't') - a.t0, _f(r, 'yRateDps'), _f(r, 'hdg')) for r in rows if a.t0 <= _f(r, 't') <= a.t0 + a.secs]
            print_turns(lambda t: key_of(at(a.t0 + t)), a.secs, key_rates(),
                        [('flight', flight)] + [(n, track(u)) for n, u in zip(names, runs)])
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
        if a.cyclic:
            cyclic_keys(a, af, t, gwt, rho, pa)
            raise SystemExit
        ft0, ft1 = a.ramp_ft or (a.hold_ft, a.hold_ft)
        height = lambda s: ft0 + math.copysign(min(max(s - settle, 0.0) * a.fpm / 60.0, abs(ft1 - ft0)), ft1 - ft0)
        key = key_plan(a.keys)
        sched = lambda s: dict(pitch=t['pitch'], bank=t['bank'], coll=t['coll'], ft=height(s), gs=a.trim, foot=t['pedal'], key=key(s - settle))
        runs = [bench(af, S.from_trim(t, a.trim), gwt, rho, pa, a.secs, sched, t['cyc'], t['cycLR'],
                      None if m is None else m(t['pedal'], ft0, a.trim, '', 0.0), settle, every=fine, ball0=t['ball'], sas=not a.no_sas) for m in [None] + [m for _, m in made]]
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
        if (a.hover or a.ntt) and a.keys:
            print_turns(key, a.secs, key_rates(), [(n, track(u)) for n, u in zip(names[1:], runs[1:])])
    print('largest yaw rate deg/s | largest sideslip deg | largest ball g | seconds the ball is outside %.3f | foot range | fastest stroke pedal/s' % BALL_BAND)
    for n, u in zip(names, runs):
        print('  %-25s %5.0f | %5.1f | %.3f | %5.1f | %+.2f .. %+.2f | %.2f' % ((n,) + summary(u)))
