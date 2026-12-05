"""A stretch of a logged flight re-flown on the rig with a control law in the pilot's place.

Tuning a loop by flying it is slow and tells you little: every flight is different. Tuning it on
paper misses what the aircraft does. This takes a window out of a real flight - the collective the
pilot moved, the attitude they held - starts the rig's rigid body from the logged state, and flies
it twice: with the pilot's own logged pedal, and with the auto pedal's forward-flight law at the
rows you give it. The first run is the check that the bench is honest; the others are the tuning.

Run it:  set BMKHS_CONFIG=<pack>\\config\\bmkhs_config
         python python/dev/loopbench.py [Arma3.rpt] --t0 131.5 --secs 16 --rows 2.4,8,0.03,0.5 2.4,4,0.03,0.5
         python python/dev/loopbench.py --t0 125.5 --secs 14 --step 0.5 --rows 2.4,8,0.03,0.5

The RPT must hold a flight log (CBA setting Enable Flight Log) flown on Core's rigid body; with
none given, the newest in %LOCALAPPDATA%\\Arma 3 is read. --t0 is the log's own time (its `t`
column - read it with flightlog.py), at a moment the aircraft is steady.

What is replayed from the log: the collective, and the pitch and bank the pilot held (a plain hold
on the cyclic stands in for the hands - it is test equipment, not a Core loop). The weight, center
of mass, bounding center and air come from the log too. What is flown fresh: the pedal.

    logged foot   the pedal as the log has it - the pilot's own feet, or auto pedal's foot if it
                  was on. If the rig's ball and sideslip follow the flight's, the bench is good
                  for that window. If they do not, do not tune on it: find out why first.
    each --rows   pidAutoPedalAero[] {kp, ki, kd, limit}: the forward-flight law as
                  fn_inputAutoPedal runs it on the rigid body - the ball through its deadband,
                  the take-over from the foot, kd on the yaw rate, and the foot's stroke.

The SAS's yaw row damps throughout, inside its authority, as in the aircraft.

Printed: the flight, the logged foot on the rig and each row side by side through the window
(foot / ball / sideslip / yaw rate), then per row the largest yaw rate and sideslip, the time the
ball spent outside 0.006 g, and how far the foot went.

Pick windows that cover what the loop has to do, and judge a row on ALL of them at once: a steady
collective change at speed (how quickly the ball comes back - compare with a pilot's own flight),
an upset (collective dumped and pulled back - does it stay calm), a full-power climb-out (does the
foot run to its limit), a turn. A row that wins one window and loses another is not the answer.

In the air only, out of ground effect. If this file and the SQF ever disagree, the SQF is right.
"""
import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
import airframe as A  # noqa: E402
import flightlog as FL  # noqa: E402
import sixdof as S  # noqa: E402

AERO_DEADBAND_G = 0.004  # core.hpp AUTOPEDAL_AERO_DEADBAND_G
FOOT_RATE = (8.0, 0.2, 1.0)  # core.hpp AUTOPEDAL_FOOT_RATE_PER / _MIN / _MAX
D_COEF = 0.3  # fn_pidRun's derivative low-pass
BALL_BAND = 0.006  # g - the ball counted as out past this

_f = lambda r, k: float(r[k])
_vec = lambda s: [float(v) for v in s.split('|')]
_clamp = lambda v, lo, hi: max(lo, min(hi, v))


def interp(inp, trim):
    """fn_inputGetInterp: an input stretched over the travel left on its side of the trim."""
    return trim + inp * ((1.0 - trim) if inp > 0.0 else (1.0 + trim))


def foot_of(r):
    """The pedal the log row had going out, before the SAS: auto pedal's foot, or the pilot's over the trim
    with the heading hold's command."""
    if r.get('apOn') == '1':
        return _f(r, 'apPos')
    return interp(_f(r, 'pedal'), _f(r, 'ftYaw')) + _f(r, 'hdgY')


def load(path):
    """The longest flight-log table of an RPT, rows as dicts."""
    tabs = [rs for _, rs in FL.tables(path)]
    if not tabs:
        raise SystemExit('No flight log in ' + path)
    return max(tabs, key=len)


def window(rows, t0, secs, law=None, dt=0.025, every=0.5):
    """Flies t0..t0+secs from the logged state. law None: the logged foot. Otherwise {kp, ki, kd, limit}."""
    at = lambda t: max((r for r in rows if _f(r, 't') <= t), key=lambda r: _f(r, 't'))
    r0 = min(rows, key=lambda r: abs(_f(r, 't') - t0))
    gwt, rho = _f(r0, 'massKg'), _f(r0, 'rho')
    af = A.Airframe(_vec(r0['bc']), _vec(r0['com']))
    trim = dict(pitch=_f(r0, 'pitch'), bank=_f(r0, 'bank'), beta=_f(r0, 'betaDeg'))
    b = S.from_trim(trim, _f(r0, 'kts'), climbFpm=_f(r0, 'vsFpm'))
    cyc0 = _f(r0, 'cyc') + _f(r0, 'ftPitch') + _f(r0, 'sasP') + _f(r0, 'attP')
    lat0 = _f(r0, 'cycLR') + _f(r0, 'ftRoll') + _f(r0, 'sasR') + _f(r0, 'attR')
    gain, auth = S.sas_rows()
    st = dict(foot=foot_of(r0), pInt=0.0, rInt=0.0, pid=None)

    def controls(t, obs, body):
        r = at(t0 + t)
        #The hands: the logged pitch and bank held on the cyclic - test equipment
        ep, er = obs['pitch'] - _f(r, 'pitch'), obs['bank'] - _f(r, 'bank')
        st['pInt'] += ep * dt
        st['rInt'] += er * dt
        cyc = cyc0 + 0.06 * ep + 0.06 * st['pInt'] + 0.012 * math.degrees(body.rate[0])
        lat = lat0 + 0.02 * er + 0.02 * st['rInt'] + 0.01 * math.degrees(body.rate[1])
        if law is None:
            st['foot'] = foot_of(r)
        else:
            kp, ki, kd, lim = law
            e = obs['ball']  # fn_inputAutoPedal's _aeroError on the rigid body, before the deadband
            e = 0.0 if abs(e) <= AERO_DEADBAND_G else e - math.copysign(AERO_DEADBAND_G, e)
            err = 0.0 - e
            clamp = lim / ki if ki else 0.0
            if st['pid'] is None:  # _takeOver: the loop starts from the foot
                st['pid'] = _clamp((st['foot'] - kp * err) / ki if ki else 0.0, -clamp, clamp)
            st['pid'] = _clamp(st['pid'] + err * dt, -clamp, clamp)
            target = _clamp(kp * err + ki * st['pid'] - kd * obs['yawRate'], -1.0, 1.0)
            toGo = target - st['foot']
            rate = _clamp(FOOT_RATE[0] * abs(toGo), FOOT_RATE[1], FOOT_RATE[2])
            st['foot'] += math.copysign(min(rate * dt, abs(toGo)), toGo)
        sas = _clamp(gain[2] * math.degrees(body.rate[2]), -auth[2], auth[2])
        obs['foot'] = st['foot']
        return cyc, lat, st['foot'] + sas, _f(r, 'coll')
    return S.fly(af, b, controls, gwt, rho, 0.0, secs, dt=dt, every=every, ball0=_f(r0, 'betaG'))


def summary(out):
    return (max(abs(o['yawRate']) for o in out), max(abs(o['beta']) for o in out), max(abs(o['ball']) for o in out),
            sum(1 for o in out if abs(o['ball']) > BALL_BAND) * (out[1]['t'] - out[0]['t']), min(o['foot'] for o in out), max(o['foot'] for o in out))


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('rpt', nargs='?')
    ap.add_argument('--t0', type=float, required=True, help='the log\'s t at the start of the window')
    ap.add_argument('--secs', type=float, default=16.0)
    ap.add_argument('--step', type=float, default=2.0, help='seconds between printed lines')
    ap.add_argument('--rows', nargs='*', default=[], help='pidAutoPedalAero rows to fly: kp,ki,kd,limit')
    a = ap.parse_args()
    rows = load(a.rpt or FL.newest_rpt())
    laws = [tuple(float(v) for v in s.split(',')) for s in a.rows]
    runs = [window(rows, a.t0, a.secs)] + [window(rows, a.t0, a.secs, law) for law in laws]
    at = lambda t: max((r for r in rows if _f(r, 't') <= t), key=lambda r: _f(r, 't'))
    r0 = at(a.t0)
    print('From t %.1f: %.0f kt, %.0f kg, torque %.0f%%. foot / ball / sideslip / yaw rate (deg/s, + nose right)' % (
        a.t0, _f(r0, 'kts'), _f(r0, 'massKg'), _f(r0, 'tq1') * 100))
    names = ['logged foot on rig'] + ['%g %g %g %g' % law for law in laws]
    print('      t  coll torque | flight                    | ' + ' | '.join(n.ljust(25) for n in names))
    for i, o in enumerate(runs[0]):
        if abs(o['t'] / a.step - round(o['t'] / a.step)) > 1e-6:
            continue
        r = at(a.t0 + o['t'])
        print('  %6.1f %.2f %4.0f%%  | %+.2f %+.4f %+5.1f %+5.1f | ' % (a.t0 + o['t'], _f(r, 'coll'), _f(r, 'tq1') * 100, foot_of(r), _f(r, 'betaG'), _f(r, 'betaDeg'), _f(r, 'yRateDps'))
              + ' | '.join('%+.2f %+.4f %+5.1f %+5.1f' % (u[i]['foot'], u[i]['ball'], u[i]['beta'], u[i]['yawRate']) for u in runs))
    print('largest yaw rate deg/s | largest sideslip deg | largest ball g | seconds the ball is outside %.3f | foot range' % BALL_BAND)
    for n, u in zip(names, runs):
        print('  %-25s %5.0f | %5.1f | %.3f | %5.1f | %+.2f .. %+.2f' % ((n,) + summary(u)))
