"""Core's rigid body, outside Arma - the aircraft flown on the rig.

A 1:1 port of fn_rigidBodyUpdate: the forces over the mass, plus gravity, change the velocity; the
moments through the whole inertia tensor, with the gyroscopic coupling, change the body rates; the
rates turn the attitude. The limits are Core's (core.hpp RIGID_BODY_RATE_MAX_*, RIGID_BODY_SPEED_MAX).
The forces come from airframe.py, each part meeting the air at its own point as the aircraft turns.

It answers what a trim cannot: what the aircraft DOES when it is disturbed. A trim only says the
forces balance; whether the aircraft comes back to that balance or leaves it is found by flying it.

Run it:  set BMKHS_CONFIG=<pack>\\config\\bmkhs_config
         python python/dev/sixdof.py --targets python/dev/fits/<pack>_targets.txt --kt 90 --kick pitch=1
         python python/dev/sixdof.py --targets <file> --kt 120 --kick sideslip=5 --secs 20 --no-sas

Starts from the six-axis trim at --kt (trim6.py), disturbs it, and flies it with the controls held
where the trim had them. The SAS damps the rates as the pack's FMC rows have it (proportional, inside
its authority), unless --no-sas. Prints how far pitch, bank and sideslip are from trim each second.

    --kick pitch=1      a pitch rate of 1 deg/s (also roll=, yaw=)
    --kick sideslip=5   started 5 deg of sideslip off trim

Other tools fly it through fly(): stability.py with the controls fixed, loopbench.py with a control
law or a logged pilot in the loop.

The inertia tensor is the pack's inertia[] / inertiaProducts[] (helisim_mass.hpp), so the aircraft
must declare them, as useCoreRigidBody needs. Out of ground effect, in the air only: no wheels, no
ground. If this file and the SQF ever disagree, the SQF is right.
"""
import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
import engine as E  # noqa: E402 - reads BMKHS_CONFIG at import
import airframe as A  # noqa: E402
import trim6 as T  # noqa: E402

RATE_MAX = (240.0, 240.0, 240.0)  # core.hpp RIGID_BODY_RATE_MAX_PITCH / _ROLL / _YAW, deg/s
SPEED_MAX = 128.6  # core.hpp RIGID_BODY_SPEED_MAX, m/s
BETA_G_TAU = 0.60  # core.hpp - the trim ball's low-pass, s
SAS_AUTHORITY = (0.2, 0.1, 0.1)  # fmc.hpp FMC_SAS_AUTHORITY {pitch, roll, yaw}, unless the pack's Sas names its own

_add = lambda a, b: [a[i] + b[i] for i in range(3)]
_sub = lambda a, b: [a[i] - b[i] for i in range(3)]
_mul = lambda a, s: [v * s for v in a]
_dot = lambda a, b: sum(a[i] * b[i] for i in range(3))
_cross = lambda a, b: [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
_norm = lambda a: _mul(a, 1.0 / math.sqrt(_dot(a, a)))
_clamp = lambda v, lim: max(-lim, min(lim, v))


def inertia():
    """(tensor, inverse) about the center of mass, model space, from the pack's helisim_mass.hpp."""
    m = A._load('helisim_mass.hpp')
    if 'inertia' not in m:
        raise SystemExit('The pack declares no inertia[] (helisim_mass.hpp): the rigid body needs the tensor')
    xx, yy, zz = m['inertia']
    xy, xz, yz = m.get('inertiaProducts', [0.0, 0.0, 0.0])
    J = [[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]]
    det = xx * (yy * zz - yz * yz) - xy * (xy * zz - yz * xz) + xz * (xy * yz - yy * xz)
    Ji = [[v / det for v in r] for r in [[(yy * zz - yz * yz), (xz * yz - xy * zz), (xy * yz - xz * yy)],
                                         [(xz * yz - xy * zz), (xx * zz - xz * xz), (xy * xz - xx * yz)],
                                         [(xy * yz - xz * yy), (xy * xz - xx * yz), (xx * yy - xy * xy)]]]
    return J, Ji


def sas_rows():
    """(gain per deg/s, authority) for pitch, roll, yaw from the pack's FMC Sas rows - its proportional term.
    No Sas class: no SAS, no gain and no authority (fn_fmcVariables)."""
    fmc = A._load('helisim_flightControls.hpp').get('FMC', {})
    if 'Sas' not in fmc:
        return (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
    s = fmc['Sas']
    gain = tuple(s[k][0] if k in s else 0.0 for k in ('pitch', 'roll', 'yaw'))
    return gain, tuple(s.get('authority', SAS_AUTHORITY))


class Body:
    """The rigid body's state: world velocity, the nose and up directions, and the body rates
    (model space, right-handed, rad/s - + pitch up, + roll right, + yaw left)."""

    def __init__(self, vel, dirv, up, rate=(0.0, 0.0, 0.0)):
        self.vel, self.dirv, self.up, self.rate = list(vel), list(dirv), list(up), list(rate)

    @property
    def right(self):
        return _cross(self.dirv, self.up)

    def vel_model(self):
        return [_dot(self.vel, self.right), _dot(self.vel, self.dirv), _dot(self.vel, self.up)]

    def observe(self):
        vm = self.vel_model()
        spd = math.sqrt(_dot(vm, vm))
        return dict(pitch=math.degrees(math.asin(_clamp(self.dirv[2], 1.0))),
                    bank=math.degrees(math.asin(_clamp(-self.right[2], 1.0))),
                    hdg=math.degrees(math.atan2(self.dirv[0], self.dirv[1])),
                    beta=math.degrees(math.asin(_clamp(vm[0] / max(spd, 1e-6), 1.0))),
                    kts=spd * A.MPS_TO_KNOTS, fpm=self.vel[2] * 196.85,
                    #rates as the flight log has them: + nose up, + roll right, + nose right
                    pitchRate=math.degrees(self.rate[0]), rollRate=math.degrees(self.rate[1]), yawRate=-math.degrees(self.rate[2]))


def from_trim(t, kt, sideslipOff=0.0, climbFpm=0.0):
    """A Body in level flight at a six-axis trim (trim6), heading north, optionally off in sideslip."""
    th, ph = math.radians(t['pitch']), math.radians(t['bank'])
    dirv = [0.0, math.cos(th), math.sin(th)]
    up0 = _cross([1.0, 0.0, 0.0], dirv)
    #banked right, the up axis leans right
    up = _norm(_add(_mul(up0, math.cos(ph)), _mul(_cross(dirv, up0), math.sin(ph))))
    be, V = math.radians(t['beta'] + sideslipOff), kt * A.KNOTS_TO_MPS
    vs = climbFpm / 196.85
    Vh = math.sqrt(max(V * V - vs * vs, 0.0))
    return Body([Vh * math.sin(be), Vh * math.cos(be), vs], dirv, up)


def step(b, F, M, mass, J, Ji, dt):
    """One frame of fn_rigidBodyUpdate: model-space force and moment (N, Nm) over dt."""
    right = b.right
    #Force equations, earth axes, and the speed limit
    Fw = _add(_add(_mul(right, F[0]), _mul(b.dirv, F[1])), _mul(b.up, F[2]))
    b.vel = _add(_add(b.vel, _mul(Fw, dt / mass)), [0.0, 0.0, -E.GRAVITY * dt])
    spd = math.sqrt(_dot(b.vel, b.vel))
    if spd > SPEED_MAX:
        b.vel = _mul(b.vel, SPEED_MAX / spd)
    #Moment equations: tensor x rate change = moment - rate x (tensor x rate); then the rate limits
    H = [_dot(r, b.rate) for r in J]
    turning = _sub(_mul(M, dt), _mul(_cross(b.rate, H), dt))
    b.rate = _add(b.rate, [_dot(r, turning) for r in Ji])
    b.rate = [_clamp(b.rate[i], math.radians(RATE_MAX[i])) for i in range(3)]
    #Attitude: turned by the rates over the frame
    rw = _add(_add(_mul(right, b.rate[0]), _mul(b.dirv, b.rate[1])), _mul(b.up, b.rate[2]))
    turn = _mul(rw, dt)
    b.dirv = _norm(_add(b.dirv, _cross(turn, b.dirv)))
    up = _add(b.up, _cross(turn, b.up))
    b.up = _norm(_sub(up, _mul(b.dirv, _dot(up, b.dirv))))


def fly(af, b, controls, gwt, rho, pa, secs, dt=0.025, every=1.0, ball0=None):
    """Flies the body for secs. controls(t, obs, b) returns (cyc, cycLR, pedal, coll, pilot's pedal) each
    frame - the pedal with the SAS in it, and the pilot's alone, which the aircraft's mixing reads; obs is
    b.observe() plus the filtered trim ball and the load factor, g. Returns the observations every `every` seconds, each with the
    controls and the gauge torque of that frame."""
    J, Ji = inertia()
    out, t, nxt, ball, g = [], 0.0, 0.0, ball0, 1.0
    while t <= secs + 1e-9:
        obs = b.observe()
        obs.update(t=t, ball=0.0 if ball is None else ball, g=g)
        cyc, cycLR, pedal, coll, pilotPedal = controls(t, obs, b)
        #Arma's rates are left-handed: the rig's parts take them that way. The main rotor's disc starts settled, then moves a frame at a time
        F, M, tq = af.forces(b.vel_model(), cyc, cycLR, pedal, coll, rho, pa, gwt=gwt, angVel=_mul(b.rate, -1.0), mixPedal=pilotPedal,
                             dt=dt if out else None)
        raw, g = F[0] / (gwt * E.GRAVITY), F[2] / (gwt * E.GRAVITY)
        ball = raw if ball is None else ball + (raw - ball) * (1.0 - math.exp(-dt / BETA_G_TAU))
        if t >= nxt - 1e-9:
            obs.update(ball=ball, cyc=cyc, cycLR=cycLR, pedal=pedal, coll=coll, tq=tq)
            out.append(obs)
            nxt += every
        step(b, F, M, gwt, J, Ji, dt)
        t += dt
    return out


def held(t, sas=True):
    """controls() holding a trim's controls, with the SAS damping the rates inside its authority."""
    gain, auth = sas_rows()

    def controls(_t, obs, b):
        d = [_clamp(gain[i] * math.degrees(b.rate[i]), auth[i]) if sas else 0.0 for i in range(3)]
        return t['cyc'] + d[0], t['cycLR'] + d[1], t['pedal'] + d[2], t['coll'], t['pedal']
    return controls


if __name__ == '__main__':
    ap = T.args(argparse.ArgumentParser(description=__doc__.split('\n')[0]))
    ap.add_argument('--kt', type=float, required=True)
    ap.add_argument('--kick', default='pitch=1', help='pitch= / roll= / yaw= deg/s, or sideslip= deg')
    ap.add_argument('--secs', type=float, default=20.0)
    ap.add_argument('--no-sas', action='store_true')
    a = ap.parse_args()
    af, targets, gwt, pa, rho = T.setup(a)
    t = T.sweep(af, [a.kt], gwt, rho, pa, a.wings_level_from)[a.kt]
    if not t['ok']:
        raise SystemExit('%.0f kt does not trim: %s' % (a.kt, t['why']))
    k, v = a.kick.split('=')
    b = from_trim(t, a.kt, sideslipOff=float(v) if k == 'sideslip' else 0.0)
    if k in ('pitch', 'roll', 'yaw'):
        b.rate[('pitch', 'roll', 'yaw').index(k)] = math.radians(float(v)) * (-1.0 if k == 'yaw' else 1.0)
    print('%.0f kt trim: pitch %+.2f bank %+.2f sideslip %+.2f pedal %+.3f. Disturbed: %s. Controls held%s.' % (
        a.kt, t['pitch'], t['bank'], t['beta'], t['pedal'], a.kick, '' if a.no_sas else ', SAS damping'))
    print('     t | pitch off  bank off  sideslip off | pitch rate  roll rate  yaw rate |  kt')
    for o in fly(af, b, held(t, not a.no_sas), gwt, rho, pa, a.secs):
        print('  %4.0f |  %+7.2f  %+7.2f   %+7.2f     |  %+6.1f    %+6.1f    %+6.1f   | %5.1f' % (
            o['t'], o['pitch'] - t['pitch'], o['bank'] - t['bank'], o['beta'] - t['beta'], o['pitchRate'], o['rollRate'], o['yawRate'], o['kts']))
