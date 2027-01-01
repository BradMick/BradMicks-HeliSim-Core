"""The blade element rotor, outside Arma - a 1:1 port of Core's functions/rotor: fn_rotorControl, fn_rotorConeDynamics,
fn_rotorFlapDynamics, fn_rotorMomentumSolver, fn_rotorGroundEffectSolver, fn_rotorInducedFlowSolver, fn_rotorWakeSolver, fn_rotorBlade and fn_rotor, and of fn_airfoilCoefs.

Every tool flies it: airframe.py and engine.py call it.

A frame is step(): what Core does in one, the blades where the rotor's turning has them. A trim wants the rotor settled:
settled() finds the cone, the disc's tilt and each azimuth's induced velocity that no longer change, and gives the forces
averaged round the disc. It is where step() comes to rest, without the frames.

If this file and the SQF ever disagree, the SQF is right and this file is the bug.
"""
import math

GRAVITY = 9.806  # core.hpp
MAIN, TAIL = 0, 1
CCW, CW = 0, 1
KNOTS_TO_MPS = 0.51444
GND_EFF_HEIGHT_MIN = 0.6  # rotor.hpp - hub height over the radius the ground effect stops growing at
GND_EFF_FLOW_MIN = 0.3  # rotor.hpp - the least of the induced flow the ground leaves
AZIMUTHS = 12  # settled(): places round the disc
SOUND_SPEED = 340.3  # m/s, 15 C. Core takes it from the air's temperature

_dot = lambda a, b: a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def rodded(x, lo, hi):
    """A push rod's blade angle: a straight line over -1 to 1, held to its ends."""
    return lo + (hi - lo) * 0.5 * (max(-1.0, min(1.0, x)) + 1.0)


def _between(table, key, columns):
    """fn_mathLinearInterp - the columns asked for, how fast each changes with the key there, and the keys of the rows either side."""
    flat = [0.0] * len(columns)
    if table[0][0] > key:
        return [table[0][j] for j in columns], flat, (-math.inf, table[0][0])
    for i in range(1, len(table)):
        hi = table[i]
        if hi[0] > key:
            lo = table[i - 1]
            slopes = [(hi[j] - lo[j]) / (hi[0] - lo[0]) for j in columns]
            return [lo[j] + s * (key - lo[0]) for j, s in zip(columns, slopes)], slopes, (lo[0], hi[0])
    return [table[-1][j] for j in columns], flat, (table[-1][0], math.inf)


# fn_airfoilCoefs
def _coefs(table, machs, aoa, mach):
    """CL, CD, how fast each changes with the angle, a deg, and the two rows' angles it is between. machs is empty for a low speed section, {AoA, CL, CD}; else a row is
    {AoA, a CL for each, a CD for each}."""
    n = len(machs)
    if n < 2:
        (cl, cd), (clSlope, cdSlope), rows = _between(table, aoa, (1, 2))
        return cl, cd, clSlope, cdSlope, rows
    i = next((j for j in range(1, n - 1) if machs[j] > mach), n - 1)
    part = max(0.0, min(1.0, (mach - machs[i - 1]) / (machs[i] - machs[i - 1])))
    values, slopes, rows = _between(table, aoa, (i, i + 1, n + i, n + i + 1))
    at = lambda v, k: v[k] + (v[k + 1] - v[k]) * part
    return at(values, 0), at(values, 2), at(slopes, 0), at(slopes, 2), rows


def declared(cfg):
    """Whether the pack declares all the BET rotor needs (fn_rotorVariables)."""
    n = int(cfg.get('numRotors', 0))
    return n > 0 and all(k in cfg.get('Rotors', {}).get('Rotor%02d' % (i + 1), {}) for i in range(n)
                         for k in ('numBlades', 'bladeRootAngle', 'hingeOffsetRatio', 'droopAngle'))


class Rotor:
    """One rotor: its class in helisim_rotor.hpp's Rotors, and what it carries frame to frame."""

    def __init__(self, cfg, index, airfoils):
        r = cfg['Rotors']['Rotor%02d' % (index + 1)]
        num = lambda key: float(r.get(key, 0.0))
        self.index = index
        self.type, self.dir = TAIL if r['type'].lower() == 'tail' else MAIN, CW if r['direction'].lower() == 'cw' else CCW
        self.numBlades, self.gearRatio = int(num('numBlades')), num('gearRatio')
        self.delta3, self.table = num('delta3'), airfoils[r['airfoil']]
        self.machs = next((a['mach'] for a in cfg.get('Airfoils', {}).values() if a['name'] == r['airfoil'] and 'mach' in a), [])
        self.R, self.chord = num('bladeRadius'), num('bladeChord')
        self.rootAngle, self.twist, self.mass = num('bladeRootAngle'), num('bladeTwist'), num('bladeMass')
        self.hinge, self.droop = num('hingeOffsetRatio') * self.R, num('droopAngle')
        for axis in ('pitch', 'roll', 'coll'):
            setattr(self, axis, [num(axis + end) for end in ('Min', 'Max')])
        #The hub's axes in model space: right, forward, up
        import forces as FO
        turned = lambda v: FO.math_vector_rotate(v, *r['rotation'])
        self.axes = [turned([1.0, 0.0, 0.0]), turned([0.0, 1.0, 0.0]), turned([0.0, 0.0, 1.0])]
        self.pos = [p + u * num('mastLength') for p, u in zip(r['pivot'], self.axes[2])]
        #The main rotor's alone: its torque against the chart's by airspeed, m/s - kt in the pack - and how strong the ground is
        main = self.type == MAIN
        self.torqueCorrection = [[kt * KNOTS_TO_MPS, f] for kt, f in r.get('torqueCorrection', [])] if main else []
        #Its side force, a share of its torque over its radius by airspeed, m/s - kt in the pack
        self.sideForceCorrection = [[kt * KNOTS_TO_MPS, sf] for kt, sf in r.get('sideForceCorrection', [])] if main else []
        #Where that force acts, m up in model space. Without it the force does not roll the aircraft
        self.sideForceHeight = num('sideForceHeight') if main and 'sideForceHeight' in r else None
        self.groundEffect = num('groundEffect') if main else 0.0
        length = self.R - self.hinge
        self.massMoment, self.inertia = self.mass * length / 2.0, self.mass * length ** 2 / 3.0
        self.r75 = self.R * 0.75
        self.arm = self.r75 - self.hinge
        self.moi = (self.mass * self.R ** 2 / 3.0 + self.mass * self.chord ** 2 / 12.0) * self.numBlades
        self.reset()

    def reset(self):
        n = self.numBlades
        self.cone, self.coneRate, self.flap = -math.radians(self.droop), 0.0, [0.0] * 4
        self.vi, self.moments, self.psis, self.azimuth = [5.0] * n, [0.0] * n, [0.0] * n, 0.0
        self.thrust = 0.0  # N, last worked out: what a wake needs
        self.thrustPerDeg, self.wantSlope = 0.0, False  # N a degree of collective, worked out when wanted
        self.driven = False  # its torque last frame was the engines' to supply

    # fn_rotorGroundEffectSolver
    def ground(self, hubHeight, vFwd, vi):
        """The share of the induced flow the ground leaves, the hub hubHeight over it, m. None is out of ground effect."""
        if self.groundEffect <= 0.0 or hubHeight is None:
            return 1.0
        near = (self.R / (4.0 * max(hubHeight, GND_EFF_HEIGHT_MIN * self.R))) ** 2
        return max(1.0 - self.groundEffect * near / (1.0 + (vFwd / max(vi, 1.0)) ** 2), GND_EFF_FLOW_MIN)

    # fn_rotorWakeSolver
    def wake(self, vel):
        """(the induced flow of the rotor as a whole, m/s; the wake's skew and the disc's tilt aft, deg) as the rotor last was. No thrust, no wake."""
        if self.thrust <= 0.0:
            return 0.0, 0.0, 0.0
        v, vi = self._local(vel), sum(self.vi) / self.numBlades
        tilt = -math.degrees(self.flap[0])
        return vi, math.degrees(math.atan2(v[1], abs(v[2] + vi))) + tilt, tilt

    def _torque_scale(self, vFwd):
        return self._row(self.torqueCorrection, vFwd) if self.torqueCorrection and self.driven else 1.0

    def _side_force(self, vFwd, torque, com, F, M):
        """To the retreating side, in the hub's axes, added to F and M, N and Nm. It acts at sideForceHeight."""
        if not self.sideForceCorrection:
            return
        force = [self._row(self.sideForceCorrection, vFwd) * torque / self.R * (1.0 if self.dir == CW else -1.0), 0.0, 0.0]
        up = 0.0 if self.sideForceHeight is None else self.sideForceHeight - com[2]
        moment = _cross(self._local([0.0, 0.0, up]), force)
        for i in range(3):
            F[i] += force[i]
            M[i] += moment[i]

    @staticmethod
    def _row(rows, vFwd):
        if vFwd <= rows[0][0]:
            return rows[0][1]
        for lo, hi in zip(rows, rows[1:]):
            if hi[0] > vFwd:
                return lo[1] + (hi[1] - lo[1]) * (vFwd - lo[0]) / (hi[0] - lo[0])
        return rows[-1][1]

    # fn_rotorControl
    def feather(self, pitch, roll, yaw, coll):
        if self.type == TAIL:
            return 0.0, 0.0, rodded(-yaw, *self.coll)
        c = max(0.0, min(1.0, coll))
        return rodded(pitch, *self.pitch), -rodded(-roll, *self.roll), self.coll[0] + (self.coll[1] - self.coll[0]) * c

    def _local(self, v):
        return [_dot(v, a) for a in self.axes]

    def _model(self, v):
        return [sum(v[k] * self.axes[k][i] for k in range(3)) for i in range(3)]

    def _damping(self, rho, omega):
        """What a rising blade's lift loses, Nm per rad/s."""
        tip = omega * self.R
        return 0.5 * rho * (tip * tip / 3.0) * self.R * self.chord * 5.73 / max(tip * 0.75, 1.0) * self.arm ** 2

    # fn_rotorInducedFlowSolver and fn_rotorBlade, in the hub's axes about the hub
    def _blade(self, psi, vi, newtons, cone, coneRate, flap, pull, theta0, pitchF, rollF, v, w, hub, vFwd, rho, omega, coll, F, M,
               ground, scale, momentum=0.0):
        """One blade at psi, rad. Adds its force and moment (about the center of mass) to F and M, N and Nm.
        ground is the share of the induced
        flow the ground leaves, scale the torque correction, momentum what its own adds to its torque. Returns its thrust,
        torque, induced velocity and moment about its hinge."""
        s, c = math.sin(psi), math.cos(psi)
        side = -1.0 if self.dir == CW else 1.0
        a, b, ar, br = flap
        beta = cone + a * c + b * s
        sb, cb = math.sin(beta), math.cos(beta)
        d = (side * s, -c)                                #out along the blade, unflapped
        t = (side * c, s, 0.0)                            #the way it travels
        up = (-d[0] * sb, -d[1] * sb, cb)
        hinge = (d[0] * self.hinge, d[1] * self.hinge, 0.0)
        point = (hinge[0] + d[0] * cb * self.arm, hinge[1] + d[1] * cb * self.arm, sb * self.arm)
        flapRate = coneRate + ar * c + br * s + omega * (b * c - a * s)

        theta = theta0 - pitchF * s + rollF * c
        climb, u = v[2], v[0] * t[0] + v[1] * t[1]
        turn = _cross(w, [hub[i] + point[i] for i in range(3)])
        bladeVel = flapRate * self.arm + (_dot(v, up) - climb) - _dot(turn, up)
        tip = omega * self.R
        v75 = max(omega * self.r75 + u, 1.0)
        liftPerCl = 0.5 * rho * (tip * tip / 3.0 + tip * u + u * u) * self.R * self.chord
        k = liftPerCl / (2.0 * rho * math.pi * self.R ** 2 / self.numBlades)
        slope, mach = 5.73 / v75, v75 / SOUND_SPEED
        for _ in range(newtons):
            q = climb + ground * vi
            W = max(math.sqrt(vFwd * vFwd + q * q), 1.0)
            aoa = theta - math.degrees(math.atan2(q + bladeVel, v75))
            cl, cd, clSlope, cdSlope, rows = _coefs(self.table, self.machs, aoa, mach)
            vi -= (vi * W - k * (cl + slope * bladeVel)) / (W + vi * q * ground / W + k * slope * ground)
        flow = ground * vi

        full = math.atan2(climb + flow + bladeVel, v75)
        aoaNew = theta - math.degrees(full)
        if newtons and rows[0] <= aoaNew < rows[1]:
            cl, cd = cl + clSlope * (aoaNew - aoa), cd + cdSlope * (aoaNew - aoa)
        else:
            cl, cd, clSlope, cdSlope, _ = _coefs(self.table, self.machs, aoaNew, mach)
        phi = math.atan2(climb + flow, v75)
        lift, drag = liftPerCl * cl, liftPerCl * cd
        thrust = lift * math.cos(phi) - drag * math.sin(phi)
        torque = ((lift * math.sin(full) + drag * math.cos(full)) * self.r75 + momentum) * scale
        if self.wantSlope:
            #What a degree more collective adds to the thrust, the induced flow it draws settled
            dcl, dcd = clSlope, cdSlope
            through = climb + flow
            wake = max(math.sqrt(vFwd * vFwd + through * through), 1.0)
            airPer = math.degrees(v75 / (v75 * v75 + (through + bladeVel) ** 2))
            flowPer = ground * k * dcl / (wake + flow * through / wake + k * dcl * ground * airPer)
            self.thrustPerDeg += liftPerCl * ((dcl * math.cos(phi) - dcd * math.sin(phi)) * (1.0 - airPer * flowPer)
                                              - (cl * math.sin(phi) + cd * math.cos(phi)) * flowPer * v75 / (v75 * v75 + through * through))
        hingePull = thrust + pull[0] * c + pull[1] * s
        for force, at in (([up[i] * hingePull for i in range(3)], hinge), ([-t[i] * torque / self.r75 for i in range(3)], point)):
            m = _cross([hub[i] + at[i] for i in range(3)], force)
            for i in range(3):
                F[i] += force[i]
                M[i] += m[i]
        return thrust, torque, vi, thrust * self.arm

    def _turning(self, w, omega):
        """The spinning blades carried round by the aircraft's turning, 1/s2 (the rates are left-handed)."""
        return 2.0 * omega * w[1] * (1.0 if self.dir == CW else -1.0), 2.0 * omega * w[0]

    # fn_rotorMomentumSolver
    def _momentum(self, w, cone, coneRate, flap, omega):
        """What a blade's own momentum adds to its torque about the mast, Nm, the mean round the disc (the rates are left-handed)."""
        if self.type == TAIL:
            return 0.0
        a, b, ar, br = flap
        right, fwd = -w[0], w[1] * (1.0 if self.dir == CW else -1.0)
        return (self.inertia + self.hinge * self.massMoment) * (right * (omega * a - br) + fwd * (omega * b + ar)
                                                                - omega * (2.0 * cone * coneRate + a * ar + b * br))

    def _pull(self, turn, flap, omega):
        hingeMass = self.massMoment + self.hinge * self.mass
        return (hingeMass * turn[0] - self.massMoment * (2.0 * omega * flap[3] - omega ** 2 * flap[0]),
                hingeMass * turn[1] + self.massMoment * (2.0 * omega * flap[2] + omega ** 2 * flap[1]))

    def step(self, controls, vel, angVel, rho, xmsnRpm, com, coll, dt, hubHeight=None):
        """One frame of fn_rotor. controls (pitch, roll, yaw, the rotors' collective) as fn_inputWrite hands them over, coll the
        pilot's. Returns the force and moment about com, model space, N and Nm, the thrust and the torque at the rotor."""
        omega = xmsnRpm / self.gearRatio * 2.0 * math.pi / 60.0
        dtF = max(dt, 0.001)
        self.azimuth = (self.azimuth + omega * dt) % (2.0 * math.pi)
        n = self.numBlades
        pull, flap = (0.0, 0.0), [0.0] * 4
        w = self._local(angVel)
        if self.type != TAIL:
            damping = self._damping(rho, omega)
            stiff = (self.inertia + self.hinge * self.massMoment) * omega ** 2
            hold = damping / dtF + stiff
            lift = sum(self.moments) / n + damping * self.coneRate
            stop, was = -math.radians(self.droop), self.cone
            self.cone = max((damping / dtF * was + lift - self.massMoment * GRAVITY) / hold if hold > 1.0 else stop, stop)
            self.coneRate = (self.cone - was) / dtF
            if self.cone <= stop or omega < 1.0:
                self.flap = [0.0] * 4
            else:
                a, b, ar, br = self.flap
                turn, big = self._turning(w, omega), self.inertia + self.hinge * self.massMoment
                mc = 2.0 / n * sum(m * math.cos(p) for m, p in zip(self.moments, self.psis)) + damping * (ar + omega * b) + big * turn[0]
                ms = 2.0 / n * sum(m * math.sin(p) for m, p in zip(self.moments, self.psis)) + damping * (br - omega * a) + big * turn[1]
                soft = self.hinge * self.massMoment * omega ** 2
                A, B = damping + soft * dtF, 2.0 * self.inertia * omega + damping * omega * dtF
                rc, rs = mc - soft * a - damping * omega * b, ms - soft * b + damping * omega * a
                det = A * A + B * B
                ar, br = (A * rc - B * rs) / det, (A * rs + B * rc) / det
                self.flap = [a + ar * dtF, b + br * dtF, ar, br]
                pull = self._pull(turn, self.flap, omega)
            flap = self.flap
        cone, coneRate = (0.0, 0.0) if self.type == TAIL else (self.cone, self.coneRate)
        F, M, thrust, torque, self.thrustPerDeg = [0.0] * 3, [0.0] * 3, 0.0, 0.0, 0.0
        pitchF, rollF, collF = self.feather(*controls)
        theta0 = self.rootAngle + collF - math.degrees(cone) * self.delta3 + self.twist * 0.75
        rollF *= -1.0 if self.dir == CW else 1.0
        v = self._local(vel)
        hub = self._local([p - q for p, q in zip(self.pos, com)])
        vFwd = math.hypot(v[0], v[1])
        ground, scale = self.ground(hubHeight, vFwd, sum(self.vi) / n), self._torque_scale(vFwd)
        momentum = self._momentum(w, cone, coneRate, flap, omega)
        for i in range(n):
            psi = self.azimuth + 2.0 * math.pi * i / n
            self.psis[i] = psi
            if omega > 1.0:
                t, q, self.vi[i], self.moments[i] = self._blade(psi, self.vi[i], 1, cone, coneRate, flap, pull, theta0, pitchF, rollF, v, w, hub,
                                                                vFwd, rho, omega, coll, F, M, ground, scale, momentum)
                thrust, torque = thrust + t, torque + q
        self.driven, self.thrust = torque > 0.0, thrust
        self._side_force(vFwd, torque, com, F, M)
        return self._model(F), self._model(M), thrust, torque

    def settled(self, controls, vel, angVel, rho, xmsnRpm, com, coll, hubHeight=None):
        """The rotor come to rest at these controls: step()'s answer without the frames. Leaves the rotor there."""
        omega = xmsnRpm / self.gearRatio * 2.0 * math.pi / 60.0
        if omega <= 1.0:
            self.reset()
            return [0.0] * 3, [0.0] * 3, 0.0, 0.0
        w, v = self._local(angVel), self._local(vel)
        hub = self._local([p - q for p, q in zip(self.pos, com)])
        vFwd = math.hypot(v[0], v[1])
        pitchF, rollF, collF = self.feather(*controls)
        rollF *= -1.0 if self.dir == CW else 1.0
        damping, turn = self._damping(rho, omega), self._turning(w, omega)
        big = self.inertia + self.hinge * self.massMoment
        soft, spin = self.hinge * self.massMoment * omega ** 2, damping * omega
        psis = [2.0 * math.pi * i / AZIMUTHS for i in range(AZIMUTHS)]
        vis, cone, a, b = [8.0] * AZIMUTHS, 0.0, 0.0, 0.0
        stop = -math.radians(self.droop)
        for n in range(60):
            F, M, thrust, torque, moments, self.thrustPerDeg = [0.0] * 3, [0.0] * 3, 0.0, 0.0, [], 0.0
            flap = [a, b, 0.0, 0.0]
            pull = (0.0, 0.0) if self.type == TAIL or cone <= stop else self._pull(turn, flap, omega)
            theta0 = self.rootAngle + collF - math.degrees(cone) * self.delta3 + self.twist * 0.75
            moved = 0.0
            ground, scale = self.ground(hubHeight, vFwd, sum(vis) / AZIMUTHS), self._torque_scale(vFwd)
            momentum = self._momentum(w, cone, 0.0, flap, omega)
            for i, psi in enumerate(psis):
                t, q, vi, m = self._blade(psi, vis[i], 3 if n == 0 else 1, cone, 0.0, flap, pull, theta0, pitchF, rollF, v, w, hub, vFwd, rho,
                                          omega, coll, F, M, ground, scale, momentum)
                moved = max(moved, abs(vi - vis[i]))
                vis[i] = vi
                moments.append(m)
                thrust, torque = thrust + t, torque + q
            if self.driven != (torque > 0.0):
                self.driven, moved = torque > 0.0, 1.0
            if self.type != TAIL:
                was = (cone, a, b)
                cone = max((sum(moments) / AZIMUTHS - self.massMoment * GRAVITY) / (big * omega ** 2), stop)
                if cone <= stop:
                    a = b = 0.0
                else:
                    mc = 2.0 / AZIMUTHS * sum(m * math.cos(p) for m, p in zip(moments, psis)) + spin * b + big * turn[0]
                    ms = 2.0 / AZIMUTHS * sum(m * math.sin(p) for m, p in zip(moments, psis)) - spin * a + big * turn[1]
                    det = soft * soft + spin * spin
                    a, b = (soft * mc - spin * ms) / det, (soft * ms + spin * mc) / det
                moved = max(moved, *(100.0 * abs(x - y) for x, y in zip((cone, a, b), was)))
            if moved < 1e-9:
                break
        k = self.numBlades / AZIMUTHS
        self.thrustPerDeg *= k
        self.thrust = thrust * k
        self.cone, self.coneRate, self.flap = cone, 0.0, [a, b, 0.0, 0.0]
        for i in range(self.numBlades):
            at = ((self.azimuth + 2.0 * math.pi * i / self.numBlades) % (2.0 * math.pi)) / (2.0 * math.pi) * AZIMUTHS
            j, part = int(at) % AZIMUTHS, at - int(at)
            self.psis[i] = self.azimuth + 2.0 * math.pi * i / self.numBlades
            self.vi[i] = vis[j] + (vis[(j + 1) % AZIMUTHS] - vis[j]) * part
            self.moments[i] = moments[j] + (moments[(j + 1) % AZIMUTHS] - moments[j]) * part
        self._side_force(vFwd, torque, com, F, M)
        return self._model([f * k for f in F]), self._model([m * k for m in M]), thrust * k, torque * k
