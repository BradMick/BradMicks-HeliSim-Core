"""The blade element rotor, outside Arma - a 1:1 port of Core's functions/rotor: fn_rotorControl, fn_rotorConeDynamics,
fn_rotorFlapDynamics, fn_rotorMomentumSolver, fn_rotorGroundEffectSolver, fn_rotorInducedFlowSolver, fn_rotorWakeSolver, fn_rotorBlade,
fn_rotorBladeElementGroup, fn_rotorBladeElement, fn_rotorDynamicStallSolver, fn_rotorYawedFlowSolver, fn_rotorInducedLossSolver, fn_rotorFinBlockageSolver, fn_rotorBladeAddForce and fn_rotor, and of fn_airfoilCoefs.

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
STALL_DELAY, STALL_DELAY_MACH, STALL_DELAY_FALL, STALL_DELAY_FALLING, STALL_DELAY_FADE, STALL_DELAY_GONE = 1.94, 0.3, 1.94, 0.5, 40.0, 60.0  # rotor.hpp - dynamic stall
INDUCED_LOSS = 0.21  # rotor.hpp - what the blade elements do not have of the induced loss, in the hover
YAWED_STALL, YAWED_EDGE_MAX, YAWED_COS_MIN = 15.0, 120.0, 0.4  # rotor.hpp - yawed flow
FIN_BLOCKAGE, FIN_BLOCKAGE_GONE = 0.75, 30.0  # rotor.hpp - a fin in a tail rotor's air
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


# fn_rotorDynamicStallSolver
def dynamic_stall(aoa, rate, chord, v, mach):
    """How far a section's stall lags its angle, deg: aoa from no lift, deg, changing at rate, rad/s."""
    size = abs(aoa)
    if size >= STALL_DELAY_GONE:
        return 0.0
    byMach = max(0.0, min(1.0, 1.0 - (mach - STALL_DELAY_MACH) * STALL_DELAY_FALL))
    fade = min((STALL_DELAY_GONE - size) / (STALL_DELAY_GONE - STALL_DELAY_FADE), 1.0)
    lag = math.degrees(math.sqrt(abs(rate) * chord / (2.0 * max(v, 1.0)))) * STALL_DELAY * byMach * fade * (1.0 if rate * aoa >= 0.0 else STALL_DELAY_FALLING)
    return math.copysign(min(lag, size * 0.5), rate)


# fn_rotorYawedFlowSolver
def _yawed_angle(angle, share):
    """The angle from no lift a section is read at, deg, how fast it goes with its own, and the angles that holds between."""
    edge = min(YAWED_STALL / share, YAWED_EDGE_MAX)
    if abs(angle) <= edge:
        return angle * share, share, -edge, edge
    slope = (180.0 - edge * share) / (180.0 - edge)
    read = edge * share + slope * (abs(angle) - edge)
    return (read, slope, edge, 360.0) if angle > 0.0 else (-read, slope, -360.0, -edge)


def yawed_flow(table, machs, zero, aoa, lag, mach, cosYaw):
    """CL and CD on the air across the blade, their slopes, a deg, the two angles they hold between, and the angle from no lift the lift is
    read for, deg, with how fast it goes with the blade's own."""
    squared = cosYaw * cosYaw
    (la, lp, lf, lt), (da, dp, df, dt) = _yawed_angle(aoa - zero, squared), _yawed_angle(aoa - zero, cosYaw)
    cl, _, clSlope, _, lr = _coefs(table, machs, la + zero - lag, mach)
    _, cd, _, cdSlope, dr = _coefs(table, machs, da + zero - lag, mach)
    own = lambda row, angle, per: aoa + (row + lag - zero - angle) / per
    low = max(own(lr[0], la, lp), own(dr[0], da, dp), lf + zero, df + zero)
    high = min(own(lr[1], la, lp), own(dr[1], da, dp), lt + zero, dt + zero)
    return cl / squared, cd / cosYaw, clSlope * lp / squared, cdSlope * dp / cosYaw, (low, high), la, lp


def _zero_lift(table):
    """fn_airfoilVariables - the angle of no lift, on the line between the last row at or under no angle and the next."""
    over = next((i for i, r in enumerate(table) if r[0] > 0), 0)
    if not over or table[over][1] == table[over - 1][1]:
        return 0.0
    lo, hi = table[over - 1], table[over]
    return lo[0] - lo[1] * (hi[0] - lo[0]) / (hi[1] - lo[1])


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
        self.zeroLift = _zero_lift(self.table)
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
        #numElements equal strips: [radius m, chord m, twist deg, its part of the blade in the span, that squared and that cubed]
        n = max(int(num('numElements')), 1)
        self.elements = []
        for lo, hi in ((e / n, (e + 1) / n) for e in range(n)):
            at = 0.75 * (hi ** 4 - lo ** 4) / (hi ** 3 - lo ** 3)
            self.elements.append([self.R * at, self.chord, self.twist * at, hi - lo, hi ** 2 - lo ** 2, hi ** 3 - lo ** 3])
        self.finArea = 0.0  # a tail rotor's vertical fins, m2: airframe.py gives it, where the aircraft has wings
        self.moi = (self.mass * self.R ** 2 / 3.0 + self.mass * self.chord ** 2 / 12.0) * self.numBlades
        self.reset()

    def reset(self):
        n = self.numBlades
        self.cone, self.coneRate, self.flap = -math.radians(self.droop), 0.0, [0.0] * 4
        self.vi, self.moments, self.psis, self.azimuth = [[5.0] * len(self.elements) for _ in range(n)], [0.0] * n, [0.0] * n, 0.0
        self.thrust = 0.0  # N, last worked out: what a wake needs
        self.thrustPerDeg, self.wantSlope = 0.0, False  # N a degree of collective, worked out when wanted
        self.blockage = 1.0  # what the fin in its air leaves of its push on the aircraft
        self.driven = False  # its torque last frame was the engines' to supply

    def _flow(self, vis):
        """The induced flow's mean over the disc, m/s, from each blade's elements'."""
        return sum(f * e[4] for vi in vis for f, e in zip(vi, self.elements)) / len(vis)

    # fn_rotorFinBlockageSolver
    def fin_blockage(self, vel):
        """What the fin in its air leaves of its push on the aircraft."""
        still, blown = 1.0 - FIN_BLOCKAGE * self.finArea / (math.pi * self.R ** 2), min(math.sqrt(_dot(vel, vel)) / (FIN_BLOCKAGE_GONE * KNOTS_TO_MPS), 1.0)
        return still + (1.0 - still) * blown * blown

    # fn_rotorGroundEffectSolver
    def ground(self, hubHeight, vFwd, vi):
        """The share of the induced flow the ground leaves, the hub hubHeight over it, m. None is out of ground effect."""
        if self.groundEffect <= 0.0 or hubHeight is None:
            return 1.0
        near = (self.R / (4.0 * max(hubHeight, GND_EFF_HEIGHT_MIN * self.R))) ** 2
        return max(1.0 - self.groundEffect * near / (1.0 + (vFwd / max(vi, 1.0)) ** 2), GND_EFF_FLOW_MIN)

    # fn_rotorInducedLossSolver
    def met(self, hubHeight, vFwd, vi):
        """What of the ideal induced flow the blades meet: the ground takes some away, the losses add."""
        leaves, vi = self.ground(hubHeight, vFwd, vi), max(vi, 0.1)
        return leaves * (1.0 + INDUCED_LOSS * leaves * vi / math.hypot(vFwd, vi))

    # fn_rotorWakeSolver
    def wake(self, vel):
        """(the induced flow of the rotor as a whole, m/s; the wake's skew and the disc's tilt aft, deg) as the rotor last was. No thrust, no wake."""
        if self.thrust <= 0.0:
            return 0.0, 0.0, 0.0
        v, vi = self._local(vel), self._flow(self.vi)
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

    # fn_rotorInducedFlowSolver and fn_rotorBladeElement
    def _element(self, element, vi, newtons, pitch, climb, u, bladeVel, vFwd, rho, omega, ground, rates, arm):
        """One element: its thrust, its torque about the mast, its induced velocity, and what a degree more collective adds where wanted."""
        radius, chord, _, span, spanSquared, spanCubed = element
        tip = omega * self.R
        v = omega * radius + u
        wrapped = lambda x: x - 360.0 if x > 180.0 else x + 360.0 if x < -180.0 else x
        liftPerCl = 0.5 * rho * (tip * tip / 3.0 * spanCubed + tip * u * spanSquared + u * u * span) * self.R * chord
        k = liftPerCl / (2.0 * rho * math.pi * self.R ** 2 / self.numBlades * spanSquared)
        #With the air from behind, the section's lift is down
        way, slope, mach = -1.0 if v < 0.0 else 1.0, 5.73 / max(abs(v), 1.0), abs(v) / SOUND_SPEED
        lag, outward = 0.0, rates[4]
        if v > 0.0:
            pitchRate, alongRate, riseRate, perMRate = rates[:4]
            met = climb + ground * vi + bladeVel
            rate = pitchRate - ((riseRate + perMRate * arm) * v - met * alongRate) / (v * v + met * met)
            lag = dynamic_stall(pitch - math.degrees(math.atan2(met, v)) - self.zeroLift, rate, chord, v, mach)
        #The air across it over all of it in its plane: the rest runs out along the blade
        cosYaw = max(abs(v) / max(math.hypot(v, outward), 1e-6), YAWED_COS_MIN)
        #What the lift read lag deg behind is multiplied by: on the line from no lift through it. x is from no lift
        carried = lambda x: 1.0 if lag == 0.0 or abs(x - lag) < 0.1 else x / (x - lag)
        for _ in range(newtons):
            q = climb + ground * vi
            W = max(math.sqrt(vFwd * vFwd + q * q), 1.0)
            aoa = wrapped(pitch - math.degrees(math.atan2(q + bladeVel, v)))
            cl, cd, clSlope, cdSlope, rows, angle, per = yawed_flow(self.table, self.machs, self.zeroLift, aoa, lag, mach, cosYaw)
            vi -= (vi * W - k * (way * cl * carried(angle) + slope * bladeVel)) / (W + vi * q * ground / W + k * slope * ground)
        flow = ground * vi

        full = math.atan2(climb + flow + bladeVel, v)
        aoaNew = wrapped(pitch - math.degrees(full))
        if newtons and rows[0] <= aoaNew < rows[1]:
            cl, cd, angle = cl + clSlope * (aoaNew - aoa), cd + cdSlope * (aoaNew - aoa), angle + per * (aoaNew - aoa)
        else:
            cl, cd, clSlope, cdSlope, _, angle, _ = yawed_flow(self.table, self.machs, self.zeroLift, aoaNew, lag, mach, cosYaw)
        cl *= carried(angle)
        phi = math.atan2(climb + flow, v)
        lift, drag = liftPerCl * cl, liftPerCl * cd
        thrust = lift * math.cos(phi) - drag * math.sin(phi)
        torque = (lift * math.sin(full) + drag * math.cos(full)) * radius
        perDeg = 0.0
        if self.wantSlope:
            #What a degree more collective adds to the thrust, the induced flow it draws settled
            through = climb + flow
            wake = max(math.sqrt(vFwd * vFwd + through * through), 1.0)
            airPer = math.degrees(v / (v * v + (through + bladeVel) ** 2))
            flowPer = ground * k * way * clSlope / (wake + flow * through / wake + k * way * clSlope * ground * airPer)
            perDeg = liftPerCl * ((clSlope * math.cos(phi) - cdSlope * math.sin(phi)) * (1.0 - airPer * flowPer)
                                  - (cl * math.sin(phi) + cd * math.cos(phi)) * flowPer * v / (v * v + through * through))
        return thrust, torque, vi, perDeg

    # fn_rotorBlade, fn_rotorBladeElementGroup and fn_rotorBladeAddForce, in the hub's axes about the hub
    def _blade(self, psi, vis, newtons, cone, coneRate, flap, pull, theta0, pitchF, rollF, v, w, hub, vFwd, rho, omega, coll, F, M,
               ground, scale, momentum=0.0):
        """One blade at psi, rad. Adds its force and moment (about the center of mass) to F and M, N and Nm.
        vis is its elements' induced velocity, ground the share of the induced
        flow the ground leaves, scale the torque correction, momentum what its own adds to its torque. Returns its thrust,
        torque, induced velocities and moment about its hinge."""
        s, c = math.sin(psi), math.cos(psi)
        side = -1.0 if self.dir == CW else 1.0
        a, b, ar, br = flap
        beta = cone + a * c + b * s
        sb, cb = math.sin(beta), math.cos(beta)
        d = (side * s, -c)                                #out along the blade, unflapped
        t = (side * c, s, 0.0)                            #the way it travels
        up = (-d[0] * sb, -d[1] * sb, cb)
        out = (d[0] * cb, d[1] * cb, sb)                  #out along the blade, flapped
        hinge = (d[0] * self.hinge, d[1] * self.hinge, 0.0)
        point = [hinge[i] + out[i] * self.arm for i in range(3)]
        flapRate = coneRate + ar * c + br * s + omega * (b * c - a * s)

        theta = theta0 - pitchF * s + rollF * c
        climb, u = v[2], v[0] * t[0] + v[1] * t[1]
        #The blade's own speed along the mast: at its hinge, and what each m out from there adds
        rise = _dot(v, up) - climb - _dot(_cross(w, [hub[i] + hinge[i] for i in range(3)]), up)
        perM = flapRate - _dot(_cross(w, out), up)
        #How fast all of it changes as the blade goes round: its pitch, the air along its travel, its own speed at the hinge and by each m out
        along = _dot(v, out)
        accel = omega * (br * c - ar * s) - omega ** 2 * (b * s + a * c)
        rates = (-omega * math.radians(pitchF * c + rollF * s), -omega * along, -(omega * u * beta + along * flapRate),
                 accel - omega * _dot(_cross(w, t), up), along)
        thrust = torque = moment = 0.0
        flows = []
        for element, vi in zip(self.elements, vis):
            arm = element[0] - self.hinge
            dT, dQ, vi, perDeg = self._element(element, vi, newtons, theta + element[2], climb, u, rise + perM * arm, vFwd, rho, omega, ground, rates, arm)
            thrust, torque, moment = thrust + dT, torque + dQ, moment + dT * arm
            self.thrustPerDeg += perDeg
            flows.append(vi)
        torque = (torque + momentum) * scale
        hingePull = thrust * self.blockage + pull[0] * c + pull[1] * s
        for force, at in (([up[i] * hingePull for i in range(3)], hinge), ([-t[i] * torque / self.r75 for i in range(3)], point)):
            m = _cross([hub[i] + at[i] for i in range(3)], force)
            for i in range(3):
                F[i] += force[i]
                M[i] += m[i]
        return thrust, torque, flows, moment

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
        theta0 = self.rootAngle + collF - math.degrees(cone) * self.delta3
        rollF *= -1.0 if self.dir == CW else 1.0
        v = self._local(vel)
        hub = self._local([p - q for p, q in zip(self.pos, com)])
        vFwd = math.hypot(v[0], v[1])
        ground, scale = self.met(hubHeight, vFwd, self._flow(self.vi)), self._torque_scale(vFwd)
        momentum, self.blockage = self._momentum(w, cone, coneRate, flap, omega), self.fin_blockage(vel)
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
        big, self.blockage = self.inertia + self.hinge * self.massMoment, self.fin_blockage(vel)
        soft, spin = self.hinge * self.massMoment * omega ** 2, damping * omega
        psis = [2.0 * math.pi * i / AZIMUTHS for i in range(AZIMUTHS)]
        vis, cone, a, b = [[8.0] * len(self.elements) for _ in psis], 0.0, 0.0, 0.0
        stop = -math.radians(self.droop)
        for n in range(60):
            F, M, thrust, torque, moments, self.thrustPerDeg = [0.0] * 3, [0.0] * 3, 0.0, 0.0, [], 0.0
            flap = [a, b, 0.0, 0.0]
            pull = (0.0, 0.0) if self.type == TAIL or cone <= stop else self._pull(turn, flap, omega)
            theta0 = self.rootAngle + collF - math.degrees(cone) * self.delta3
            moved = 0.0
            ground, scale = self.met(hubHeight, vFwd, self._flow(vis)), self._torque_scale(vFwd)
            momentum = self._momentum(w, cone, 0.0, flap, omega)
            for i, psi in enumerate(psis):
                t, q, vi, m = self._blade(psi, vis[i], 3 if n == 0 else 1, cone, 0.0, flap, pull, theta0, pitchF, rollF, v, w, hub, vFwd, rho,
                                          omega, coll, F, M, ground, scale, momentum)
                moved = max(moved, *(abs(x - y) for x, y in zip(vi, vis[i])))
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
            self.vi[i] = [x + (y - x) * part for x, y in zip(vis[j], vis[(j + 1) % AZIMUTHS])]
            self.moments[i] = moments[j] + (moments[(j + 1) % AZIMUTHS] - moments[j]) * part
        self._side_force(vFwd, torque, com, F, M)
        return self._model([f * k for f in F]), self._model([m * k for m in M]), thrust * k, torque * k
