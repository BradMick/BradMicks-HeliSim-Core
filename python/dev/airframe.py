"""The whole airframe's aerodynamic forces, outside Arma - the virtual wind tunnel. A 1:1 port of
fn_coreUpdateFlightModel's force path: every simple rotor (fn_simpleRotor, forward flight and
all), the fuselage (fn_fuselageFront, fn_fuselageTop, fn_fuselageSide) and every wing (fn_wing),
each through fn_aeroSurface, fn_aeroSurfaceGroup and fn_aeroSurfaceAddForce.

Run it:  set BMKHS_CONFIG=<pack>\\config\\bmkhs_config
         python python/dev/airframe.py trim --kt 134 --gwt 4923 [--pa 0 --fat 15] [--cyc 0.03]
         python python/dev/airframe.py sweep --gwt 4923 [--pa 0 --fat 15]
         python python/dev/airframe.py replay <Arma3.rpt> [--gwt 4923]

trim   - level, wings-level flight at an airspeed: the pitch attitude and collective at which the
         aerodynamic forces carry the weight and cancel the drag. Cyclic is an input (the pitch
         output the FMC and pilot hold, as the flight log records it), unless --bc and --cg are
         given, when it is solved too, for zero pitching moment.
sweep  - trim across the speed range, with the torque it takes.
replay - the steady stretches of a BMKHSLOG flight log, re-flown here at the logged attitude,
         speed and controls: what is left over is how far this file is from the game.

Frames. Rotor pivots are model space as declared; fuselage and wing panels are Object Builder
positions, and Core takes boundingCenter off them at init (fn_fuselageVariables,
fn_wingVariables). Forces do not depend on position at zero rotation rate, so a force trim needs
neither --bc nor --cg; moments do. Both come from the game:
    boundingCenter vehicle player        getCenterOfMass vehicle player

The stabilator (a surface named "stabilator") sits where fn_wing's schedule settles it - trim is
steady, so the 1.5 s lerp has arrived - undamaged and on a live DC bus.

The aircraft's control mixing (ControlMixing) is applied as fn_inputWrite applies it: the controls
every tool passes to forces() are the pilot's, with the SAS and holds, before the mixing.

Not ported: ground effect (out of ground effect only), damage, rotation-rate terms (trim is
steady, so they are zero).

If this file and the SQF ever disagree, the SQF is right and this file is the bug.
"""
import argparse
import glob
import math
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
import engine as E  # noqa: E402 - reads BMKHS_CONFIG at import
import forces as FO  # noqa: E402
import flightlog as FL  # noqa: E402

_add, _sub, _mul, _dot, _cross = FO._add, FO._sub, FO._mul, FO._dot, FO._cross
_sin, _cos = FO._sin, FO._cos
MPS_TO_KNOTS = 1.94384
KNOTS_TO_MPS = 0.51444
FT = E.FEET_TO_METERS
BLADE_PITCH_RANGE = 10.0  # rotor.hpp - a table rotor
BLADE_LIFT_SLOPE = 0.1  # rotor.hpp - lift coefficient per deg on one blade of a table rotor
BLADE_SPAN_75 = 0.5926  # rotor.hpp - a main rotor's blade span over its radius whose lift at 75% is the whole blade's
ROTOR_WEIGHT_LIFT_LOSS = 0.40  # core.hpp
ROTOR_WEIGHT_LIFT_GAIN = 0.80  # core.hpp
VEL_2D_MAX = 180.0 * KNOTS_TO_MPS  # fn_stateVelocities - the pitot reads 0 to 180 kt


def kt_key(mps):
    """An airspeed key to paste into a pack: held in m/s here, written in kt."""
    return '%g' % round(mps * MPS_TO_KNOTS, 2)


def _norm(v):
    m = math.sqrt(_dot(v, v))
    return [0.0, 0.0, 0.0] if m == 0.0 else _mul(v, 1.0 / m)


def _mag(v): return math.sqrt(_dot(v, v))


def _atan2(a, b):
    """SQF's a atan2 b, in degrees."""
    return math.degrees(math.atan2(a, b))


# ---------------------------------------------------------------------------------------------
# Config - the pack's own files, read the way fn_*Variables reads them
# ---------------------------------------------------------------------------------------------

def _load(name):
    return E.parse_hpp(E.AH64_CONFIG + '\\' + name)


AIRFOILS = {a['name']: a['table'] for a in _load('helisim_airfoils.hpp')['Airfoils'].values()}
_FUS = _load('helisim_fuselage.hpp')
_WINGS = _load('helisim_wings.hpp')


def fuselage_sets(bc):
    """fn_fuselageVariables - panel sets by name, panels less boundingCenter, each one group element."""
    out = {}
    n, cp = int(_FUS['numElements']), _FUS['chordLinePos']
    for p in _FUS['FuselagePanels'].values():
        panels = [[_sub(v, bc) for v in q] for q in p['panels']]
        facing = p['facing'].lower()
        out[p['name']] = dict(facing=facing, coefTable=p.get('coefTable', []),
                              dragCoefTable=p.get('dragCoefTable', []), numElements=n, chordLinePos=cp,
                              panels=panels, elements=[aero_surface_group(aero_surface(panels, facing, n, cp))])
    return out


def wings(bc):
    """fn_wingVariables - each surface one group element."""
    out = []
    for i, w in enumerate(_WINGS['Wings'].values()):
        panels = [[_sub(v, bc) for v in q] for q in w['panels']]
        facing, n, cp = w['facing'].lower(), int(w['numElements']), w['chordLinePos']
        out.append(dict(name=w.get('name') or 'wing %d' % (i + 1), facing=facing, numElements=n, chordLinePos=cp,
                        airfoilTable=AIRFOILS[w['airfoil']], panels=panels,
                        downwashTable=[[kt * KNOTS_TO_MPS, fpm * E.FPM_TO_MPS] for kt, fpm in (w.get('downwashTable') or [])],
                        dynPressureRatio=float(w.get('dynPressureRatio', 1.0)),
                        heliSimStabTable=stabilator_grid() if w.get('name') == 'stabilator' else [],
                        elements=[aero_surface_group(aero_surface(panels, facing, n, cp))]))
    return out


def get_area(a, b, c, d):
    """fn_mathGetArea."""
    return 0.5 * _mag(_cross(_sub(c, a), _sub(d, b)))


def density(paFt, fat):
    """fn_environment's density, dry, at a pressure altitude and the temperature there."""
    pressure = E.environment_pressure(paFt * FT)
    return (pressure * 100.0) / (E.GAS_CONSTANT_DRY_AIR * (fat + E.DEG_C_TO_KELVIN))


# ---------------------------------------------------------------------------------------------
# fn_simpleRotor - the force path in full, and the rotor torque it hands on. The flapping main rotor is Core's of
# 2026-12-03 (aa7ff41), on the rigid body. Core's SQF has it on branch dynamic-flapping (docs/DYNAMIC_FLAPPING.md)
# ---------------------------------------------------------------------------------------------

def simple_rotor(r, ctl, vel, rho, xmsnRpm, com, weightRatio=1.0, angVel=(0.0, 0.0, 0.0), dt=None):
    """One rotor: total force and moment about com (model space, N and Nm, no dt) and its shaft
    torque (Nm at the rotor, as fn_simpleRotor sums it). vel is bmkhs_velModelSpace, angVel
    bmkhs_angVelModelSpace (rad/s, left-handed, zero in a trim). weightRatio is gross weight over the
    weight a table rotor's tables were fitted at. The disc's flap and the main rotor's downwash are kept on r between
    calls, as Core keeps them on the rotor's hashmap: dt moves the flap on one frame from there. Without dt the disc has
    settled. A main rotor's blades fly their pitch through their airfoil; a tail rotor flies its tables."""
    pitchOutput, rollOutput, collOutput, tandemPitch, tandemYaw, lct = ctl
    isTail = r['type'].lower() == 'tail'
    isMain = r['type'].lower() == 'main'
    isCw = r['direction'].lower() == 'cw'

    p, rr, y = r['rotation']
    fVec = FO.math_vector_rotate([0.0, 1.0, 0.0], p, rr, y)
    rVec = FO.math_vector_rotate([1.0, 0.0, 0.0], p, rr, y)
    uVec = FO.math_vector_rotate([0.0, 0.0, 1.0], p, rr, y)
    pos = _add(r['pivot'], _mul(uVec, r['mastLength']))

    #The hub's own velocity: the airframe's turning moves it through the air (the rates are left-handed)
    velHub = _sub(vel, _cross(angVel, _sub(pos, com)))
    velX, velY, velZ = _dot(velHub, rVec), _dot(velHub, fVec), _dot(velHub, uVec)
    velXY = min(math.hypot(velX, velY), E.VEL_VNE)

    rpm = xmsnRpm / r['gearRatio']
    omega = 0.0 if rpm == 0.0 else (2.0 * math.pi) * (rpm / 60.0)
    bladeArea = r['bladeRadius'] * r['bladeChord']
    tipVel = omega * r['bladeRadius']
    bladeRad75 = r['bladeRadius'] * 0.75
    bladeVel75 = omega * bladeRad75
    tableKey = E.simple_rotor_table_key(r, collOutput)

    #A table rotor: air down through a lifting rotor's disc costs angle of attack, off the collective - more of it
    #the more weight is carried. The blades give less for the collective over the fitted weight and
    #more under it, in with airspeed so the hover stands. A main rotor has no table
    liftCoef, dragCoef = 0.0, 0.0
    if not isMain:
        liftKey, gwtLiftScalar = tableKey, 1.0
        if not isTail and bladeVel75 > 1.0:
            liftKey = tableKey - (math.sqrt(weightRatio) * math.degrees(max(velZ, 0.0) / bladeVel75) / BLADE_PITCH_RANGE)
            gwtLiftScalar = 1.0 - (ROTOR_WEIGHT_LIFT_LOSS if weightRatio > 1.0 else ROTOR_WEIGHT_LIFT_GAIN) * (weightRatio - 1.0) * min(velXY / E.VEL_ETL, 1.0)
        liftCoef = E.math_linear_interp_2d(E.math_build_interp_grid(r['liftCoefTable']), liftKey, velXY) * gwtLiftScalar
        dragCoef = E.math_linear_interp_2d(E.math_build_interp_grid(r['dragCoefTable']), tableKey, velXY)
    axialVel = velZ * (-1.0 if liftCoef < 0 else 1.0)
    viDenom = E.linear_conversion(-7.62, -19.30, axialVel, E.VEL_VRS, E.VEL_VRS * 0.1, True)
    torqueSign = -1.0 if isCw else 1.0
    q = 0.5 * rho * bladeArea * (bladeVel75 * bladeVel75)
    bladeScalar = r['numBlades'] / 4

    #A table rotor's induced velocity factor. A main rotor's descent is in its blades' angle of attack
    if isMain:
        viScalar = 1.0
    elif axialVel < -E.VEL_VRS and velXY < E.VEL_ETL:
        viScalar = 0.0
    else:
        viScalar = 1 - ((axialVel if isTail else min(axialVel, 0.0)) / viDenom)

    #A main rotor's blade pitch at 75% radius, deg - the collective's - and its airfoil
    collPitch, airfoil = 0.0, []
    if isMain:
        for k in ('collectivePitchMin', 'collectivePitchMax', 'airfoil'):
            if k not in r:
                raise SystemExit('The main rotor declares no %s (helisim_simpleRotor.hpp): its blades need it to lift' % k)
        collPitch = r['collectivePitchMin'] + E.clamp(tableKey, 0.0, 1.0) * (r['collectivePitchMax'] - r['collectivePitchMin'])
        airfoil = AIRFOILS[r['airfoil']]
    #Half the air's density times the blade area the 75% point stands for
    halfRhoArea = 0.5 * rho * r['bladeRadius'] * BLADE_SPAN_75 * r['bladeChord']

    gndEffScalar = 1.0  # out of ground effect
    #Tandem fore/aft stick - lift moved from one rotor to the other, the same on every blade
    tandemLiftCoef = tandemPitch * r.get('tandemPitchLiftCoef', 0.0)

    #Blade positions i * 90 deg about the mast - 0 right, 1 aft, 2 left, 3 front - each travelling along its forward axis.
    #air is the velocity at its 75% point: the hub's, and what the airframe's turning adds there, which damps
    rot = FO.math_vector_rotate_around_axis
    frames = []
    for i in range(4):
        locR, locF = rot(rVec, uVec, i * 90.0), rot(fVec, uVec, i * 90.0)
        point = _add(pos, _mul(locR, bladeRad75))
        turn = _cross(angVel, _sub(point, pos))
        air = _sub(velHub, turn)
        trav = _mul(locF, torqueSign)
        #The blade's spin carried round by the airframe's turning, 1/s2 (NASA TM-78575 eq 1)
        gyro = 2.0 * omega * _dot(angVel, _cross(trav, uVec)) if isMain else 0.0
        frames.append((locR, locF, trav, point, air, gyro, turn))
    #Azimuth from the tail along the rotation; cyclic pitch goes in a quarter turn ahead of where the blade rises
    psi = [270.0, 0.0, 90.0, 180.0] if isCw else [90.0, 0.0, 270.0, 180.0]
    cyclic, hinge = [0.0, 0.0, 0.0, 0.0], 0.0
    if isMain:
        for k in ('hingeOffsetRatio', 'lonCyclicMin', 'lonCyclicMid', 'lonCyclicMax', 'latCyclicMin', 'latCyclicMid', 'latCyclicMax'):
            if k not in r:
                raise SystemExit('The main rotor declares no %s (helisim_simpleRotor.hpp): its blades need it to flap' % k)
        hinge = r['hingeOffsetRatio'] * r['bladeRadius']
        #Cyclic blade pitch, deg - the LCT is longitudinal cyclic, - forward; tandem yaw is lateral cyclic on top of roll's
        lonCyclic = FO.math_linear_interp_from_center(-1, 1, pitchOutput, r['lonCyclicMin'], r['lonCyclicMid'], r['lonCyclicMax']) - lct
        latCyclic = FO.math_linear_interp_from_center(-1, 1, rollOutput, r['latCyclicMin'], r['latCyclicMid'], r['latCyclicMax'])
        latCyclic += FO.math_linear_interp_from_center(-1, 1, tandemYaw, r['latCyclicMin'], r['latCyclicMid'], r['latCyclicMax'])
        ahead = [((i + 1) if isCw else (i + 3)) % 4 for i in range(4)]
        cyclic = [latCyclic * _cos(a * 90.0) + lonCyclic * _sin(a * 90.0) for a in ahead]

    #Which way the wake leaves the disc, in its plane
    downstream = [0.0, 0.0, 0.0]
    velInPlane = _sub(velHub, _mul(uVec, velZ))
    inPlane = _mag(velInPlane)
    if inPlane > 0.01:
        downstream = _mul(velInPlane, -1.0 / inPlane)

    #Blade on its hinge - uniform outboard of it
    bladeLength = r['bladeRadius'] - hinge
    flapS = r['bladeMass'] * bladeLength / 2.0
    flapI = r['bladeMass'] * bladeLength ** 2 / 3.0
    flapK = flapI * omega * omega
    flapLb2 = 1.0 + (hinge * flapS / flapI) if flapI > 0.0 else 1.0

    def blade_airflow(flap, rate, viMean):
        """Each blade's [flap, lift normal, uT, uP] for a disc flap state [coning, forward, side] deg, its rate, rad/s, and
        the mean downwash, m/s - heavier at the back of the disc by the wake angle (Padfield eq 3.143-3.145)."""
        b0, b1c, b1s = flap
        chi = _atan2(velXY, viMean + velZ)
        kWake = math.tan(math.radians(chi / 2.0)) if chi < 90.0 else 1.0 / math.tan(math.radians(chi / 2.0))
        out = []
        for i in range(4):
            locR, locF, trav, _, air, _, _ = frames[i]
            c, s = _cos(psi[i]), _sin(psi[i])
            beta = b0 + b1c * c + b1s * s
            betaDot = omega * math.radians(b1s * c - b1c * s) + rate[0] + rate[1] * c + rate[2] * s
            n = rot(uVec, locF, beta)
            uT = bladeVel75 + (_dot(air, trav) if isMain else 0.0)
            viHere = viMean * (1.0 + 0.75 * kWake * _dot(locR, downstream))
            uP = _dot(air, n) + viHere + (bladeRad75 - hinge) * betaDot
            out.append((beta, n, uT, uP))
        return out

    def blade_lifts(flap, rate, viMean):
        """A main rotor's blades: each one's angle of attack, its blade pitch less its airflow angle, through the airfoil.
        Per position [flap, lift normal, airflow angle deg, drag N, lift N, lift N before ground effect]."""
        out = []
        for i, (beta, n, uT, uP) in enumerate(blade_airflow(flap, rate, viMean)):
            phi = _atan2(uP, uT)
            qi = halfRhoArea * (uT * uT + uP * uP)
            _, cl, cd = E.math_linear_interp(airfoil, collPitch + cyclic[i] - phi)
            lift = cl * qi
            out.append((beta, n, phi, cd * qi, lift * gndEffScalar + tandemLiftCoef * q, lift))
        return out

    def table_lifts(flap, rate):
        """A table rotor's blades: the table's lift on average, shared by each blade's airspeed and airflow angle.
        Per position [flap, lift normal, angle off the mean airflow, airspeed share, lift N]."""
        st = blade_airflow(flap, rate, 0.0)
        phiMean = sum(_atan2(uP, uT) for _, _, uT, uP in st) / 4.0
        uT2Mean = sum(uT * uT for _, _, uT, _ in st) / 4.0
        base, raw = 0.0, []
        #What the upflow adds to the lift is the same on all four, as Core's. The rest goes by each blade's airspeed
        clMean, clRise = liftCoef * min(viScalar, 1.0), liftCoef * max(viScalar - 1.0, 0.0)
        for i, (beta, n, uT, uP) in enumerate(st):
            phi = _atan2(uP, uT)
            qShare = (uT * uT) / uT2Mean if uT2Mean > 0.0 else 1.0
            dAlpha = 0.0 - (phi - phiMean)
            base += (clMean + clRise) * q / 4.0
            raw.append((((clMean + BLADE_LIFT_SLOPE * dAlpha) * qShare + clRise) * q, qShare, phi - phiMean))
        shift = base - sum(x[0] for x in raw) / 4.0
        return [(st[i][0], st[i][1], raw[i][2], raw[i][1], (raw[i][0] + shift) * gndEffScalar + tandemLiftCoef * q)
                for i in range(4)]

    def vi_for(thrust):
        """Momentum theory's mean downwash for a thrust (Padfield eq 3.139). Straight down, between the helicopter and
        windmill states, Young's line (eq 3.133-3.134); the windmill brake state past it (eq 3.131). It gives way to the
        forward flight solution by an in-plane speed of one hover downwash."""
        if thrust <= 0.0:
            return 0.0
        vh2 = thrust / (2.0 * rho * math.pi * r['bladeRadius'] ** 2)
        vh = math.sqrt(vh2)
        viG = vh
        for _ in range(30):
            vt = math.sqrt(velXY * velXY + (velZ + viG) ** 2)
            viG = 0.5 * viG + 0.5 * (vh2 / max(vt, 0.5))
        rd = -velZ / vh
        if rd <= 0.0:
            return viG
        viY = vh * ((1.0 + rd) if rd <= 1.5 else (7.0 - 3.0 * rd) if rd <= 2.0 else (rd / 2.0 - math.sqrt(rd * rd / 4.0 - 1.0)))
        k = min(velXY / vh, 1.0)
        return viY * (1.0 - k) + viG * k

    #Downwash - momentum theory on the thrust the blades make, solved with that thrust on last call's disc
    vi = 0.0
    if isMain and tipVel > 1.0:
        was = r.setdefault('flapAngles', [0.0, 0.0, 0.0])
        vi = r.get('inducedVel', 0.0)
        for _ in range(40):
            step = 0.5 * (vi_for(sum(x[5] for x in blade_lifts(was, [0.0, 0.0, 0.0], vi)) * bladeScalar) - vi)
            vi += step
            if abs(step) < 0.000001:
                break
        r['inducedVel'] = vi

    #Flap - the disc's coning and two tilts where each blade's lift moment about its hinge meets its spin pull and the
    #airframe's turning, solved every call from the last. With dt, where they meet at the end of the frame: the disc lags
    flap, rate = [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
    if isMain and omega > 1.0 and flapI > 0.0:
        was = r.setdefault('flapAngles', [0.0, 0.0, 0.0])
        flap = list(was)

        def rates(f): return [math.radians(a - b) / dt for a, b in zip(f, was)] if dt else [0.0, 0.0, 0.0]

        def residual(f):
            fr = rates(f)
            m = [x[4] * (bladeRad75 - hinge) + (flapI + hinge * flapS) * frames[i][5] for i, x in enumerate(blade_lifts(f, fr, vi))]
            m0 = sum(m) / 4.0
            m1c = sum(m[i] * _cos(psi[i]) for i in range(4)) / 2.0
            m1s = sum(m[i] * _sin(psi[i]) for i in range(4)) / 2.0
            return [flapK * flapLb2 * math.radians(f[0]) + flapS * E.GRAVITY - m0,
                    flapK * (flapLb2 - 1.0) * math.radians(f[1]) + 2.0 * flapI * omega * fr[2] - m1c,
                    flapK * (flapLb2 - 1.0) * math.radians(f[2]) - 2.0 * flapI * omega * fr[1] - m1s]

        def det(a, b, c): return _dot(a, _cross(b, c))
        for _ in range(6):
            r0 = residual(flap)
            cols = []
            for k in range(3):
                fp = list(flap)
                fp[k] += 0.001
                cols.append([(a - b) / 0.001 for a, b in zip(residual(fp), r0)])
            d = det(*cols)
            if abs(d) < 1e-9:
                break
            rhs = [-v for v in r0]
            dx = [det(rhs, cols[1], cols[2]) / d, det(cols[0], rhs, cols[2]) / d, det(cols[0], cols[1], rhs) / d]
            dx = [min(max(v, -5.0), 5.0) for v in dx]
            flap = [flap[k] + dx[k] for k in range(3)]
            if max(abs(v) for v in dx) < 0.0001:
                break
        if any(math.isnan(v) or math.isinf(v) for v in flap):
            flap = [0.0, 0.0, 0.0]
        rate = rates(flap)
        r['flapAngles'] = flap
    stations = blade_lifts(flap, rate, vi) if isMain else table_lifts(flap, rate)

    F, M, rotorTorque, thrust = [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], 0.0, 0.0
    for i in range(4):
        locR, locF, trav, point, _, gyro, _ = frames[i]
        #A main rotor's 4th is its drag, N; a table rotor's its airspeed share
        beta, n, phi, dragOrShare, lift = stations[i][:5]
        bladeDir = rot(locR, locF, beta)
        hingePos = _add(pos, _mul(locR, hinge))
        bladeThrustPos = _add(hingePos, _mul(bladeDir, bladeRad75 - hinge))

        liftDir = _sub(_mul(n, _cos(phi)), _mul(trav, _sin(phi)))
        liftVec = _mul(liftDir, lift * bladeScalar)
        thrust += lift * bladeScalar
        if isMain:
            #Drag along the blade's own airflow: its part along the travel brakes the rotor, blade by blade
            rotorTorque += dragOrShare * _cos(phi) * bladeRad75 * bladeScalar
            liftVec = _sub(liftVec, _mul(n, dragOrShare * _sin(phi) * bladeScalar))
            #The part along the travel in the mast's plane, at the blade's 75% point about the mast - the torque reaches the
            #airframe about the mast
            dragVec = _mul(trav, -dragOrShare * _cos(phi) * bladeScalar * r['reacTqScalar'])
        else:
            bladeDrag = dragCoef * q * bladeScalar
            rotorTorque += bladeDrag * bladeRad75
            #Drag in the mast's plane, at the blade's 75% point about the mast
            dragVec = _mul(locF, -bladeDrag * dragOrShare * torqueSign * r['reacTqScalar'])

        F = _add(_add(F, liftVec), dragVec)
        M = _add(M, _cross(_sub(bladeThrustPos, com), liftVec))
        M = _add(M, _cross(_sub(point, com), dragVec))
        if isMain:
            #Only the blade's pull at its hinge reaches the hub: the share of its lift that turns the blade itself does not
            c, s = _cos(psi[i]), _sin(psi[i])
            moving = ((2.0 * omega * rate[2] - omega * omega * math.radians(flap[1])) * c
                      - (2.0 * omega * rate[1] + omega * omega * math.radians(flap[2])) * s)
            pull = lift - flapS * moving + (flapS + hinge * r['bladeMass']) * gyro
            M = _add(M, _mul(_cross(locR, uVec), (hinge * pull - bladeRad75 * lift) * bladeScalar))
    #A main rotor's induced torque, the whole disc's: thrust times the downwash and the air down through the disc, over the
    #rotor speed (momentum power, Padfield ch 3). Air up through the disc past the downwash drives the rotor
    if isMain and omega > 1.0:
        rawThrust = sum(x[5] for x in stations) * bladeScalar
        discNorm = _norm([sum(x[1][k] for x in stations) for k in range(3)])
        rotorTorque += rawThrust * (vi + _dot(velHub, discNorm)) / omega
    #The pack's side force correction - a fraction of the thrust by airspeed, to the retreating side. A force only:
    #no torque (fn_utilAddForce's _applyTorque false)
    sfc = r.get('sideForceCorrection') or []
    if sfc:
        F = _add(F, _mul(rVec, -torqueSign * E.math_linear_interp(sfc, velXY)[1] * thrust))
    return F, M, rotorTorque


# ---------------------------------------------------------------------------------------------
# fn_aeroSurface, fn_aeroSurfaceGroup, fn_aeroSurfaceAddForce - every wing, fin and fuselage panel set
# ---------------------------------------------------------------------------------------------

_FACINGS = {'right': [1.0, 0.0, 0.0], 'left': [-1.0, 0.0, 0.0], 'forward': [0.0, 1.0, 0.0],
            'backward': [0.0, -1.0, 0.0], 'up': [0.0, 0.0, 1.0], 'down': [0.0, 0.0, -1.0]}


def aero_surface(surface, facing, n, cp):
    """Quads cut into elements (point, area, chord, normal, chord length) - always at least one per quad."""
    facing = _FACINGS[facing]
    n = max(int(n), 1)
    out = []
    for A, B, C, D in surface:
        for j in range(n):
            a = _add(A, _mul(_sub(B, A), j / n))
            b = _add(A, _mul(_sub(B, A), (j + 1) / n))
            c = _add(D, _mul(_sub(C, D), (j + 1) / n))
            d = _add(D, _mul(_sub(C, D), j / n))
            f = _add(d, _mul(_sub(a, d), 1.0 - cp))
            g = _add(c, _mul(_sub(b, c), 1.0 - cp))
            e = _add(f, _mul(_sub(g, f), 0.5))
            chordVec = _sub(_add(a, _mul(_sub(b, a), 0.5)), _add(d, _mul(_sub(c, d), 0.5)))
            chordLine = _norm(chordVec)
            up = _norm(_cross(_norm(_sub(g, f)), chordLine))
            if _dot(up, facing) < 0.0:
                up = _mul(up, -1.0)
            out.append((e, get_area(a, b, c, d), chordLine, up, _mag(chordVec), cp))
    return out


def aero_surface_group(elements):
    """fn_aeroSurfaceGroup - one element: summed area at the area-weighted point, chord and normal, and the set's
    length along that chord, leading edge to trailing edge."""
    area = sum(el[1] for el in elements)
    point, chord, up = [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
    for e, a, c, u, _, _ in elements:
        point, chord, up = _add(point, _mul(e, a)), _add(chord, _mul(c, a)), _add(up, _mul(u, a))
    up = _norm(up)
    chord = _norm(_sub(chord, _mul(up, _dot(chord, up))))
    along = [_dot(chord, _add(e, _mul(c, n * k))) for e, _, c, _, n, cp in elements for k in (cp, cp - 1.0)]
    return (_mul(point, 1.0 / area), area, chord, up, max(along) - min(along))


def aero_surface_add_force(elements, coefTable, vel, rho, com, angVel=(0.0, 0.0, 0.0), downwash=(0.0, 0.0, 0.0),
                           dynPressureRatio=1.0):
    """fn_aeroSurfaceAddForce - force and moment about com. angVel is bmkhs_angVelModelSpace (left-handed).
    downwash is air added to what each element meets, dynPressureRatio scales its dynamic pressure. A coefTable row may
    carry a fourth number, the moment coefficient CM on the element's area and length, + turning the leading edge the
    way the surface faces (fits/oh6a.txt, AFTER THE FLIGHT 35)."""
    F, M = [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
    rho = rho * dynPressureRatio
    for e, area, chordLine, up, length in elements:
        relWind = _add(_add(_mul(vel, -1.0), _cross(angVel, _sub(e, com))), downwash)
        relWind = _add(_mul(chordLine, _dot(chordLine, relWind)), _mul(up, _dot(up, relWind)))
        rwN = _norm(relWind)
        aoa = math.degrees(math.acos(E.clamp(_dot(chordLine, _mul(rwN, -1.0)), -1.0, 1.0)))
        if _dot(up, rwN) < 0.0:
            aoa = -aoa
        row = E.math_linear_interp(coefTable, aoa)
        vv = min(_mag(relWind), E.VEL_VNE)
        lift = row[1] * 0.5 * rho * area * (vv * vv)
        drag = row[2] * 0.5 * rho * area * (vv * vv)
        liftVec = _mul(_norm(_cross(_cross(rwN, up), rwN)), lift)
        dragVec = _mul(rwN, drag)
        arm = _sub(e, com)
        for v in (liftVec, dragVec):
            F = _add(F, v)
            M = _add(M, _cross(arm, v))
        if len(row) > 3:
            M = _add(M, _mul(_cross(chordLine, up), row[3] * 0.5 * rho * area * (vv * vv) * length))
    return F, M


# ---------------------------------------------------------------------------------------------
# fn_fuselageFront, fn_fuselageTop, fn_fuselageSide
# ---------------------------------------------------------------------------------------------

def fuselage_front(s, vel, rho, paFt, com, angVel=(0.0, 0.0, 0.0)):
    """Drag only - CL 0 and the altitude's CD at every AoA."""
    cd = E.math_linear_interp(s['dragCoefTable'], paFt)[1]
    return aero_surface_add_force(s['elements'], [[0.0, 0.0, cd]], vel, rho, com, angVel)


def fuselage_panels(s, vel, rho, com, angVel=(0.0, 0.0, 0.0)):
    """fn_fuselageTop, fn_fuselageSide - the set's coefTable."""
    return aero_surface_add_force(s['elements'], s['coefTable'], vel, rho, com, angVel)


# ---------------------------------------------------------------------------------------------
# fn_wing
# ---------------------------------------------------------------------------------------------


def stabilator_grid():
    """fn_wingVariables' heliSimStabTable - its header row's kt held in m/s."""
    table = _WINGS['heliSimStabTable']
    return E.math_build_interp_grid([[c * KNOTS_TO_MPS if isinstance(c, (int, float)) else c for c in table[0]]] + table[1:])


def stabilator_theta(w, vel, coll):
    """fn_wing's stabilator incidence (deg), settled."""
    vel2D = E.clamp(vel[1], 0.0, 180.0 * KNOTS_TO_MPS)  #fn_stateVelocities
    return E.math_linear_interp_2d(w['heliSimStabTable'], coll, vel2D)


def wing(w, vel, rho, com, coll, angVel=(0.0, 0.0, 0.0)):
    elements = w['elements']
    if w['name'] == 'stabilator':
        stabTheta = stabilator_theta(w, vel, coll)
        #Trailing edges rotate about the leading edge
        panels = [[A, B, _sub(B, FO.math_vector_rotate_around_axis(_sub(B, C), [1.0, 0.0, 0.0], stabTheta)),
                   _sub(A, FO.math_vector_rotate_around_axis(_sub(A, D), [1.0, 0.0, 0.0], stabTheta))]
                  for A, B, C, D in w['panels']]
        elements = [aero_surface_group(aero_surface(panels, w['facing'], w['numElements'], w['chordLinePos']))]
    #Rotor downwash at the surface, by airspeed - straight down
    downwash = [0.0, 0.0, 0.0]
    if w['downwashTable']:
        vel2D = E.clamp(vel[1], 0.0, 180.0 * KNOTS_TO_MPS)  #fn_stateVelocities
        downwash = [0.0, 0.0, -E.math_linear_interp(w['downwashTable'], vel2D)[1]]
    return aero_surface_add_force(elements, w['airfoilTable'], vel, rho, com, angVel, downwash, w['dynPressureRatio'])


# ---------------------------------------------------------------------------------------------
# The aircraft
# ---------------------------------------------------------------------------------------------

class Airframe:
    def __init__(self, bc=(0.0, 0.0, 0.0), cg=(0.0, 0.0, 0.0)):
        self.bc, self.cg = list(bc), list(cg)
        self.fus = fuselage_sets(self.bc)
        self.wings = wings(self.bc)
        self.rotors = FO.rotors()
        e = E.CFG['Engines']['Engine01']
        self.rpm = e['designRpm'] * e['npFly']
        self.refTq = (e['powerKw'] * 1000) / (e['designRpm'] * e['npFly'] * 0.10472)
        self.numEngines = E.num_engines(E.CFG)
        #fitGrossMass, kg - 0 when the pack names none, and lift takes no weight adjustment
        self.fitGwt = float(E.CFG.get('fitGrossMass', 0.0))
        self.mixes = FO.control_mixes()

    def control_outputs(self, pitch, roll, yaw, coll, vel, mixPedal=None, mix=True):
        """fn_inputWrite's sums to the rotors (bmkhs_fltCtrl*Out): pitch, roll and yaw - the pilot's over
        the trim, the SAS and the holds - plus the mixing, each held to its stops; the collective plus the
        collective mixes. The mixing reads mixPedal, the pilot's pedal
        over its trim (the yaw given when None), the collective held to 0..1, and the forward speed in vel
        (model space, m/s). mix False: none - a rotor on its own. Returns (pitch, roll, yaw, the rotors'
        collective)."""
        rotorColl = coll
        if mix and self.mixes:
            kts = E.clamp(vel[1], 0.0, VEL_2D_MAX) * MPS_TO_KNOTS
            m = FO.fmc_control_mixing(self.mixes, E.clamp(coll, 0.0, 1.0), yaw if mixPedal is None else mixPedal, kts)
            pitch, roll, yaw, rotorColl = pitch + m[0], roll + m[1], yaw + m[2], coll + m[3]
        return E.clamp(pitch, -1.0, 1.0), E.clamp(roll, -1.0, 1.0), E.clamp(yaw, -1.0, 1.0), rotorColl

    def tail_command(self, pedal, coll, vel):
        """The yaw the tail rotor gets for a pilot's pedal, no SAS or hold in it: the pedal and the mixing."""
        return self.control_outputs(0.0, 0.0, pedal, coll, vel)[2]

    def forces(self, vel, pitch, roll, yaw, coll, rho, paFt, parts=False, gwt=None, angVel=(0.0, 0.0, 0.0),
               mixPedal=None, mix=True, dt=None):
        """Sum of every aerodynamic force and moment about the CoM, model space, and the gauge
        torque per engine (fraction). parts returns each contributor too. The controls are before
        the mixing; mixPedal and mix as control_outputs(); dt as simple_rotor()."""
        out = {}
        tq = 0.0
        #fn_simpleRotor: gross weight over the fitted weight, and the air the tables were fitted in -
        #sea level, 15 C - over the air it is flown in
        weightRatio = ((gwt / self.fitGwt) * (E.ISA_STD_DAY_AIR_DENSITY / rho)) if (gwt and self.fitGwt > 0.0) else 1.0
        #The rotors take the mixed controls; the wings the pilot's collective, as fn_wing reads it
        pitch, roll, yaw, rotorColl = self.control_outputs(pitch, roll, yaw, coll, vel, mixPedal, mix)
        for r in self.rotors:
            ctl = FO.simple_rotor_control(r, pitch, roll, yaw, rotorColl, math.hypot(vel[0], vel[1]) * MPS_TO_KNOTS, paFt)
            f, m, rt = simple_rotor(r, ctl, vel, rho, self.rpm, self.cg, weightRatio, angVel, dt)
            #A tandem has two main rotors - the position keeps their keys apart.
            out[r['type'] + ' rotor' + (' ' + r['position'] if r.get('position') else '')] = (f, m)
            tq += rt / r['gearRatio']
        out['fuse front'] = fuselage_front(self.fus['fuselageFront'], vel, rho, paFt, self.cg, angVel)
        out['fuse top'] = fuselage_panels(self.fus['fuselageTop'], vel, rho, self.cg, angVel)
        out['fuse side'] = fuselage_panels(self.fus['fuselageSide'], vel, rho, self.cg, angVel)
        for w in self.wings:
            out[w['name']] = wing(w, vel, rho, self.cg, coll, angVel)
        F, M = [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
        for f, m in out.values():
            F, M = _add(F, f), _add(M, m)
        #The drivetrain's constant drag rides on the rotors' at the gauge.
        gauge = tq / (self.numEngines * self.refTq) + float(E.CFG.get('drivetrainDrag', 0.0))
        return (F, M, gauge, out) if parts else (F, M, gauge)


def body_state(v, pitchDeg):
    """Level flight, wings level: model-space velocity and the unit weight direction for an
    airspeed v (m/s) and a pitch attitude (deg, nose up positive - BIS_fnc_getPitchBank)."""
    vel = [0.0, v * _cos(pitchDeg), -v * _sin(pitchDeg)]
    down = [0.0, -_sin(pitchDeg), -_cos(pitchDeg)]
    return vel, down


#The three forces and three moments of level flight: the unit, and which way + and - push
LEFT_OVER = (('N', 'force to the right', 'force to the left'), ('N', 'forward force', 'aft force'), ('N', 'force up', 'force down'),
             ('Nm', 'nose up moment', 'nose down moment'), ('Nm', 'roll right moment', 'roll left moment'), ('Nm', 'nose left moment', 'nose right moment'))


def why_no_trim(controls, left, W, limit):
    """What keeps a trim from being level flight, in words: every control at or past its stop, of [(name, value, least, most)],
    and what is left over where `left`, LEFT_OVER's six over the weight W, do not balance inside limit."""
    why = ['the %s is at %+.3f and stops at %+.0f' % (name, v, lo if v <= lo else hi) for name, v, lo, hi in controls if not lo < v < hi]
    worst = max(abs(v) for v in left)
    if not worst < limit:
        why.append('it does not balance, with %s left over' % ', '.join('%.0f %s of %s' % (
            abs(v) * W, unit, plus if v > 0.0 else minus) for v, (unit, plus, minus) in zip(left, LEFT_OVER) if not abs(v) < 0.1 * worst))
    return '; '.join(why)


def trim(af, v, gwt, rho, paFt, cyc=0.0, cycLR=0.0, pedal=0.0, solveCyc=False, guess=(-3.0, 0.6, 0.0)):
    """Pitch attitude and collective (and cyclic pitch, with solveCyc) at which the force along
    and normal to the body, in the longitudinal plane, nets to zero with the weight (and the
    pitching moment, with solveCyc). Newton on a numerical Jacobian. 'why' says what is wrong when 'ok' is False."""
    W = gwt * E.GRAVITY
    x = list(guess[:3] if solveCyc else guess[:2])

    def res(x):
        th, c = x[0], x[1]
        cp = x[2] if solveCyc else cyc
        vel, down = body_state(v, th)
        F, M, _ = af.forces(vel, cp, cycLR, pedal, c, rho, paFt, gwt=gwt)
        r = [(F[1] + W * down[1]) / W, (F[2] + W * down[2]) / W]
        if solveCyc:
            r.append(M[0] / (W * 1.0))
        return r
    for _ in range(60):
        r0 = res(x)
        if max(abs(a) for a in r0) < 1e-6:
            break
        n = len(x)
        J = []
        for k in range(n):
            h = 1e-3 if k == 0 else 1e-5
            xx = list(x)
            xx[k] += h
            J.append([(a - b) / h for a, b in zip(res(xx), r0)])
        #Solve J^T-columns system: sum_k J[k][i] dx_k = -r0[i]
        A = [[J[k][i] for k in range(n)] for i in range(n)]
        dx = _solve(A, [-a for a in r0])
        if dx is None:
            break
        x = [x[0] + dx[0], E.clamp(x[1] + dx[1], 0.0, 1.0)] + ([E.clamp(x[2] + dx[2], -1.0, 1.0)] if solveCyc else [])
    th, c = x[0], x[1]
    cp = x[2] if solveCyc else cyc
    vel, down = body_state(v, th)
    F, M, g = af.forces(vel, cp, cycLR, pedal, c, rho, paFt, gwt=gwt)
    r = res(x)
    ok = max(abs(a) for a in r) < 1e-4
    why = '' if ok else why_no_trim([('collective', c, 0.0, 1.0)] + ([('forward stick', cp, -1.0, 1.0)] if solveCyc else []),
                                    [0.0, r[0], r[1], r[2] if solveCyc else 0.0, 0.0, 0.0], W, 1e-4)
    return dict(pitch=th, coll=c, cyc=cp, tq=g, F=F, M=M, ok=ok, why=why, bodyKt=vel[1] * MPS_TO_KNOTS)


def _solve(A, b):
    n = len(b)
    m = [row[:] + [b[i]] for i, row in enumerate(A)]
    for i in range(n):
        p = max(range(i, n), key=lambda r: abs(m[r][i]))
        if abs(m[p][i]) < 1e-12:
            return None
        m[i], m[p] = m[p], m[i]
        for r in range(n):
            if r != i:
                k = m[r][i] / m[i][i]
                m[r] = [a - k * bb for a, bb in zip(m[r], m[i])]
    return [m[i][n] / m[i][i] for i in range(n)]


# ---------------------------------------------------------------------------------------------
# Reports
# ---------------------------------------------------------------------------------------------

def report_trim(af, a, kts):
    rho = density(a.pa, a.fat)
    print('Level flight, %.0f kg, %.0f ft PA, %.0f C (rho %.4f), %s' % (
        a.gwt, a.pa, a.fat, rho, 'cyclic solved for zero pitch moment' if a.solve else 'cyclic pitch %.3f' % a.cyc))
    print('  kt(TAS)  kt(body)  pitch   coll    cyc    TQ%   ok')
    g = (-1.0, 0.6, 0.0)
    for kt in kts:
        t = trim(af, kt / MPS_TO_KNOTS, a.gwt, rho, a.pa, a.cyc, a.cycLR, a.pedal, a.solve, g)
        #A speed that does not trim leaves the next one starting from the last that did
        if t['ok']:
            g = (t['pitch'], t['coll'], t['cyc'])
        print('  %6.0f   %6.1f   %+5.2f  %.3f  %+.3f  %5.1f   %s' % (
            kt, t['bodyKt'], t['pitch'], t['coll'], t['cyc'], t['tq'] * 100, 'yes' if t['ok'] else 'NO: ' + t['why']))
    return t


def report_parts(af, a, kt):
    rho = density(a.pa, a.fat)
    t = trim(af, kt / MPS_TO_KNOTS, a.gwt, rho, a.pa, a.cyc, a.cycLR, a.pedal, a.solve)
    vel, _ = body_state(kt / MPS_TO_KNOTS, t['pitch'])
    F, M, g, parts = af.forces(vel, t['cyc'], a.cycLR, a.pedal, t['coll'], rho, a.pa, parts=True, gwt=a.gwt)
    print('\nForces at %.0f kt trim (model space N: x right, y forward, z up):' % kt)
    for k, (f, m) in parts.items():
        print('  %-22s %+9.0f %+9.0f %+9.0f' % (k, f[0], f[1], f[2]))
    print('  %-22s %+9.0f %+9.0f %+9.0f' % ('TOTAL aero', F[0], F[1], F[2]))


def input_interp(current, previous):
    """fn_inputGetInterp - the input is the share of the travel left from the trim to the stop on its side. A
    log from Core 1.6.0 or 1.6.1 moved the control one for one."""
    target = 1.0 if current > 0.0 else -1.0 if current < 0.0 else previous
    return E.clamp(previous + (target - previous) * abs(current), -1.0, 1.0)


def replay(af, path, gwt):
    """Steady stretches of the newest flight log, re-flown at the logged state."""
    rows = [r for _, t in FL.tables(path) for r in t]
    fl = lambda r, k: float(r[k])
    seg, segs = [], []
    for i in range(1, len(rows)):
        r, p = rows[i], rows[i - 1]
        steady = (abs(fl(r, 'kts') - fl(p, 'kts')) < 0.3 and abs(fl(r, 'vsFpm')) < 150 and fl(r, 'radAltFt') > 30
                  and abs(fl(r, 'coll') - fl(p, 'coll')) < 0.003 and fl(r, 'kts') > 30)
        if steady:
            seg.append(r)
        else:
            if len(seg) >= 20:
                segs.append(seg)
            seg = []
    if len(seg) >= 20:
        segs.append(seg)
    W = gwt * E.GRAVITY
    print('%s: %d rows, %d steady stretches (>= 2 s)' % (os.path.basename(path), len(rows), len(segs)))
    print('  t        kt(body) pitch  coll   cycP   TQ%log  TQ%rig  fwd res  up res   (residual, g)')
    for s in segs:
        m = lambda k: sum(fl(r, k) for r in s) / len(s)
        pitch = m('pitch')
        vy = m('kts') / MPS_TO_KNOTS
        vz = -m('vsFpm') / 196.85 * 0.0  # level: vertical speed small, taken as zero
        vel = [0.0, vy, -vy * math.tan(math.radians(pitch))]
        down = [0.0, -_sin(pitch), -_cos(pitch)]
        #fn_inputWrite: the stick moves the control from the force trim and the FMC outputs add; the
        #aircraft adds its mixing in forces(), from the pilot's pedal, and holds each to its travel
        def ctl(stick, trim, *adds):
            return sum(input_interp(fl(r, stick), fl(r, trim)) + sum(fl(r, k) for k in adds) for r in s) / len(s)
        cycP = ctl('cyc', 'ftPitch', 'sasP', 'attP')
        cycR = ctl('cycLR', 'ftRoll', 'sasR', 'attR')
        yaw = ctl('pedal', 'ftYaw', 'sasY', 'hdgY')
        pilotPedal = ctl('pedal', 'ftYaw')
        #The air as the log has it: pressure altitude and FAT, as the environment solved them
        paFt = m('baroAltFt')
        rho = density(paFt, m('fatC'))
        F, M, g = af.forces(vel, cycP, cycR, yaw, m('coll'), rho, paFt, gwt=gwt, mixPedal=pilotPedal)
        rotorCycP = af.control_outputs(cycP, cycR, yaw, m('coll'), vel, pilotPedal)[0]
        print('  %5.1f-%5.1f %6.1f  %+5.2f  %.3f  %+.3f  %5.1f   %5.1f   %+.4f  %+.4f' % (
            fl(s[0], 't'), fl(s[-1], 't'), m('kts'), pitch, m('coll'), rotorCycP, m('tq1') * 100, g * 100,
            (F[1] + W * down[1]) / W, (F[2] + W * down[2]) / W))


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('mode', choices=['trim', 'sweep', 'replay'])
    ap.add_argument('log', nargs='?')
    ap.add_argument('--kt', type=float, default=134.0)
    ap.add_argument('--gwt', type=float, default=4923.0)
    ap.add_argument('--pa', type=float, default=0.0)
    ap.add_argument('--fat', type=float, default=15.0)
    ap.add_argument('--cyc', type=float, default=0.0, help='cyclic pitch output held')
    ap.add_argument('--cycLR', type=float, default=0.0)
    ap.add_argument('--pedal', type=float, default=0.0)
    ap.add_argument('--bc', nargs=3, type=float, default=None)
    ap.add_argument('--cg', nargs=3, type=float, default=None)
    a = ap.parse_args()
    a.solve = a.bc is not None and a.cg is not None
    af = Airframe(a.bc or (0.0, 0.0, 0.0), a.cg or (0.0, 0.0, 0.0))
    if a.mode == 'trim':
        report_trim(af, a, [a.kt])
        report_parts(af, a, a.kt)
    elif a.mode == 'sweep':
        report_trim(af, a, [20, 40, 60, 70, 80, 90, 100, 110, 120, 130, 134, 140, 150, 160])
    else:
        path = a.log or max(glob.glob(os.path.expandvars(r'%LOCALAPPDATA%\Arma 3\*.rpt')), key=os.path.getmtime)
        replay(af, path, a.gwt)
