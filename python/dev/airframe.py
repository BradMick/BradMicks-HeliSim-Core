"""The whole airframe's aerodynamic forces, outside Arma - the virtual wind tunnel. A 1:1 port of
fn_coreUpdateFlightModel's force path: every rotor (rotor.py), the fuselage (fn_fuselageFront, fn_fuselageTop, fn_fuselageSide) and every wing (fn_wing),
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
import rotor as R  # noqa: E402
import flightlog as FL  # noqa: E402

_add, _sub, _mul, _dot, _cross = FO._add, FO._sub, FO._mul, FO._dot, FO._cross
_sin, _cos = FO._sin, FO._cos
MPS_TO_KNOTS = 1.94384
KNOTS_TO_MPS = 0.51444
FT = E.FEET_TO_METERS
VEL_2D_MAX = 180.0 * KNOTS_TO_MPS  # fn_stateVelocities - the pitot reads 0 to 180 kt


def _norm(v):
    m = math.sqrt(_dot(v, v))
    return [0.0, 0.0, 0.0] if m == 0.0 else _mul(v, 1.0 / m)


def _mag(v): return math.sqrt(_dot(v, v))


# ---------------------------------------------------------------------------------------------
# Config - the pack's own files, read the way fn_*Variables reads them
# ---------------------------------------------------------------------------------------------

def _load(name):
    return E.parse_hpp(E.AH64_CONFIG + '\\' + name)


AIRFOILS = {a['name']: a['table'] for a in _load('helisim_airfoils.hpp')['Airfoils'].values()}
_FUS = _load('helisim_fuselage.hpp')
_WINGS = _load('helisim_wings.hpp')


def wake_grids(c):
    """A surface's rotorWake cut in two, the shares aft and down, by skew and tilt. None for one that declares none."""
    table = c.get('rotorWake')
    if not table:
        return [None, None]
    n = len(table[0]) - 1
    return [E.math_build_interp_grid([table[0]] + [[r[0]] + r[1 + k * n:1 + (k + 1) * n] for r in table[1:]]) for k in (1, 0)]


def rotor_wake(s, vel, rotor):
    """fn_rotorWakeSolver: the air the BET main rotor's wake adds at a surface, None for no rotor."""
    if rotor is None or not any(s['rotorWake']):
        return [0.0, 0.0, 0.0]
    vi, skew, tilt = rotor.wake(vel)
    return [0.0] + [-vi * E.math_linear_interp_2d(grid, skew, tilt) if grid else 0.0 for grid in s['rotorWake']]


def fuselage_sets(bc):
    """fn_fuselageVariables - panel sets by name, panels less boundingCenter, each one group element."""
    out = {}
    n, cp = int(_FUS['numElements']), _FUS['chordLinePos']
    for p in _FUS['FuselagePanels'].values():
        panels = [[_sub(v, bc) for v in q] for q in p['panels']]
        facing = p['facing'].lower()
        out[p['name']] = dict(facing=facing, coefTable=p.get('coefTable', []),
                              dragCoefTable=p.get('dragCoefTable', []), rotorWake=wake_grids(p), numElements=n, chordLinePos=cp,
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
                        rotorWake=wake_grids(w),
                        dynPressureRatio=float(w.get('dynPressureRatio', 1.0)),
                        heliSimStabTable=stabilator_grid(w) if w.get('name') == 'stabilator' else [],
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
    way the surface faces."""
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


def fuselage_panels(s, vel, rho, com, angVel=(0.0, 0.0, 0.0), downwash=(0.0, 0.0, 0.0)):
    """fn_fuselageTop, fn_fuselageSide - the set's coefTable."""
    return aero_surface_add_force(s['elements'], s['coefTable'], vel, rho, com, angVel, downwash)


# ---------------------------------------------------------------------------------------------
# fn_wing
# ---------------------------------------------------------------------------------------------


def stabilator_grid(w):
    """fn_wingVariables' heliSimStabTable - its header row's kt held in m/s."""
    table = w['heliSimStabTable']
    return E.math_build_interp_grid([[c * KNOTS_TO_MPS if isinstance(c, (int, float)) else c for c in table[0]]] + table[1:])


def stabilator_theta(w, vel, coll):
    """fn_wing's stabilator incidence (deg), settled."""
    vel2D = E.clamp(vel[1], 0.0, 180.0 * KNOTS_TO_MPS)  #fn_stateVelocities
    return E.math_linear_interp_2d(w['heliSimStabTable'], coll, vel2D)


def wing(w, vel, rho, com, coll, angVel=(0.0, 0.0, 0.0), rotor=None):
    """rotor is the BET main rotor whose wake reaches the surface, None for none."""
    elements = w['elements']
    if w['name'] == 'stabilator':
        stabTheta = stabilator_theta(w, vel, coll)
        #Trailing edges rotate about the leading edge
        panels = [[A, B, _sub(B, FO.math_vector_rotate_around_axis(_sub(B, C), [1.0, 0.0, 0.0], stabTheta)),
                   _sub(A, FO.math_vector_rotate_around_axis(_sub(A, D), [1.0, 0.0, 0.0], stabTheta))]
                  for A, B, C, D in w['panels']]
        elements = [aero_surface_group(aero_surface(panels, w['facing'], w['numElements'], w['chordLinePos']))]
    return aero_surface_add_force(elements, w['airfoilTable'], vel, rho, com, angVel, rotor_wake(w, vel, rotor), w['dynPressureRatio'])


# ---------------------------------------------------------------------------------------------
# The aircraft
# ---------------------------------------------------------------------------------------------

class Airframe:
    def __init__(self, bc=(0.0, 0.0, 0.0), cg=(0.0, 0.0, 0.0)):
        self.bc, self.cg = list(bc), list(cg)
        self.fus = fuselage_sets(self.bc)
        self.wings = wings(self.bc)
        e = E.CFG['Engines']['Engine01']
        self.rpm = e['designRpm'] * e['npFly']
        self.designRpm = e['designRpm']
        self.refTq = (e['powerKw'] * 1000) / (e['designRpm'] * e['npFly'] * 0.10472)
        self.numEngines = E.num_engines(E.CFG)
        self.mixes = FO.control_mixes()
        self.hubHeight = None  # the main hub's height over the ground, m; None out of ground effect
        if not R.declared(E.CFG):
            raise SystemExit('helisim_rotor.hpp does not declare all the rotors need')
        self.bet = [R.Rotor(E.CFG, i, AIRFOILS) for i in range(int(E.CFG['numRotors']))]
        for r in self.bet:
            r.finArea = sum(w['elements'][0][1] for w in self.wings if r.type == R.TAIL and w['name'].lower().startswith('verticalfin'))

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
        #Core holds the pedals to their stops. The cyclic goes past them: a full input is a full 1 from any trim
        return pitch, roll, E.clamp(yaw, -1.0, 1.0), rotorColl

    def tail_command(self, pedal, coll, vel):
        """The yaw the tail rotor gets for a pilot's pedal, no SAS or hold in it: the pedal and the mixing."""
        return self.control_outputs(0.0, 0.0, pedal, coll, vel)[2]

    def forces(self, vel, pitch, roll, yaw, coll, rho, paFt, parts=False, gwt=None, angVel=(0.0, 0.0, 0.0),
               mixPedal=None, mix=True, dt=None):
        """Sum of every aerodynamic force and moment about the CoM, model space, and the gauge
        torque per engine (fraction). parts returns each contributor too. The controls are before
        the mixing; mixPedal and mix as control_outputs(). dt moves the main rotor's disc on one frame; without it the disc has settled."""
        out = {}
        tq = 0.0
        #The rotors take the mixed controls; the wings the pilot's collective, as fn_wing reads it
        pitch, roll, yaw, rotorColl = self.control_outputs(pitch, roll, yaw, coll, vel, mixPedal, mix)
        for r in self.bet:
            flown = ((pitch, roll, yaw, rotorColl), vel, angVel, rho, self.rpm, self.cg, coll)
            f, m, _, torque = r.settled(*flown, self.hubHeight) if dt is None else r.step(*flown, dt, self.hubHeight)
            out[('tail' if r.type == R.TAIL else 'main') + ' rotor'] = (f, m)
            tq += torque / r.gearRatio
        wakeOf = next((r for r in self.bet if r.type == R.MAIN), None)
        out['fuse front'] = fuselage_front(self.fus['fuselageFront'], vel, rho, paFt, self.cg, angVel)
        out['fuse top'] = fuselage_panels(self.fus['fuselageTop'], vel, rho, self.cg, angVel, rotor_wake(self.fus['fuselageTop'], vel, wakeOf))
        out['fuse side'] = fuselage_panels(self.fus['fuselageSide'], vel, rho, self.cg, angVel)
        for w in self.wings:
            out[w['name']] = wing(w, vel, rho, self.cg, coll, angVel, wakeOf)
        F, M = [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
        for f, m in out.values():
            F, M = _add(F, f), _add(M, m)
        #The drivetrain's constant drag rides on the rotors' at the gauge.
        gauge = drivetrain(tq / (self.numEngines * self.refTq))
        return (F, M, gauge, out) if parts else (F, M, gauge)


def drivetrain(share):
    """fn_transmissionLoss - the gauge's torque for what the rotors ask, both shares of the engines' 100%."""
    return share + max(share, 0.0) * float(E.CFG.get('drivetrainLoss', 0.0)) + float(E.CFG.get('drivetrainDrag', 0.0))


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


def input_cyclic(current, trim):
    """fn_inputCyclic - the stick off its trim, added to it."""
    return E.clamp(trim + E.clamp(current, -1.0, 1.0), -1.0, 1.0)


def input_interp(current, trim):
    """fn_inputFromTrim - the pedals: the input is the share of the travel from the trim to the stop on its side."""
    share = E.clamp(current, -1.0, 1.0)
    return E.clamp(trim + ((-1.0 if share < 0.0 else 1.0) - trim) * abs(share), -1.0, 1.0)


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
            put = input_interp if stick == 'pedal' else input_cyclic
            return sum(put(fl(r, stick), fl(r, trim)) + sum(fl(r, k) for k in adds) for r in s) / len(s)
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
