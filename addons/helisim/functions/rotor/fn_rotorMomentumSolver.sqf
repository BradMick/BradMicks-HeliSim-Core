/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_rotorMomentumSolver

Description:
    What a blade's own momentum adds to its torque about the mast. A blade that
    moves away from flat turns nearer the mast and pushes the rotor round; one
    that moves back to flat holds it back:
        N = -2 B flapRate (omega * flapAngle + the aircraft's turning along the blade)
    The first part is Bramwell's Helicopter Dynamics, section 1.3, p. 8. The
    second is from the same equations with the hub turning. He leaves it out as
    small; it is not when the aircraft rolls or pitches fast.

    The mean of it round the disc, the same for every blade: a tilted disc held
    steady gives no torque, and no force across the mast.

Parameters:
    _heli
    _type               - MAIN or TAIL. A tail rotor does not flap
    _dir                - CW or CCW, from above
    _omega              - rad/s
    _bladeMass          - One blade, kg, an even bar outboard of its hinge
    _bladeLength, _hinge - m
    _cone, _coneRate    - deg, rad/s (bmkhs_fnc_rotorConeDynamics)
    _flapCos, _flapSin  - The disc's tilt, deg (bmkhs_fnc_rotorFlapDynamics)
    _cosRate, _sinRate  - Their rates, rad/s
    _rVec, _fVec        - The hub's right and forward, model space

Returns:
    Each blade's, Nm, + against the rotation [Number]

Author:
    BradMick
---------------------------------------------------------------------------- */
#include "\bmkhs_helisim\functions\rotor\rotor.hpp"
params ["_heli", "_type", "_dir", "_omega", "_bladeMass", "_bladeLength", "_hinge", "_cone", "_coneRate", "_flapCos", "_flapSin", "_cosRate", "_sinRate", "_rVec", "_fVec"];

if (_type == TAIL) exitWith { 0.0 };

private _length    = _bladeLength - _hinge;
private _inertia   = _bladeMass * _length * ((_length / 3.0) + (_hinge / 2.0));
private _tiltCos   = rad _flapCos;
private _tiltSin   = rad _flapSin;
//The aircraft's turning about the hub's right and forward, rad/s. The rates are left-handed
private _angVel    = _heli getVariable "bmkhs_angVelModelSpace";
private _turnRight = -(_angVel vectorDotProduct _rVec);
private _turnFwd   = (_angVel vectorDotProduct _fVec) * ([-1.0, 1.0] select (_dir == CW));

private _flapping  = _omega * ((2.0 * (rad _cone) * _coneRate) + (_tiltCos * _cosRate) + (_tiltSin * _sinRate));
private _turning   = (_turnRight * ((_omega * _tiltCos) - _sinRate)) + (_turnFwd * ((_omega * _tiltSin) + _cosRate));

_inertia * (_turning - _flapping)
