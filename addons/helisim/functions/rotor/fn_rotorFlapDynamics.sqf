/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_rotorFlapDynamics

Description:
    The main rotor disc's two tilts, solved from the blades' lift about their
    hinges. A blade that gets more lift rises, and is highest a quarter turn
    later. What settles it is its own flapping: rising, it loses lift.

    The spinning blades resist being carried round, so the disc lags the mast
    as the aircraft pitches and rolls. That lag is the rotor's damping.

    A blade's flap angle is cone + cos psi x _flapCos + sin psi x _flapSin, psi
    its azimuth from the tail along the rotation. One step a frame, taken at the
    end of the frame, so a long one cannot overshoot.

Parameters:
    _heli, _rotorIndex
    _type        - MAIN or TAIL. A tail rotor does not flap
    _dir         - CW or CCW, from above
    _deltaTime   - s
    _numBlades   - Blades on this rotor
    _omega       - rad/s
    _bladeMass   - One blade, kg, an even bar outboard of its hinge
    _bladeLength, _bladeChord, _hinge - m
    _onStop      - The blades are on their droop stop [Bool]
    _rVec, _fVec - The hub's right and forward, model space

Returns:
    [_flapCos, deg, + tail up; _flapSin, deg, + advancing side up; their rates, rad/s;
     what the moving blades add to the pull at their hinges, cos and sin parts, N]

Author:
    BradMick
---------------------------------------------------------------------------- */
#include "\bmkhs_helisim\functions\core\core.hpp"
#include "\bmkhs_helisim\functions\rotor\rotor.hpp"
params ["_heli", "_rotorIndex", "_type", "_dir", "_deltaTime", "_numBlades", "_omega", "_bladeMass", "_bladeLength", "_bladeChord", "_hinge", "_onStop", "_rVec", "_fVec"];

if (_type == TAIL) exitWith { [0.0, 0.0, 0.0, 0.0, 0.0, 0.0] };
_deltaTime = _deltaTime max 0.001;

//On the stop, or not turning: the blades cannot flap
if (_onStop || {_omega < 1.0}) exitWith {
    [_heli, "bmkhs_rotorFlap", _rotorIndex, [0.0, 0.0, 0.0, 0.0]] call bmkhs_fnc_utilSetArrayVariable;
    [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
};

private _length     = _bladeLength - _hinge;
private _massMoment = _bladeMass * _length / 2.0;
private _inertia    = _bladeMass * _length^2 / 3.0;
//The hinge's distance from the mast makes the disc stiff to tilt, Nm per rad
private _stiffness  = _hinge * _massMoment * _omega^2;
//What a rising blade's lift loses, Nm per rad/s: lift slope 0.1 per deg, at 75% radius
private _arm        = (_bladeLength * 0.75) - _hinge;
private _damping    = 0.5 * (_heli getVariable "bmkhs_rho") * ((_omega * _bladeLength)^2 / 3.0) * _bladeLength * _bladeChord
                    * 5.73 / (_omega * _bladeLength * 0.75) * _arm^2;

((_heli getVariable "bmkhs_rotorFlap") select _rotorIndex) params ["_wasCos", "_wasSin", "_wasCosRate", "_wasSinRate"];

//The blades' lift moments last frame, fore and aft and side to side, with what their flapping had taken off put back
private _momentCos = 0.0;
private _momentSin = 0.0;
private _azimuths  = (_heli getVariable "bmkhs_rotorBladeAzimuth") select _rotorIndex;
{
    private _psi = _azimuths select _forEachIndex;
    _momentCos   = _momentCos + (_x * (cos _psi));
    _momentSin   = _momentSin + (_x * (sin _psi));
} forEach ((_heli getVariable "bmkhs_rotorFlapMoment") select _rotorIndex);
_momentCos = (_momentCos * 2.0 / _numBlades) + (_damping * (_wasCosRate + (_omega * _wasSin)));
_momentSin = (_momentSin * 2.0 / _numBlades) + (_damping * (_wasSinRate - (_omega * _wasCos)));

//The spinning blades carried round by the aircraft's turning, 1/s2. The rates are left-handed
private _angVel    = _heli getVariable "bmkhs_angVelModelSpace";
private _turnCos   = 2.0 * _omega * (_angVel vectorDotProduct _fVec) * ([-1.0, 1.0] select (_dir == CW));
private _turnSin   = 2.0 * _omega * (_angVel vectorDotProduct _rVec);
_momentCos = _momentCos + ((_inertia + (_hinge * _massMoment)) * _turnCos);
_momentSin = _momentSin + ((_inertia + (_hinge * _massMoment)) * _turnSin);

//damping x cosRate + spin x sinRate + stiffness x cos + damping x omega x sin = momentCos, and
//damping x sinRate - spin x cosRate + stiffness x sin - damping x omega x cos = momentSin, at the end of the frame
private _spin      = 2.0 * _inertia * _omega;
private _a         = _damping + (_stiffness * _deltaTime);
private _b         = _spin    + (_damping * _omega * _deltaTime);
private _restCos   = _momentCos - (_stiffness * _wasCos) - (_damping * _omega * _wasSin);
private _restSin   = _momentSin - (_stiffness * _wasSin) + (_damping * _omega * _wasCos);
private _det       = _a^2 + _b^2;
private _cosRate   = ((_a * _restCos) - (_b * _restSin)) / _det;
private _sinRate   = ((_a * _restSin) + (_b * _restCos)) / _det;
private _flapCos   = _wasCos + (_cosRate * _deltaTime);
private _flapSin   = _wasSin + (_sinRate * _deltaTime);
[_heli, "bmkhs_rotorFlap", _rotorIndex, [_flapCos, _flapSin, _cosRate, _sinRate]] call bmkhs_fnc_utilSetArrayVariable;

//The pull at the hinge is the lift less what moves the blade itself
private _hingeMass = _massMoment + (_hinge * _bladeMass);
private _pullCos   = (_hingeMass * _turnCos) - (_massMoment * ((2.0 * _omega * _sinRate) - (_omega^2 * _flapCos)));
private _pullSin   = (_hingeMass * _turnSin) + (_massMoment * ((2.0 * _omega * _cosRate) + (_omega^2 * _flapSin)));

[deg _flapCos, deg _flapSin, _cosRate, _sinRate, _pullCos, _pullSin]
