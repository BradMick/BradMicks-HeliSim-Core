/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_rotorConeDynamics

Description:
    The main rotor's coning: how far its blades rise together about their
    hinges. Their average lift lifts them, their weight pulls them down and
    their spin pulls them straight. Stopped, or too slow to be carried, they
    rest on the droop stop; they come off it and stiffen as the rotor speeds up.

    One step a frame, taken at the end of the frame, so a long one cannot
    overshoot. A rising blade loses lift, which is what settles it.

Parameters:
    _heli, _rotorIndex
    _type         - MAIN or TAIL. A tail rotor does not cone
    _deltaTime    - s
    _numBlades    - Blades on this rotor
    _omega        - rad/s
    _bladeMass    - One blade, kg, an even bar outboard of its hinge
    _bladeLength, _bladeChord, _hinge - m
    _droopAngle   - The droop stop below flat, deg

Returns:
    [cone, deg, + up; its rate, rad/s]

Author:
    BradMick
---------------------------------------------------------------------------- */
#include "\bmkhs_helisim\functions\core\core.hpp"
#include "\bmkhs_helisim\functions\rotor\rotor.hpp"
params ["_heli", "_rotorIndex", "_type", "_deltaTime", "_numBlades", "_omega", "_bladeMass", "_bladeLength", "_bladeChord", "_hinge", "_droopAngle"];

if (_type == TAIL) exitWith { [0.0, 0.0] };
_deltaTime = _deltaTime max 0.001;

private _length      = _bladeLength - _hinge;
private _massMoment  = _bladeMass * _length / 2.0;
private _inertia     = _bladeMass * _length^2 / 3.0;
//The spin's pull, Nm per rad of cone
private _stiffness   = (_inertia + (_hinge * _massMoment)) * _omega^2;
//What a rising blade's lift loses, Nm per rad/s: lift slope 0.1 per deg, at 75% radius
private _arm         = (_bladeLength * 0.75) - _hinge;
private _damping     = 0.5 * (_heli getVariable "bmkhs_rho") * ((_omega * _bladeLength)^2 / 3.0) * _bladeLength * _bladeChord
                     * 5.73 / ((_omega * _bladeLength * 0.75) max 1.0) * _arm^2;

//The blades' average lift moment about the hinge last frame, with what their rate had taken off it put back
private _wasCone     = rad ((_heli getVariable "bmkhs_rotorCone")     select _rotorIndex);
private _wasRate     =      (_heli getVariable "bmkhs_rotorConeRate") select _rotorIndex;
private _liftMoment  = 0.0;
{ _liftMoment = _liftMoment + _x } forEach ((_heli getVariable "bmkhs_rotorFlapMoment") select _rotorIndex);
_liftMoment          = (_liftMoment / _numBlades) + (_damping * _wasRate);

//damping x rate + stiffness x cone = lift - weight
private _stop        = -(rad _droopAngle);
private _hold        = (_damping / _deltaTime) + _stiffness;
private _cone        = if (_hold > 1.0) then { (((_damping / _deltaTime) * _wasCone) + _liftMoment - (_massMoment * GRAVITY)) / _hold } else { _stop };
_cone                = _cone max _stop;
private _rate        = (_cone - _wasCone) / _deltaTime;

[_heli, "bmkhs_rotorCone",     _rotorIndex, deg _cone] call bmkhs_fnc_utilSetArrayVariable;
[_heli, "bmkhs_rotorConeRate", _rotorIndex, _rate]     call bmkhs_fnc_utilSetArrayVariable;

[deg _cone, _rate]
