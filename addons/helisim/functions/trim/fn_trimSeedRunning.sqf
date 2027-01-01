/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_trimSeedRunning

Description:
    An aircraft placed running in the air starts with its controls in trim
    (bmkhs_fnc_trimSolve): the collective where it holds the aircraft up, held
    there until the pilot's collective meets it, and the cyclic and pedal
    trimmed, so a centred stick and pedals hold it. On the ground the controls
    start at rest.

    A trim that takes more than the engines' continuous torque - the first tier
    of tqLimits[] - is not flown. The airspeed is raised along the nose,
    TRIM_SEED_KTS_STEP at a time, to the first that holds the aircraft level
    inside it. With none up to TRIM_SEED_KTS_MAX it keeps its speed: the
    collective goes where the torque meets the limit, the cyclic and pedal are
    trimmed there, and the aircraft descends. Each of those, and a speed or
    altitude it cannot be trimmed at, is said.

Parameters:
    _heli - The helicopter [Object]

Returns:
    [the torque its controls take, as the running engines' share of their 100% torque; each rotor's
    demand at the engine shaft, Nm] - what bmkhs_fnc_engineSeedLoad settles the engines at [Array]

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_heli"];
#include "\bmkhs_helisim\functions\core\core.hpp"

if ([_heli] call bmkhs_fnc_stateOnGround) exitWith {
    ([_heli, [_heli getVariable "bmkhs_collectiveOutput", 0.0, 0.0, 0.0], true] call bmkhs_fnc_trimForces) params ["", "", "_torque", "_rotorTq"];
    [_torque, _rotorTq]
};

//The continuous torque limit: the engines' lowest first tier
private _key   = ["tqLimits", "tqLimitsSe"] select (_heli getVariable "bmkhs_isSingleEng");
private _limit = 1e9;
{
    private _tiers = _x get _key;
    if (_tiers isNotEqualTo []) then { _limit = _limit min ((_tiers select 0) select 0) };
} forEach (_heli getVariable "bmkhs_engines");

([_heli] call bmkhs_fnc_trimSolve) params ["_controls", "_torque", "_trimmed", "_rotorTq"];
private _placedKts = round ((_heli getVariable "bmkhs_vel3D") * MPS_TO_KNOTS);
private _altFt     = round (_heli getVariable "bmkhs_barAlt");
private _msg       = "";

//Too heavy to hold level here: the first airspeed along the nose that does
if (_torque > _limit) then {
    private _placedVel = _heli getVariable "bmkhs_velWorldSpaceNoWind";
    (vectorDir _heli) params ["_dirX", "_dirY"];
    private _nose      = vectorNormalized [_dirX, _dirY, 0.0];
    private _airspeed  = (_heli getVariable "bmkhs_velWorldSpace") vectorDotProduct _nose;
    private _kts       = ((floor ((_airspeed * MPS_TO_KNOTS) / TRIM_SEED_KTS_STEP)) max 0) * TRIM_SEED_KTS_STEP;
    private _holds     = false;
    while {!_holds && {_kts + TRIM_SEED_KTS_STEP <= TRIM_SEED_KTS_MAX}} do {
        _kts = _kts + TRIM_SEED_KTS_STEP;
        [_heli, _placedVel vectorAdd (_nose vectorMultiply ((_kts * KNOTS_TO_MPS) - _airspeed))] call bmkhs_fnc_trimSeedVelocity;
        private _raised = [_heli] call bmkhs_fnc_trimSolve;
        _holds = (_raised select 1) <= _limit && {_raised select 2};
        if (_holds) then {
            _controls = _raised select 0;
            _torque   = _raised select 1;
            _trimmed  = true;
            _rotorTq  = _raised select 3;
        };
    };
    if (_holds) then {
        _msg = format ["[BMKHS] Too heavy to hold level at %1 kt, %2 ft. Started level at %3 kt.", _placedKts, _altFt, _kts];
    } else {
        [_heli, _placedVel] call bmkhs_fnc_trimSeedVelocity;
    };
};

private _flyable = "";
if (_torque > _limit) then {
    //The collective where the torque meets the limit, the cyclic and pedal as they were
    private _low  = 0.0;
    private _high = _controls select 0;
    for "_i" from 1 to TRIM_SOLVE_BISECTIONS do {
        private _at = +_controls;
        _at set [0, 0.5 * (_low + _high)];
        if ((([_heli, _at, true] call bmkhs_fnc_trimForces) select 2) > _limit) then { _high = _at select 0 } else { _low = _at select 0 };
    };
    private _atLimit = [_heli, _low] call bmkhs_fnc_trimSolve;
    _controls = _atLimit select 0;
    _torque   = _atLimit select 1;
    _rotorTq  = _atLimit select 3;
    _flyable  = "torque at its continuous limit, descending";
} else {
    if (!_trimmed) then { _flyable = "the controls as far as they go" };
};
if (_flyable != "") then {
    _msg = format ["[BMKHS] Unable to trim at %1 kt, %2 ft. Trimmed to a flyable state: %3.", _placedKts, _altFt, _flyable];
};
if (_msg != "") then {
    diag_log text _msg;
    if (hasInterface && {vehicle player == _heli}) then { systemChat _msg };
};

_controls params ["_coll", "_trimPitch", "_trimRoll", "_trimYaw"];
//The rotors start settled at them
[_heli, _controls, true] call bmkhs_fnc_trimForces;
_heli setVariable ["bmkhs_collectiveOutput",  _coll];
_heli setVariable ["bmkhs_collectivePickup",  true];
_heli setVariable ["bmkhs_prevLagInputColl",  _coll];
_heli setVariable ["bmkhs_prevLagOutputColl", _coll];

_heli setVariable ["bmkhs_forceTrimPosPitch", _trimPitch];
_heli setVariable ["bmkhs_forceTrimPosRoll",  _trimRoll];
_heli setVariable ["bmkhs_forceTrimPosYaw",   _trimYaw];
//Auto pedal's foot on the trim
_heli setVariable ["bmkhs_autoPedalPos",  _trimYaw];
_heli setVariable ["bmkhs_autoPedalTrim", _trimYaw];
_heli setVariable ["bmkhs_autoPedalFeed", nil];

//This frame's flight: the mixing at the trim's collective, as fn_fmc sums it, and what the rotors get
([_heli, ((_coll + (_heli getVariable "bmkhs_fmcAltHoldCollOut")) max 0) min 1] call bmkhs_fnc_fmcControlMixing)
    params ["_mixPitchOut", "_mixRollOut", "_mixYawOut", "_mixCollOut"];
_heli setVariable ["bmkhs_mixPitchOut", _mixPitchOut];
_heli setVariable ["bmkhs_mixRollOut",  _mixRollOut];
_heli setVariable ["bmkhs_mixYawOut",   _mixYawOut];
_heli setVariable ["bmkhs_mixCollOut",  _mixCollOut];
[_heli, false] call bmkhs_fnc_inputToRotors;
//Mechanical controls start settled there
if (_heli getVariable ["bmkhs_mechanicalControls", false]) then {
    { _heli setVariable ["bmkhs_prevLag" + _x, _trimPitch] } forEach ["InputPitch", "OutputPitch"];
    { _heli setVariable ["bmkhs_prevLag" + _x, _trimRoll] }  forEach ["InputRoll",  "OutputRoll"];
    { _heli setVariable ["bmkhs_prevLag" + _x, _heli getVariable "bmkhs_fltCtrlYawOut"] } forEach ["InputYaw", "OutputYaw"];
};

[_torque, _rotorTq]
