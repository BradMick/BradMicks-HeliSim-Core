/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_suspensionArmaWheels

Description:
    Ground taxi on Arma's wheels: the ground velocity from Core's forces
    against the wheel friction.

Parameters:
    _heli - The helicopter [Object]
    _idle - Nobody aboard and nothing running [Bool]

Returns:
    Nothing

Author:
    BradMick
---------------------------------------------------------------------------- */
#include "\bmkhs_helisim\functions\core\core.hpp"
#include "\bmkhs_helisim\functions\suspension\suspension.hpp"

params ["_heli", "_idle"];

private _deltaTime = _heli getVariable "bmkhs_deltaTime";
if (_deltaTime <= 0.0) exitWith {};

private _settings = _heli getVariable "bmkhs_wheelSettings";
//No friction declared: the ground stays Arma's
if ((_settings get "muSide") <= 0.0) exitWith {};

//Off the ground: the flight model's
if !(isTouchingGround _heli) exitWith {
    _heli setVariable ["bmkhs_wheelGroundVel",   []];
    _heli setVariable ["bmkhs_wheelWeightShare", 0.0];
};

//Idle: nothing lifts it, Arma holds it
if (_idle) exitWith {
    _heli setVariable ["bmkhs_wheelGroundVel",   []];
    _heli setVariable ["bmkhs_wheelWeightShare", 1.0];
};

private _mass = getMass _heli;
private _vel  = velocity _heli;

//The ground under the aircraft
private _pos  = getPosWorld _heli;
private _hits = lineIntersectsSurfaces [_pos, _pos vectorAdd [0.0, 0.0, -SUSP_PLACE_RANGE], _heli, objNull, true, 1, "GEOM"];
private _up   = surfaceNormal _pos;
if (_hits isNotEqualTo []) then { _up = (_hits select 0) select 1 };

//Core's forces this frame, world, N
private _force = [0.0, 0.0, 0.0];
{ _force = _force vectorAdd (_x select 1) } forEach (_heli getVariable "bmkhs_dbgForces");
_force = (_heli vectorModelToWorld _force) vectorMultiply (1.0 / _deltaTime);

//Weight on the gear, less Core's lift
private _weightIn = _mass * GRAVITY * (_up select 2);
private _load     = (_weightIn - (_force vectorDotProduct _up)) max 0.0;
_heli setVariable ["bmkhs_wheelWeightShare", (_load / (_weightIn max 1.0)) min 1.0];
//Light on the wheels: the rotor has it
if (_load <= 0.0) exitWith { _heli setVariable ["bmkhs_wheelGroundVel", []] };

//Along the ground: Core's forces and the slope
private _accel = (_force vectorMultiply (1.0 / _mass)) vectorAdd [0.0, 0.0, -GRAVITY];
_accel = _accel vectorDiff (_up vectorMultiply (_accel vectorDotProduct _up));

//Along and across the wheels
private _fwd  = vectorDir _heli;
_fwd = vectorNormalized (_fwd vectorDiff (_up vectorMultiply (_fwd vectorDotProduct _up)));
private _side = _fwd vectorCrossProduct _up;

//Touching down or blocked: start from the hull's speed
private _hull    = _vel vectorDiff (_up vectorMultiply (_vel vectorDotProduct _up));
private _gnd     = _heli getVariable "bmkhs_wheelGroundVel";
private _blocked = _gnd isEqualTo []
    || {vectorMagnitude (_hull vectorDiff (_gnd vectorAdd (_accel vectorMultiply _deltaTime))) > 2.0 * GRAVITY * _deltaTime};
if (_blocked) then { _gnd = _hull };

private _brakeCtl = _settings get "brakeControl";
private _brake    = _brakeCtl isNotEqualTo "" && {_heli getVariable format ["bmkhs_%1On", _brakeCtl]};

//Friction on one axis
private _fnc_axis = {
    params ["_dir", "_mu"];
    private _v     = (_gnd vectorDotProduct _dir) + ((_accel vectorDotProduct _dir) * _deltaTime);
    private _limit = _mu * _load * _deltaTime / _mass;
    [_v - (_limit * ([1.0, -1.0] select (_v < 0.0))), 0.0] select (abs _v <= _limit)
};
private _velRoll = [_fwd,  _settings get (["muRoll", "muBrake"] select _brake)] call _fnc_axis;
private _velSide = [_side, _settings get "muSide"] call _fnc_axis;
_gnd = (_fwd vectorMultiply _velRoll) vectorAdd (_side vectorMultiply _velSide);
_heli setVariable ["bmkhs_wheelGroundVel", _gnd];

//The height stays Arma's
_heli setVelocity (_gnd vectorAdd (_up vectorMultiply (_vel vectorDotProduct _up)));

//RPT: load kN, share, written and hull along / across m/s, push along kN
if (bmkhs_flightLog) then {
    diag_log format ["SUSP,ARMA,%1,%2,%3,%4,%5,%6,%7,%8,%9,%10,%11", time toFixed 2, _deltaTime toFixed 3, _brake, _blocked,
        (_load / 1000.0) toFixed 1, (_heli getVariable "bmkhs_wheelWeightShare") toFixed 3,
        _velRoll toFixed 3, _velSide toFixed 3, (_hull vectorDotProduct _fwd) toFixed 3, (_hull vectorDotProduct _side) toFixed 3,
        ((_force vectorDotProduct _fwd) / 1000.0) toFixed 2];
};
