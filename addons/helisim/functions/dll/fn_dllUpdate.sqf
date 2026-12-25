/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_dllUpdate

Description:
    The frame of an aircraft on Core's DLL, in the place of fn_coreUpdate's from the
    environment to the rigid body. The SQF keeps what is Arma's or not in the DLL:
    reading the controls, g-stress, fuel, mass, the engine's damage and the
    drivetrain's torque. The DLL flies the rest and this writes it to the aircraft.

Parameters:
    _heli  - The helicopter [Object]
    _marks - fn_coreUpdate's times, one added after each of its parts [Array]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "\bmkhs_helisim\functions\core\core.hpp"
params ["_heli", "_marks"];

private _deltaTime = _heli getVariable "bmkhs_deltaTime";

[_heli] call bmkhs_fnc_damageGStress;
_marks pushBack diag_tickTime;

private _piloted = [_heli] call bmkhs_fnc_inputRead;
_marks pushBack diag_tickTime;

[_heli] call bmkhs_fnc_fuelUpdate;
[_heli] call bmkhs_fnc_fuelMgmtUpdate;
[_heli] call bmkhs_fnc_massUpdate;
_marks pushBack diag_tickTime;

//Arma's engine, as fn_engineUpdate has it without systems: placed running, the editor's Hot Start, and running on when someone gets out
private _placed = false;
if (_heli getVariable "bmkhs_engFirstFrame") then {
    [_heli, "bmkhs_engFirstFrame", false] call bmkhs_fnc_utilUpdateNetworkGlobal;
    _placed = isEngineOn _heli;
};
private _engState = _heli getVariable "bmkhs_engState";
if (_heli getVariable ["bmkhs_hotStart", false]) then {
    _heli setVariable ["bmkhs_hotStart", false, true];
    if ((_engState findIf {_x != "OFF"}) < 0) then {
        _heli engineOn true;
        _placed = true;
    };
};
if (isNil {_heli getVariable "bmkhs_getOutEH"}) then {
    _heli setVariable ["bmkhs_getOutEH", _heli addEventHandler ["GetOut", {
        (_this select 0) setVariable ["bmkhs_getOutFrame", diag_frameNo];
    }]];
};
private _awake   = _placed || {isEngineOn _heli};
private _justOut = (diag_frameNo - (_heli getVariable ["bmkhs_getOutFrame", -10])) <= 1;
if (!_awake && {_justOut || {((crew _heli) findIf {alive _x}) < 0}} && {(_engState findIf {_x != "OFF"}) >= 0}) then {
    _heli engineOn true;
    _awake = true;
};
if ((_heli getVariable ["bmkhs_acBusOn", false]) isNotEqualTo _awake) then {
    { [_heli, _x, _awake] call bmkhs_fnc_utilUpdateNetworkGlobal } forEach ["bmkhs_acBusOn", "bmkhs_dcBusOn", "bmkhs_battBusOn"];
    { [_heli, _x, [0.0, 3000.0] select _awake] call bmkhs_fnc_utilUpdateNetworkGlobal } forEach ["bmkhs_priHydPsi", "bmkhs_utilHydPsi"];
};
if (_heli getVariable "bmkhs_shiftLocked") then {
    _heli setVariable ["bmkhs_shiftLocked", false];
    [_heli, "mainRotor", 0] call bmkhs_fnc_damageSet;
};
[_heli, _deltaTime] call bmkhs_fnc_engineFuelAvail;
[] call bmkhs_fnc_dllSettings;

//The frame
private _t0   = diag_tickTime;
private _args = [_heli getVariable "bmkhs_dllId", [_deltaTime, [_heli, _awake, _placed, _piloted] call bmkhs_fnc_dllState]];
private _t1   = diag_tickTime;
private _call = "bmkhs_helisim_core" callExtension ["update", _args];
private _t2   = diag_tickTime;
_heli setVariable ["bmkhs_dllFrame", diag_frameNo];

if ((_call select 1) != 0 || {(_call select 2) != 0}) exitWith {
    //Back to the SQF, from what the DLL last published. Asked again only when the setting changes
    _heli setVariable ["bmkhs_coreDll", false];
    _heli setVariable ["bmkhs_rigidBodyActive", false];
    private _msg = format ["Core: SQF. The DLL stopped: %1 (%2)", _call select 0, _call select 2];
    diag_log text ("[BMKHS] " + _msg);
    systemChat ("HeliSim " + _msg);
    for "_i" from 1 to 6 do { _marks pushBack diag_tickTime };
};

(parseSimpleArray (_call select 0)) params ["_body", "_force", "_moment", "_rainRate", "_log", "_values"];
{ _heli setVariable [_x, _values select _forEachIndex] } forEach bmkhs_dllNames;
bmkhs_envRainRate = _rainRate;
if (_log != "") then { { diag_log text _x } forEach (_log splitString endl) };
private _cost = _heli getVariable "bmkhs_dllCost";
_cost set [0, (_cost select 0) + (_t1 - _t0)];
_cost set [1, (_cost select 1) + (_t2 - _t1)];
_cost set [2, (_cost select 2) + (diag_tickTime - _t2)];
//The DLL's whole frame counts as the engines' part; the rotors, surfaces and wheels are in it
_marks pushBack diag_tickTime;

[_heli, _deltaTime] call bmkhs_fnc_engineDamage;
[_heli] call bmkhs_fnc_systemsUpdate;
_marks pushBack diag_tickTime;
for "_i" from 1 to 3 do { _marks pushBack diag_tickTime };

//To the aircraft: where Core's rigid body has it, or the frame's force for Arma's physics
if (_body isNotEqualTo []) then {
    _body params ["_posASL", "_vel", "_dir", "_up", "_angVel"];
    _heli setVelocityTransformation [_posASL, _posASL, _vel, _vel, _dir, _dir, _up, _up, 1.0];
    _heli setAngularVelocity _angVel;
} else {
    _heli addForce [_heli vectorModelToWorld _force, getCenterOfMass _heli];
    //addTorque is world space and left-handed
    _heli addTorque (_heli vectorModelToWorld (_moment vectorMultiply -1));
};
_marks pushBack diag_tickTime;

[_heli] call bmkhs_fnc_rotorEffects;
