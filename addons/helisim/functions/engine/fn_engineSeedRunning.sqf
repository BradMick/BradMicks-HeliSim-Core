/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_engineSeedRunning

Description:
    An aircraft placed running - a mission's flying start, a sim's hot start -
    starts running, not from rest. In order, each step on the last one's result:

        wheels    sat on the ground, so on the ground or in the air is known
        controls  each at the position it declares as running; in the air the
                  parking brake is released
        engines   ON at FLY, and the drivetrain at governed speed
        systems   solved once, so the buses and the hydraulics are up
        level     in the air, the fall before Core's first frame taken out
        controls  in trim, in the air (bmkhs_fnc_trimSeedRunning)
        load      each engine settled at the torque that takes
                  (bmkhs_fnc_engineSeedLoad)

Parameters:
    _heli - The helicopter [Object]

Returns:
    Nothing

Author:
    BradMick
---------------------------------------------------------------------------- */
#include "\bmkhs_helisim\functions\engine\engine.hpp"

params ["_heli"];

//The suspension places it once, on its own first frame, which is after the engines
if ((_heli getVariable "bmkhs_numWheels") > 0 && {!(_heli getVariable "bmkhs_suspPlaced")}) then {
    _heli setVariable ["bmkhs_suspPlaced", true];
    [_heli] call bmkhs_fnc_suspensionPlace;
};

private _ctrlList = _heli getVariable "bmkhs_ctrlList";
{
    if ("running" in _x) then { [_x get "variableName", _x get "running", _heli] call bmkhs_fnc_controlSet };
} forEach _ctrlList;

//The parking brake is set on the ground, its rest, and released in the air
private _brakeControl = (_heli getVariable "bmkhs_wheelSettings") get "brakeControl";
if (_brakeControl isNotEqualTo "" && {!([_heli] call bmkhs_fnc_stateOnGround)}) then {
    private _brake    = _ctrlList select ((_heli getVariable "bmkhs_ctrlIndex") get _brakeControl);
    private _released = (_brake get "positions") findIf {(_x get "value") == 0};
    if (_released >= 0) then { [_brakeControl, _released, _heli] call bmkhs_fnc_controlSet };
};

private _engines = _heli getVariable "bmkhs_engines";
private _failed  = _heli getVariable "bmkhs_engFailed";
{
    if !(_failed select _forEachIndex) then {
        [_heli, "bmkhs_engState",           _forEachIndex, "ON",  true] call bmkhs_fnc_utilSetArrayVariable;
        [_heli, "bmkhs_engPowerLeverState", _forEachIndex, "FLY", true] call bmkhs_fnc_utilSetArrayVariable;
        [format ["eng%1PwrLvr", _forEachIndex + 1], 2, _heli] call bmkhs_fnc_controlSet;
        //Already at FLY: no light-off to take residual heat from
        [_heli, "bmkhs_engPrevLever",       _forEachIndex, "FLY"] call bmkhs_fnc_utilSetArrayVariable;
        //The freewheel gripping
        [_heli, "bmkhs_engClutch",          _forEachIndex, true] call bmkhs_fnc_utilSetArrayVariable;
        [_heli, "bmkhs_engFreewheelGrip",   _forEachIndex, 1.0] call bmkhs_fnc_utilSetArrayVariable;
        //The lever has travelled
        [_heli, "bmkhs_engLeverSched",      _forEachIndex, _x get "fuelFly"] call bmkhs_fnc_utilSetArrayVariable;
    };
} forEach _engines;

//The drivetrain at governed speed, on the shaft reference the transmission and Nr read
private _governedRpm = ((_engines select 0) get "npFly") * (_heli getVariable "bmkhs_engDesignRpm");
_heli setVariable ["bmkhs_xmsnOutputRpm", _governedRpm];
_heli setVariable ["bmkhs_rtrRpm",        _governedRpm / (_heli getVariable "bmkhs_engDesignRpm")];

//Nothing to solve without systems: the solve returns at once
[_heli, GT_SEED_SYSTEMS_SEC] call bmkhs_fnc_systemsSolve;

//Nothing held it up before Core's first frame
if !([_heli] call bmkhs_fnc_stateOnGround) then {
    (velocity _heli) params ["_velX", "_velY"];
    [_heli, [_velX, _velY, 0.0]] call bmkhs_fnc_trimSeedVelocity;
};

([_heli] call bmkhs_fnc_trimSeedRunning) params ["_torque", "_rotorTq"];
[_heli, _torque, _rotorTq] call bmkhs_fnc_engineSeedLoad;
