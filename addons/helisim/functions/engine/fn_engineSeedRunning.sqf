/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_engineSeedRunning

Description:
    An aircraft placed running - a mission's flying start, a sim's hot start -
    starts running, not from rest. Each engine is ON at FLY, its gas generator
    at idle Ng and its power turbine at governed speed, and the drivetrain is at
    governed speed. The governor takes over from the lever's fuel on the frame,
    as it does at FLY, and the engine settles from there. TGT and oil pressure
    are the engine model's.

Parameters:
    _heli - The helicopter [Object]

Returns:
    Nothing

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_heli"];

private _engines = _heli getVariable "bmkhs_engines";
private _failed  = _heli getVariable "bmkhs_engFailed";
{
    if !(_failed select _forEachIndex) then {
        [_heli, "bmkhs_engState",           _forEachIndex, "ON",  true] call bmkhs_fnc_utilSetArrayVariable;
        [_heli, "bmkhs_engPowerLeverState", _forEachIndex, "FLY", true] call bmkhs_fnc_utilSetArrayVariable;
        [format ["eng%1PwrLvr", _forEachIndex + 1], 2, _heli] call bmkhs_fnc_controlSet;
        //Already at FLY: no light-off to take residual heat from
        [_heli, "bmkhs_engPrevLever",       _forEachIndex, "FLY"] call bmkhs_fnc_utilSetArrayVariable;
        [_heli, "bmkhs_engPctNg",           _forEachIndex, _x get "idleNg"] call bmkhs_fnc_utilSetArrayVariable;
        [_heli, "bmkhs_engNp",              _forEachIndex, 1.0] call bmkhs_fnc_utilSetArrayVariable;
        [_heli, "bmkhs_engPctNp",           _forEachIndex, _x get "npFly"] call bmkhs_fnc_utilSetArrayVariable;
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
