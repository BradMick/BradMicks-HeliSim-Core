/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_dllUpdate

Description:
    The frame of an aircraft on Core's DLL, in the place of fn_coreUpdate's from the
    environment to the rigid body. The DLL flies all of it. The SQF does what only it
    can: reads the player's controls, looks for the ground under the wheels, tells
    the DLL what Arma or a pack has changed, and writes the answer to the aircraft.

Parameters:
    _heli  - The helicopter [Object]
    _marks - fn_coreUpdate's times, one added after each of its parts [Array]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "\bmkhs_helisim\functions\core\core.hpp"
#include "\bmkhs_helisim\functions\suspension\suspension.hpp"
params ["_heli", "_marks"];

private _deltaTime  = _heli getVariable "bmkhs_deltaTime";
private _useSystems = _heli getVariable "bmkhs_useSystems";
_marks pushBack diag_tickTime;

private _piloted = [_heli] call bmkhs_fnc_inputRead;
_marks pushBack diag_tickTime;

[] call bmkhs_fnc_dllSettings;
[_heli] call bmkhs_fnc_dllTell;
_marks pushBack diag_tickTime;

//Arma's engine, as fn_engineUpdate has it: placed running, the editor's Hot Start, and, without systems, running on when
//someone gets out
private _placed = false;
private _kept   = false;
if (_heli getVariable "bmkhs_engFirstFrame") then {
    _placed = isEngineOn _heli;
    //On the ground only Hot Start starts it running, whatever Arma has its engine at
    if (_placed && {isTouchingGround _heli || {((getPos _heli) select 2) < 0.15}}) then {
        _heli engineOn false;
        _placed = false;
        _kept   = true;
    };
};
private _allOff = ((_heli getVariable "bmkhs_engState") findIf {_x != "OFF"}) < 0;
private _ticked = _heli getVariable ["bmkhs_hotStart", false];
if (_ticked) then {
    _heli setVariable ["bmkhs_hotStart", false, true];
    if (_allOff) then {
        _heli engineOn true;
        _placed = true;
    };
};
if (_placed) then { [_heli, _ticked] call bmkhs_fnc_engineSayRunning };
private _awake = _placed || {!_kept && {isEngineOn _heli}};
if (!_useSystems) then {
    if (isNil {_heli getVariable "bmkhs_getOutEH"}) then {
        _heli setVariable ["bmkhs_getOutEH", _heli addEventHandler ["GetOut", {
            (_this select 0) setVariable ["bmkhs_getOutFrame", diag_frameNo];
        }]];
    };
    private _justOut = (diag_frameNo - (_heli getVariable ["bmkhs_getOutFrame", -10])) <= 1;
    if (!_awake && {_justOut || {((crew _heli) findIf {alive _x}) < 0}} && {!_allOff}) then {
        _heli engineOn true;
        _awake = true;
    };
};

//The wheels: sat on the ground once, then what is under each
private _wheels = _heli getVariable "bmkhs_wheels";
private _sat    = false;
private _ground = [];
if (_wheels isNotEqualTo []) then {
    if (!(_heli getVariable "bmkhs_suspPlaced") && {_deltaTime > 0.0}) then {
        _heli setVariable ["bmkhs_suspPlaced", true];
        [_heli] call bmkhs_fnc_suspensionPlace;
        _sat = (_heli getVariable "bmkhs_suspHeldPose") isNotEqualTo [];
        _heli setVariable ["bmkhs_suspHeldPose", []];
    };
    //Clear of the ground by more than any wheel reaches, none has any
    if (((getPos _heli) select 2) < 10.0) then {
        //Where Core has the model center - Arma's step has moved it since Core wrote it
        private _moved = [[0.0, 0.0, 0.0], (_heli getVariable "bmkhs_rigidBodyPos") vectorDiff (getPosWorld _heli)] select (_heli getVariable "bmkhs_rigidBodyActive");
        private _under = [];
        {
            private _bottom = (_heli modelToWorldWorld ((_x get "position") vectorAdd [0.0, 0.0, -(_x get "radius")])) vectorAdd _moved;
            private _hits   = lineIntersectsSurfaces [_bottom vectorAdd [0.0, 0.0, SUSP_RAY_ABOVE], _bottom vectorAdd [0.0, 0.0, -(_x get "sag")], _heli, objNull, true, 1, "GEOM"];
            if (_hits isEqualTo []) then {
                _ground append [false, 0];
                _under pushBack [objNull, objNull];
            } else {
                _ground append [true, _hits select 0 select 0 select 2];
                _under pushBack [_hits select 0 select 2, _hits select 0 select 3];
            };
        } forEach _wheels;
        //What each stands on, for the contacts (bmkhs_fnc_rigidBodyContact)
        _heli setVariable ["bmkhs_wheelGround", _under];
    };
};

//The frame
private _t0   = diag_tickTime;
private _args = [_heli getVariable "bmkhs_dllId", [_deltaTime, [_heli, _awake, _placed, _piloted, _sat, _ground] call bmkhs_fnc_dllState]];
private _t1   = diag_tickTime;
private _call = "bmkhs_helisim_core" callExtension ["update", _args];
private _t2   = diag_tickTime;
_heli setVariable ["bmkhs_dllFrame", diag_frameNo];

if ((_call select 1) != 0 || {(_call select 2) != 0}) exitWith {
    //Back to the SQF, from what the DLL last published. Asked again only when the setting changes
    _heli setVariable ["bmkhs_coreDll", false];
    _heli setVariable ["bmkhs_rigidBodyActive", false];
    _heli setVariable ["bmkhs_propCollState",   "off"];
    private _msg = format ["Core: SQF. The DLL stopped: %1 (%2)", _call select 0, _call select 2];
    diag_log text ("[BMKHS] " + _msg);
    systemChat ("HeliSim " + _msg);
    for "_i" from 1 to 6 do { _marks pushBack diag_tickTime };
};

(parseSimpleArray (_call select 0)) params ["_body", "_force", "_moment", "_rainRate", "_log", "_held", "_weight", "_fuel", "_animations", "_after"];
[_heli, _after] call bmkhs_fnc_dllApply;
_heli setVariable ["bmkhs_rigidBodyMoved", false];
//The DLL works a long frame in steps, as fn_coreUpdate does: the time of one
_heli setVariable ["bmkhs_deltaTime", _deltaTime / (_heli getVariable "bmkhs_frameSteps")];
bmkhs_envRainRate = _rainRate;
if (_log != "") then { { diag_log text _x } forEach (_log splitString endl) };
private _cost = _heli getVariable "bmkhs_dllCost";
_cost set [0, (_cost select 0) + (_t1 - _t0)];
_cost set [1, (_cost select 1) + (_t2 - _t1)];
_cost set [2, (_cost select 2) + (diag_tickTime - _t2)];
//The DLL's whole frame counts as the engines' part; the systems, rotors, surfaces and wheels are in it
for "_i" from 1 to 5 do { _marks pushBack diag_tickTime };

//To the aircraft: its weight and fuel, then where Core's rigid body has it, or the frame's force for Arma's physics
if (_weight isNotEqualTo []) then {
    _heli setCenterOfMass (_weight select 1);
    _heli setMass (_weight select 0);
};
if (_fuel >= 0) then { _heli setFuel _fuel };
if (_body isNotEqualTo []) then {
    _body params ["_posASL", "_vel", "_dir", "_up", "_angVel"];
    _heli setVelocityTransformation [_posASL, _posASL, _vel, _vel, _dir, _dir, _up, _up, 1.0];
    _heli setAngularVelocity _angVel;
} else {
    _heli addForce [_heli vectorModelToWorld _force, getCenterOfMass _heli];
    //addTorque is world space and left-handed
    _heli addTorque (_heli vectorModelToWorld (_moment vectorMultiply -1));
};
//Held where it stands, or stopped, by its wheels
if (_held isNotEqualTo []) then {
    if (count _held == 3) then {
        _heli setPosWorld (_held select 0);
        _heli setVectorDirAndUp [_held select 1, _held select 2];
    };
    _heli setVelocity [0.0, 0.0, 0.0];
    _heli setAngularVelocity [0.0, 0.0, 0.0];
};
//The gear and the stabilator
{
    _x params ["_stroke", "_swivel"];
    private _wheel = _wheels select _forEachIndex;
    if (_stroke >= 0.0 && {(_wheel get "compressionSource") != ""}) then { _heli animateSource [_wheel get "compressionSource", _stroke, true] };
    if ((_wheel get "animationSource") != "") then { _heli animateSource [_wheel get "animationSource", _swivel, true] };
} forEach _animations;
if (_heli getVariable "bmkhs_dllHasStabilator") then { _heli animate ["Hstab", _heli getVariable "bmkhs_stabilatorPosition"] };
_marks pushBack diag_tickTime;

[_heli] call bmkhs_fnc_rotorEffects;