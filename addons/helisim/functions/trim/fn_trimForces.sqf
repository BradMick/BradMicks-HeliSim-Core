/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_trimForces

Description:
    One run of the flight model at a trim's controls, for the trim solve: the
    collective, and the cyclic and pedal trim with the stick and pedals centred
    on it. Its forces are tallied, not applied (bmkhs_trimSolving), and what the
    run and the controls change is put back, so the aircraft is left as it was -
    but for the stabilator, which stays where its schedule has it at these
    controls (bmkhs_fnc_wing). The torque is the rotors' demand, unfiltered, and the drivetrain's drag, as
    the transmission sums them, over the running engines' 100% torque.

Parameters:
    _heli     - The helicopter [Object]
    _controls - [collective, cyclic pitch trim, cyclic roll trim, pedal trim] [Array]

Returns:
    [force impulse, its moment about the center of mass - both model space, torque, each rotor's
    demand at the engine shaft, Nm] [Array]

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_heli", "_controls"];

_controls params ["_coll", "_trimPitch", "_trimRoll", "_trimYaw"];

//What the run and the controls write, to put back
private _kept = [
    "bmkhs_rtrAzimuth", "bmkhs_rtrImbalance", "bmkhs_rtrThrust", "bmkhs_reqEngTorque", "bmkhs_reqEngTorqueInstant",
    "bmkhs_dbgForces",
    "bmkhs_collectiveOutput", "bmkhs_forceTrimPosPitch", "bmkhs_forceTrimPosRoll", "bmkhs_forceTrimPosYaw",
    "bmkhs_cyclicFwdAft", "bmkhs_cyclicLeftRight", "bmkhs_pedalLeftRight",
    "bmkhs_mixPitchOut", "bmkhs_mixRollOut", "bmkhs_mixYawOut", "bmkhs_mixCollOut",
    "bmkhs_fltCtrlPitchOut", "bmkhs_fltCtrlRollOut", "bmkhs_fltCtrlYawOut", "bmkhs_fltCtrlCollOut"
] apply {
    private _value = _heli getVariable _x;
    [_x, if (isNil "_value") then { nil } else { +_value }]
};
private _rotors = _heli getVariable "bmkhs_simpleRotors";
private _lct    = _rotors apply { if ("lctPos" in _x) then { [_x get "lctPos"] } else { [] } };

_heli setVariable ["bmkhs_collectiveOutput",  _coll];
_heli setVariable ["bmkhs_forceTrimPosPitch", _trimPitch];
_heli setVariable ["bmkhs_forceTrimPosRoll",  _trimRoll];
_heli setVariable ["bmkhs_forceTrimPosYaw",   _trimYaw];
_heli setVariable ["bmkhs_cyclicFwdAft",      0.0];
_heli setVariable ["bmkhs_cyclicLeftRight",   0.0];
_heli setVariable ["bmkhs_pedalLeftRight",    0.0];
//The mixing at this collective, as fn_fmc sums it
([_heli, ((_coll + (_heli getVariable "bmkhs_fmcAltHoldCollOut")) max 0) min 1] call bmkhs_fnc_fmcControlMixing)
    params ["_mixPitchOut", "_mixRollOut", "_mixYawOut", "_mixCollOut"];
_heli setVariable ["bmkhs_mixPitchOut", _mixPitchOut];
_heli setVariable ["bmkhs_mixRollOut",  _mixRollOut];
_heli setVariable ["bmkhs_mixYawOut",   _mixYawOut];
_heli setVariable ["bmkhs_mixCollOut",  _mixCollOut];
[_heli, false] call bmkhs_fnc_inputToRotors;

_heli setVariable ["bmkhs_trimSolveForce",  [0.0, 0.0, 0.0]];
_heli setVariable ["bmkhs_trimSolveMoment", [0.0, 0.0, 0.0]];
_heli setVariable ["bmkhs_trimSolving",     true];
[_heli] call bmkhs_fnc_coreUpdateFlightModel;
_heli setVariable ["bmkhs_trimSolving",     false];

private _rotorTq = +(_heli getVariable "bmkhs_reqEngTorqueInstant");
private _demand  = 0.0;
{ _demand = _demand + _x } forEach _rotorTq;
private _refTq  = 0.0;
private _failed = _heli getVariable "bmkhs_engFailed";
{
    _demand = _demand + ((_x get "refTq") * (_heli getVariable ["bmkhs_drivetrainDrag", 0.0]));
    if !(_failed select _forEachIndex) then { _refTq = _refTq + (_x get "refTq") };
} forEach (_heli getVariable "bmkhs_engines");
private _torque = if (_refTq > 0.0) then { _demand / _refTq } else { 0.0 };

{ _heli setVariable _x } forEach _kept;
{
    if (_x isEqualTo []) then { (_rotors select _forEachIndex) deleteAt "lctPos" } else { (_rotors select _forEachIndex) set ["lctPos", _x select 0] };
} forEach _lct;

[_heli getVariable "bmkhs_trimSolveForce", _heli getVariable "bmkhs_trimSolveMoment", _torque, _rotorTq]
