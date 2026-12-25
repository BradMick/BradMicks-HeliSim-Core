/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_coreNetReceive

Description:
    Unpacks the owner's published state into this machine's copy of the
    aircraft, so the crew station displays it and a change of controls
    carries on from it. Runs every frame on a machine that does not own the
    aircraft; only a packet it has not applied yet is unpacked.

Parameters:
    _heli - The helicopter [Object]

Returns:
    Nothing

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_heli"];

//The frame clock stays current, so the first frame as owner is one frame long.
_heli setVariable ["bmkhs_previousTime", diag_tickTime];
//Core's rigid body stays where this machine draws the aircraft, so the first frame as owner moves it on from
//there. Its velocity, rates and whether it is flying the aircraft arrive from the owner (netState.hpp).
if (_heli getVariable "bmkhs_useCoreRigidBody") then {
    _heli setVariable ["bmkhs_rigidBodyPos", getPosWorld _heli];
    _heli setVariable ["bmkhs_rigidBodyDir", vectorDir _heli];
    _heli setVariable ["bmkhs_rigidBodyUp",  vectorUp _heli];
};

//The owner is on the DLL: this machine's reads the packet, and its variables come out as the owner's do
private _state = _heli getVariable ["bmkhs_netState", []];
if (_state isEqualType "") exitWith {
    if (_state == (_heli getVariable ["bmkhs_netPacket", ""])) exitWith {};
    _heli setVariable ["bmkhs_netPacket", _state];
    if !(_heli getVariable ["bmkhs_dllShown", false]) then {
        private _why = [_heli] call bmkhs_fnc_dllStart;
        _heli setVariable ["bmkhs_dllShown", _why == ""];
        if (_why != "" && {vehicle player == _heli}) then { systemChat ("HeliSim Core's DLL does not run here, so this aircraft's displays do not update: " + _why) };
    };
    if !(_heli getVariable "bmkhs_dllShown") exitWith {};
    (["netReceive", [_heli getVariable "bmkhs_dllId", _state]] call bmkhs_fnc_dllCall) params ["_ok", "_answer"];
    if (!_ok) exitWith {};
    (parseSimpleArray _answer) params ["_taken", "_after"];
    if (!_taken && {!(_heli getVariable ["bmkhs_dllRefused", false])}) then {
        _heli setVariable ["bmkhs_dllRefused", true];
        diag_log text "[BMKHS] A packet of this aircraft's state was not read: its owner's Core or pack is not this machine's.";
    };
    [_heli, _after] call bmkhs_fnc_dllApply;
    if (_heli getVariable "bmkhs_dllHasStabilator") then { _heli animate ["Hstab", _heli getVariable "bmkhs_stabilatorPosition"] };
};
_heli setVariable ["bmkhs_dllShown", false];

_state params [["_sent", -1], ["_values", []], ["_pids", []]];
if (_sent < 0 || {_sent == (_heli getVariable ["bmkhs_netStateApplied", -1])}) exitWith {};
_heli setVariable ["bmkhs_netStateApplied", _sent];

{ _heli setVariable [_x, _values select _forEachIndex] } forEach (_heli getVariable "bmkhs_netStateVars");

private _localPids = _heli getVariable ["bmkhs_pid_engine", []];
{
    _x params ["_integral", "_prevError"];
    private _pid = _localPids param [_forEachIndex, createHashMap];
    _pid set ["integral",  _integral];
    _pid set ["prevError", _prevError];
} forEach _pids;
