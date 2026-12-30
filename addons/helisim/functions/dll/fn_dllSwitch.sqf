/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_dllSwitch

Description:
    Puts the aircraft on the Core the bmkhs_useDll setting asks for, the SQF or the
    DLL, and carries its running state over: the engines, the rotors, the controls,
    the systems, the fuel, the holds, the wheels and the loops' memory. One this
    machine has been shown by its last owner's DLL is already in the DLL as that
    owner had it, and carries on.

Parameters:
    _heli - The helicopter [Object]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "\bmkhs_helisim\functions\rotor\rotor.hpp"
params ["_heli"];

_heli setVariable ["bmkhs_coreDllAsked", bmkhs_useDll];
private _say = {
    diag_log text ("[BMKHS] " + _this);
    if (hasInterface && {vehicle player == _heli}) then { systemChat ("HeliSim " + _this) };
};
//The loops in the DLL's order (armaCarry, fmcLoops)
private _pids = (_heli getVariable "bmkhs_pid_engine") + (["rateCommandPitch", "rateCommandRoll", "rateCommandYaw", "autoPedalHdg", "autoPedalNtt", "autoPedalAero"]
    apply { _heli getVariable ("bmkhs_pid_" + _x) });
private _fmc = _heli getVariable "bmkhs_fmc";
{
    _x params ["_feature", "_loops"];
    if (_feature in _fmc) then { { _pids pushBack ((_fmc get _feature) get _x) } forEach _loops };
} forEach [
    ["Sas",            ["pitch", "roll", "yaw"]],
    ["AttitudeHold",   ["posPitch", "posRoll", "attPitch", "attRoll", "spdPitch"]],
    ["AltitudeHold",   ["rad", "bar"]],
    ["HeadingHold",    ["hdg", "trn"]],
    ["FlightDirector", ["vs", "ias", "pitch", "roll", "yaw", "hvrPitch", "hvrRoll"]]
];
_pids append [_heli getVariable "bmkhs_pid_autoTaxi", _heli getVariable "bmkhs_pid_autoTaxiRoll"];

//To the SQF
if (!bmkhs_useDll) exitWith {
    if !(_heli getVariable ["bmkhs_coreDll", false]) exitWith {};
    _heli setVariable ["bmkhs_coreDll", false];
    //The proportional collective takes the lever afresh
    _heli setVariable ["bmkhs_propCollState", "off"];
    (["carryOut", [_heli getVariable "bmkhs_dllId"]] call bmkhs_fnc_dllCall) params ["_ok", "_answer"];
    if (!_ok) exitWith { ("Core: SQF, without the DLL's state: " + _answer) call _say; _heli setVariable ["bmkhs_rigidBodyActive", false] };
    (parseSimpleArray _answer) params ["_values", "_loops"];
    { _heli setVariable [_x, _values select _forEachIndex] } forEach bmkhs_dllCarryNames;
    {
        _x params ["_integral", "_hasError", "_error", "_hasDeriv", "_deriv"];
        private _pid = _pids select _forEachIndex;
        _pid set ["integral", _integral];
        if (_hasError) then { _pid set ["prevError", _error] } else { _pid deleteAt "prevError" };
        if (_hasDeriv) then { _pid set ["derivFilt", _deriv] } else { _pid deleteAt "derivFilt" };
    } forEach _loops;
    _heli setVariable ["bmkhs_autoPedalFeed", nil];
    //The rigid body goes on from where the DLL had it, with no force left over from the SQF's last flight
    _heli setVariable ["bmkhs_rigidBodyForceImpulse",  [0.0, 0.0, 0.0]];
    _heli setVariable ["bmkhs_rigidBodyMomentImpulse", [0.0, 0.0, 0.0]];
    //The disc settles again: where the SQF left it is old
    { _x set ["flapSettled", false] } forEach (_heli getVariable "bmkhs_simpleRotors");
    //Every component is solved again from what it now puts out: nothing it fed before the DLL had it stands
    _heli setVariable ["bmkhs_sysFeeds",          createHashMap];
    _heli setVariable ["bmkhs_sysFeedIsProducer", createHashMap];
    _heli setVariable ["bmkhs_sysWatchedLast",    createHashMap];
    {
        private _part = _x;
        _heli setVariable [(_part get "varName") + "DmgLast", -1];
        _heli setVariable [(_part get "varName") + "Awake",   true];
        { _heli setVariable ["bmkhs_sysProducerFeed_" + (_x get "circuit"), 0] } forEach (_part get "outputs");
    } forEach ((_heli getVariable "bmkhs_sysProducers") + (_heli getVariable "bmkhs_sysConverters") + (_heli getVariable "bmkhs_sysStorage"));
    "Core: SQF" call _say;
};

//To the DLL
private _why = call {
    if ((_heli getVariable "bmkhs_controlScheme") != CONVENTIONAL) exitWith { "a tandem is not in the DLL" };
    //Its last owner's DLL has kept this machine's up to date
    if (_heli getVariable ["bmkhs_dllShown", false]) exitWith { "" };
    if (isNil "bmkhs_dllCarryNames") then {
        private _carry = ["carryNames"] call bmkhs_fnc_dllCall;
        if (_carry select 0) then { bmkhs_dllCarryNames = parseSimpleArray (_carry select 1) };
    };
    if (isNil "bmkhs_dllCarryNames") exitWith { "it did not load. The RPT says why" };

    private _wrong = [_heli] call bmkhs_fnc_dllStart;
    if (_wrong != "") exitWith { _wrong };

    //Its first frame is still to come: nothing to carry, and the DLL starts it as it was placed
    if (_heli getVariable "bmkhs_engFirstFrame") exitWith { "" };

    //A word as its place in the DLL's enum
    private _place = createHashMapFromArray [["OFF", 0], ["IDLE", 1], ["STARTING", 1], ["FLY", 2], ["ON", 2], ["hdg", 0], ["ntt", 1], ["aero", 2], ["taxi", 3]];
    private _plain = { if (_this isEqualType "") then { _place get _this } else { _this } };
    private _values = bmkhs_dllCarryNames apply {
        private _v = _heli getVariable [_x, 0];
        switch (_x) do {
            //A map position in its whole meters and the rest, as fn_dllState has one
            case "bmkhs_rigidBodyPos";
            case "bmkhs_attHoldDesiredPos": { private _whole = _v apply { floor _x }; _whole + (_v vectorDiff _whole) };
            case "bmkhs_autoTaxiRegime":    { ["off", "taxi", "takeoff", "climb"] find _v };
            case "bmkhs_partsLost":         { ["stabilator", "verticalFin", "tailboom"] apply { _x in _v } };
            default { if (_v isEqualType []) then { _v apply { _x call _plain } } else { _v call _plain } };
        }
    };
    private _loops = _pids apply { [_x get "integral", "prevError" in _x, _x getOrDefault ["prevError", 0], "derivFilt" in _x, _x getOrDefault ["derivFilt", 0]] };
    (["carryIn", [_heli getVariable "bmkhs_dllId", [_values, _loops]]] call bmkhs_fnc_dllCall) params ["_carried", "_answer"];
    //Its first frame follows the SQF's last: nothing to take over from Arma (fn_dllState)
    if (_carried) then { _heli setVariable ["bmkhs_dllFrame", diag_frameNo - 1] };
    [_answer, ""] select _carried
};
if (_why != "") exitWith { ("Core stays on the SQF: " + _why + ".") call _say };

_heli setVariable ["bmkhs_dllShown", false];
_heli setVariable ["bmkhs_dllCost", [0, 0, 0]];
_heli setVariable ["bmkhs_coreDll", true];
"Core: DLL" call _say;