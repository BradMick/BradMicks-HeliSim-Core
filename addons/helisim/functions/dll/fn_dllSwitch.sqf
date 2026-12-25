/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_dllSwitch

Description:
    Puts the aircraft on the Core the bmkhs_useDll setting asks for, the SQF or the
    DLL. A test. An aircraft with no systems, no FMC and skids flies whole on the DLL,
    and its running state goes over: the engines, the rotors, the controls, the trims
    and the loops' memory. Any other has its flight model on the DLL, the rotors, the
    fuselage and the wings (bmkhs_fnc_dllFlightModel), and nothing to carry.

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
//The loops in the DLL's order (armaCarry)
private _pids = (_heli getVariable "bmkhs_pid_engine") + (["rateCommandPitch", "rateCommandRoll", "rateCommandYaw", "autoPedalHdg", "autoPedalNtt", "autoPedalAero"]
    apply { _heli getVariable ("bmkhs_pid_" + _x) });

//To the SQF
if (!bmkhs_useDll) exitWith {
    if (_heli getVariable ["bmkhs_flightModelDll", false]) exitWith {
        _heli setVariable ["bmkhs_flightModelDll", false];
        "Core: SQF" call _say;
    };
    if !(_heli getVariable ["bmkhs_coreDll", false]) exitWith {};
    _heli setVariable ["bmkhs_coreDll", false];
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
    "Core: SQF" call _say;
};

//To the DLL
private _whole = !(_heli getVariable "bmkhs_useSystems") && {(_heli getVariable "bmkhs_numWheels") == 0} && {count (_heli getVariable "bmkhs_fmc") == 0};
private _why = call {
    if (isMultiplayer)                                   exitWith { "the test is for single player" };
    if ((_heli getVariable "bmkhs_controlScheme") != CONVENTIONAL) exitWith { "a tandem is not in the test" };
    if (bmkhs_rotorModel != 0)                           exitWith { "it has the Simple rotor only" };
    if (isNil "bmkhs_dllNames") then {
        private _names = ["names"]      call bmkhs_fnc_dllCall;
        private _carry = ["carryNames"] call bmkhs_fnc_dllCall;
        if (_names select 0) then {
            bmkhs_dllNames      = parseSimpleArray (_names select 1);
            bmkhs_dllCarryNames = parseSimpleArray (_carry select 1);
            bmkhs_dllLastId     = 0;
        } else { _names select 1 };
    };
    if (isNil "bmkhs_dllNames") exitWith { "it did not load. The RPT says why" };

    [true] call bmkhs_fnc_dllSettings;
    if (isNil {_heli getVariable "bmkhs_dllId"}) then {
        bmkhs_dllLastId = bmkhs_dllLastId + 1;
        _heli setVariable ["bmkhs_dllId", bmkhs_dllLastId];
    };
    private _id = _heli getVariable "bmkhs_dllId";
    (date call BIS_fnc_sunriseSunsetTime) params ["_sunrise", "_sunset"];
    private _declared = "class BMKHS_HeliSim {" + ([configOf _heli >> "BMKHS_HeliSim"] call bmkhs_fnc_dllConfigText) + "};";
    (["config", [_id, [_heli, isEngineOn _heli, false, false] call bmkhs_fnc_dllState, boundingCenter _heli, _sunrise, _sunset, _declared]]
        call bmkhs_fnc_dllCall) params ["_ok", "_answer"];
    if (!_ok) exitWith { _answer };
    if (!_whole) exitWith { "" };

    //Its first frame is still to come: nothing to carry, and the DLL starts it as it was placed
    if (_heli getVariable "bmkhs_engFirstFrame") exitWith { "" };

    //The engines' and auto pedal's words, as their place in the DLL's enums
    private _place = createHashMapFromArray [["OFF", 0], ["IDLE", 1], ["STARTING", 1], ["FLY", 2], ["ON", 2], ["hdg", 0], ["ntt", 1], ["aero", 2], ["taxi", 3]];
    private _plain = { if (_this isEqualType "") then { _place get _this } else { _this } };
    private _values = bmkhs_dllCarryNames apply {
        private _v = _heli getVariable [_x, 0];
        //A map position in its whole meters and the rest, as fn_dllState has one
        if (_x == "bmkhs_rigidBodyPos") then { private _whole = _v apply { floor _x }; _v = _whole + (_v vectorDiff _whole) };
        if (_v isEqualType []) then { _v apply { _x call _plain } } else { _v call _plain }
    };
    private _loops = _pids apply { [_x get "integral", "prevError" in _x, _x getOrDefault ["prevError", 0], "derivFilt" in _x, _x getOrDefault ["derivFilt", 0]] };
    (["carryIn", [_id, [_values, _loops]]] call bmkhs_fnc_dllCall) params ["_carried", "_wrong"];
    //Its first frame follows the SQF's last: nothing to take over from Arma (fn_dllState)
    if (_carried) then { _heli setVariable ["bmkhs_dllFrame", diag_frameNo - 1] };
    [_wrong, ""] select _carried
};
if (_why != "") exitWith { ("Core stays on the SQF: " + _why + ".") call _say };

_heli setVariable ["bmkhs_dllCost", [0, 0, 0]];
if (_whole) exitWith {
    _heli setVariable ["bmkhs_coreDll", true];
    "Core: DLL" call _say;
};
_heli setVariable ["bmkhs_dllHasStabilator", ((_heli getVariable "bmkhs_wings") findIf {(_x get "name") == "stabilator"}) >= 0];
_heli setVariable ["bmkhs_flightModelDll", true];
"Core: DLL, the flight model" call _say;
