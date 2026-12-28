/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_dllStart

Description:
    Gives Core's DLL an aircraft: what its pack declares, the state it stands in,
    and what has already been written on it. On the machine that flies it, and on
    every other that shows it in a multiplayer game.

Parameters:
    _heli - The helicopter [Object]

Returns:
    Empty, or why it could not [String]
---------------------------------------------------------------------------- */
params ["_heli"];

[true] call bmkhs_fnc_dllSettings;
if (isNil {_heli getVariable "bmkhs_dllId"}) then {
    bmkhs_dllLastId = (missionNamespace getVariable ["bmkhs_dllLastId", 0]) + 1;
    _heli setVariable ["bmkhs_dllId", bmkhs_dllLastId];
};
private _id = _heli getVariable "bmkhs_dllId";
//The DLL may still have the last mission's aircraft under this number
["new", [_id]] call bmkhs_fnc_dllCall;

//Told ahead of its declarations: a tank is fitted before the fuel is shared out
_heli setVariable ["bmkhs_dllNames",   []];
_heli setVariable ["bmkhs_dllWatched", createHashMap];
[_heli, true] call bmkhs_fnc_dllTell;
private _fitted = [];
{
    private _v = _heli getVariable ((_x get "varName") + "Installed");
    if (!isNil "_v") then { _fitted pushBack [(_x get "varName") + "Installed", _v] };
} forEach (_heli getVariable "bmkhs_fuelTanks");
["vars", [_id, _fitted]] call bmkhs_fnc_dllCall;

(date call BIS_fnc_sunriseSunsetTime) params ["_sunrise", "_sunset"];
private _damagePoints = [];
{ _damagePoints pushBack [_x, _y apply { toLower _x }] } forEach (_heli getVariable "bmkhs_damagePoints");
private _declared = "class BMKHS_HeliSim {" + ([configOf _heli >> "BMKHS_HeliSim"] call bmkhs_fnc_dllConfigText) + "};";
(["config", [_id, [_heli, isEngineOn _heli, false, false] call bmkhs_fnc_dllState, boundingCenter _heli, _sunrise, _sunset, _damagePoints, _declared]]
    call bmkhs_fnc_dllCall) params ["_ok", "_answer"];
if (!_ok) exitWith { _answer };

//Its variables, and what is already written on the aircraft for each a pack may write
[_heli] call bmkhs_fnc_dllNames;
private _watched = _heli getVariable "bmkhs_dllWatched";
private _written = [];
{
    _x params ["_name", "_kind"];
    if (_kind != 1) then { continue };
    private _v = _heli getVariable _name;
    if (isNil "_v") then { continue };
    _watched set [_name, _v];
    _written pushBack [_name, _v];
} forEach (_heli getVariable "bmkhs_dllNames");
["vars", [_id, _written]] call bmkhs_fnc_dllCall;

_heli setVariable ["bmkhs_dllHasStabilator", ((_heli getVariable "bmkhs_wings") findIf {(_x get "name") == "stabilator"}) >= 0];
_heli setVariable ["bmkhs_dllCost", [0, 0, 0]];
""