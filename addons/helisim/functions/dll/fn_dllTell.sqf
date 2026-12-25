/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_dllTell

Description:
    Tells Core's DLL what Arma or a pack has changed since it was last told: the
    hitpoints, what is aboard, the limits, the waypoint, and the variables a pack
    writes - a fire handle, a tank fitted, a channel switched off. A frame in which
    nothing has costs the looking.

Parameters:
    _heli - The helicopter [Object]
    _all  - Tell it everything, for an aircraft it does not have yet [Boolean]

Returns:
    Nothing
---------------------------------------------------------------------------- */
params ["_heli", ["_all", false]];

private _id   = _heli getVariable "bmkhs_dllId";
if (_all) then { _heli setVariable ["bmkhs_dllTold", createHashMap] };
private _told = _heli getVariable "bmkhs_dllTold";
//Sends it if it is not what was last sent
private _tell = {
    params ["_what", "_now"];
    if (_now isEqualTo (_told getOrDefault [_what, 0])) exitWith {};
    _told set [_what, +_now];
    [_what, [_id, _now]] call bmkhs_fnc_dllCall;
};

//The hitpoints
(getAllHitPointsDamage _heli) params [["_points", []], "", ["_damages", []]];
if (_damages isNotEqualTo (_told getOrDefault ["damages", 0])) then {
    private _pairs = [];
    { if (_x != "") then { _pairs pushBack [_x, _damages select _forEachIndex] } } forEach _points;
    _told set ["damages", +_damages];
    ["damage", [_id, _pairs]] call bmkhs_fnc_dllCall;
};

//What is aboard
private _crew = fullCrew _heli;
private _load = [
    (_heli getVariable "bmkhs_seats") apply {
        private _seat = _x;
        (_crew findIf {
            _x params ["", "_role", "_cargo", "_turret"];
            _role = toLower _role;
            switch (_seat get "role") do {
                case "cargo":  { _role == "cargo" && {_cargo == (_seat get "cargoIndex")} };
                case "driver": { _role == "driver" };
                default        { _role != "cargo" && {_turret isEqualTo (_seat get "turret")} };
            }
        }) >= 0
    },
    (_heli getVariable "bmkhs_equipment") apply { _heli animationSourcePhase (_x get "animation") },
    (_heli getVariable "bmkhs_emptyMassVariants") apply { _heli animationPhase (_x get "animation") },
    if ((_heli getVariable "bmkhs_magazines") isEqualTo []) then { [] } else { (magazinesAllTurrets _heli) apply { [_x select 0, _x select 2] } },
    getPylonMagazines _heli,
    []
];
{ (_load select 5) pushBack (_heli ammoOnPylon (_forEachIndex + 1)) } forEach (_load select 4);
["load", _load] call _tell;

//The limits a pack may change in flight
["limits", [_heli getVariable "bmkhs_nrLimits", (_heli getVariable "bmkhs_engines") apply { _x get "tqLimits" }]] call _tell;

//The waypoint, a map position in its whole meters and the rest
private _waypoint = _heli getVariable ["bmkhs_fdWaypoint", []];
if (_waypoint isNotEqualTo []) then {
    private _at    = [_waypoint select 0, _waypoint select 1, _waypoint param [2, 0]];
    private _whole = _at apply { floor _x };
    _waypoint = _whole + (_at vectorDiff _whole);
};
["waypoint", _waypoint] call _tell;

//The variables a pack writes, against what the DLL last gave them
private _watched = _heli getVariable "bmkhs_dllWatched";
private _changed = [];
{
    private _now = _heli getVariable _x;
    if (!isNil "_now" && {_now isNotEqualTo _y}) then { _changed pushBack [_x, _now] };
} forEach _watched;
if (_changed isNotEqualTo []) then {
    { _watched set _x } forEach _changed;
    ["vars", [_id, _changed]] call bmkhs_fnc_dllCall;
};