/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_dllApply

Description:
    Puts what a call to Core's DLL came to on the aircraft: the hitpoints it has
    damaged or repaired, Arma's engine, the variables that have changed, then the
    events for the pack, which read them.

Parameters:
    _heli  - The helicopter [Object]
    _after - [damage, events, engine on: -1 as it is, places, changes], as armaAfter writes it [Array]

Returns:
    Nothing
---------------------------------------------------------------------------- */
params ["_heli", "_after"];
_after params ["_damage", "_events", "_engineOn", "_places", "_changes"];

private _names = _heli getVariable "bmkhs_dllNames";
if (_places > count _names) then { [_heli] call bmkhs_fnc_dllNames };

private _mine = local _heli;
if (_mine) then {
    { _heli setHitPointDamage _x } forEach _damage;
    if (_engineOn >= 0) then { _heli engineOn (_engineOn > 0.5) };
};

private _watched  = _heli getVariable "bmkhs_dllWatched";
private _circuits = _heli getVariable "bmkhs_sysCircuits";
{
    _x params ["_place", "_value"];
    (_names select _place) params ["_name", "_kind"];
    if (_kind == 2) then {
        _circuits set [_name, _value];
    } else {
        _heli setVariable [_name, _value];
        //What a pack writes over this is seen by the difference (bmkhs_fnc_dllTell)
        if (_kind == 1) then { _watched set [_name, _value] };
    };
} forEach _changes;

{
    _x params ["_event", "_data"];
    if (_event == "partLost") then {
        _data params ["_part", "_lost"];
        private _fn  = _heli getVariable "bmkhs_partFunction";
        private _sel = (_heli getVariable "bmkhs_partSelections") getOrDefault [toLower _part, ""];
        if (_fn != "" && {_sel != ""}) then { [_heli, _sel, !_lost] call (missionNamespace getVariable [_fn, {}]) };
    } else {
        [_heli, _event, _data] call bmkhs_fnc_utilNotify;
    };
} forEach _events;