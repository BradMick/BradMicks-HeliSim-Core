/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_debugPackCostAdd

Description:
    Adds the time a pack's own work took to the flight log's packMs column. The
    pack calls it after the work, as often as it likes in a frame; each name is
    its own figure there. Does nothing while the log is off.

Parameters:
    _heli    - The helicopter [Object]
    _name    - What the work is [String]
    _seconds - How long it took [Number]

Returns:
    Nothing

Examples:
    private _start = diag_tickTime;
    [_heli] call my_fnc_displays;
    [_heli, "displays", diag_tickTime - _start] call bmkhs_fnc_debugPackCostAdd;

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_heli", "_name", "_seconds"];

private _packCost = _heli getVariable "bmkhs_packCost";
if (isNil "_packCost") exitWith {};

_packCost set [_name, (_packCost getOrDefault [_name, 0]) + _seconds];
