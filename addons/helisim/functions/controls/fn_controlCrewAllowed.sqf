/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_controlCrewAllowed

Description:
    Whether a unit's seat can reach a control: the control's crew[] names the
    seat. A control that declares no crew[] is not checked.

Parameters:
    _heli - The helicopter [Object]
    _name - The control's variableName, without the bmkhs_ prefix [String]
    _unit - The unit [Object, default the player]

Returns:
    Whether it can reach it [Boolean]

Examples:
    [_heli, "parkBrake", player] call bmkhs_fnc_controlCrewAllowed;

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_heli", "_name", ["_unit", player]];

private _index = (_heli getVariable ["bmkhs_ctrlIndex", createHashMap]) getOrDefault [_name, -1];
if (_index < 0) exitWith {false};

private _ctl = (_heli getVariable "bmkhs_ctrlList") select _index;
if !("crew" in _ctl) exitWith {true};

([_heli, _unit] call bmkhs_fnc_utilCrewSeat) in (_ctl get "crew")
