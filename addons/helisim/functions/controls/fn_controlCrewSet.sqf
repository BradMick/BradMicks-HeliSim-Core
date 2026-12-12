/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_controlCrewSet

Description:
    A crew member moves a control: refused if their seat cannot reach it
    (bmkhs_fnc_controlCrewAllowed), otherwise bmkhs_fnc_controlSet on the
    aircraft's owner - here, or sent there as the CBA event bmkhs_controlSet.

Parameters:
    _name - The control's variableName, without the bmkhs_ prefix [String]
    _pos  - Position index [Number], or "+1" / "-1" to step [String]
    _heli - The helicopter [Object, default the player's]
    _unit - Who moves it [Object, default the player]

Returns:
    Whether it moved, or was sent to the owner [Boolean]

Examples:
    ["parkBrake", "+1"] call bmkhs_fnc_controlCrewSet;

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_name", "_pos", ["_heli", vehicle player], ["_unit", player]];

if !(_heli getVariable ["bmkhs_initialised", false]) exitWith {false};
if !([_heli, _name, _unit] call bmkhs_fnc_controlCrewAllowed) exitWith {false};

if (local _heli) exitWith { [_name, _pos, _heli] call bmkhs_fnc_controlSet };

//A step is resolved on the owner, against where the control is there
["bmkhs_controlSet", [_name, _pos, _heli], _heli] call CBA_fnc_targetEvent;
true
