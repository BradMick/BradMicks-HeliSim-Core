/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_utilCrewSeat

Description:
    Which pilot seat a unit sits in: the driver's, or the turret Arma marks
    isCopilot (a copilot, a CPG).

Parameters:
    _heli - The helicopter [Object]
    _unit - The unit [Object, default the player]

Returns:
    "pilot", "copilot", or "" for any other seat or none [String]

Examples:
    [_heli, player] call bmkhs_fnc_utilCrewSeat;

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_heli", ["_unit", player]];

if (driver _heli == _unit) exitWith {"pilot"};

private _turret = _heli unitTurret _unit;
if (_turret isEqualTo [] || {_turret isEqualTo [-1]}) exitWith {""};

["", "copilot"] select (getNumber (([_heli, _turret] call BIS_fnc_turretConfig) >> "isCopilot") == 1)
