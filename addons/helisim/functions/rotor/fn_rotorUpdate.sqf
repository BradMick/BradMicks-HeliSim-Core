#include "\bmkhs_helisim\functions\rotor\rotor.hpp"

params ["_heli"];

if (!local _heli) exitWith {};
//Said at init - bmkhs_fnc_rotorVariables
if !(_heli getVariable "bmkhs_rotorConfigured") exitWith {};

{
    //Each rotor names its section; resolved once rather than per blade. One not declared is said by airfoilGet, and has no lift
    private _airfoil = _x get "airfoil";
    private _table   = [_heli, _airfoil, format ["rotor %1", _forEachIndex + 1]] call bmkhs_fnc_airfoilGet;
    private _section = (_heli getVariable "bmkhs_airfoilSections") getOrDefault [_airfoil, [[], -1e30, [], [_table]]];
    [_heli, _forEachIndex, _x, _section] call bmkhs_fnc_rotor;
} forEach (_heli getVariable "bmkhs_rotors");

[_heli] call bmkhs_fnc_rotorEffects;
