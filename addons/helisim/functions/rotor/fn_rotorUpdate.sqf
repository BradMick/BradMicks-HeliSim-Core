#include "\bmkhs_helisim\functions\rotor\rotor.hpp"

params ["_heli"];

if (!local _heli) exitWith {};
//Said at init - bmkhs_fnc_rotorVariables
if !(_heli getVariable "bmkhs_rotorConfigured") exitWith {};

{
    //Each rotor names its section; resolve to its table once rather than per blade.
    private _airfoil      = _x get "airfoil";
    private _airfoilTable = [_heli, _airfoil, format ["rotor %1", _forEachIndex + 1]] call bmkhs_fnc_airfoilGet;
    private _airfoilMachs = (_heli getVariable "bmkhs_airfoilMachs") getOrDefault [_airfoil, []];
    [_heli, _forEachIndex, _x, _airfoilTable, _airfoilMachs] call bmkhs_fnc_rotor;
} forEach (_heli getVariable "bmkhs_rotors");

[_heli] call bmkhs_fnc_rotorEffects;
