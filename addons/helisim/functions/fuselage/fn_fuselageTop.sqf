params ["_heli"];

if (!local _heli) exitWith {};

private _panelSet = (_heli getVariable "bmkhs_fuselagePanels") get "fuselageTop";

[_heli, "fuse top", _panelSet get "elements", _panelSet get "coefTable"] call bmkhs_fnc_aeroSurfaceAddForce;
