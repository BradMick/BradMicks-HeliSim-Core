params ["_heli"];

if (!local _heli) exitWith {};

private _panelSet = (_heli getVariable "bmkhs_fuselagePanels") get "fuselageSide";

[_heli, "fuse side", _panelSet get "elements", _panelSet get "coefTable"] call bmkhs_fnc_aeroSurfaceAddForce;
