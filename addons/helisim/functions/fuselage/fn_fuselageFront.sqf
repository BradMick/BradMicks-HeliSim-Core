params ["_heli"];

if (!local _heli) exitWith {};

private _panelSet = (_heli getVariable "bmkhs_fuselagePanels") get "fuselageFront";
private _CD       = [_panelSet get "dragCoefTable", _heli getVariable "bmkhs_barAlt"] call bmkhs_fnc_mathLinearInterp select 1;

//Drag only - CL 0 and the altitude's CD at every AoA
[_heli, "fuse front", _panelSet get "elements", [[0.0, 0.0, _CD]]] call bmkhs_fnc_aeroSurfaceAddForce;
