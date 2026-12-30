/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_engineSayRunning

Description:
    Says in the RPT why an aircraft starts with its engines running: the
    editor's Hot Start, or Arma having its engine on at Core's first frame. Once.

Parameters:
    _heli   - The helicopter [Object]
    _ticked - Hot Start was set on it [Bool]

Returns:
    Nothing

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_heli", "_ticked"];

if (_heli getVariable ["bmkhs_saidRunning", false]) exitWith {};
_heli setVariable ["bmkhs_saidRunning", true];
diag_log text format ["[BMKHS] %1 starts running: %2. %3 m up, raise %4, lower %5", typeOf _heli
    , ["Arma had its engine on at the first frame, Hot Start not ticked", "Hot Start is ticked"] select _ticked
    , ((getPosATL _heli) select 2) toFixed 1
    , (inputAction "HeliCollectiveRaiseCont") toFixed 2
    , (inputAction "HeliCollectiveLowerCont") toFixed 2];
