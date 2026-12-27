/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_stateDeltaTime

Description:
    The frame clock: bmkhs_deltaTime, the frame up to CORE_FRAME_MAX.
    fn_coreUpdate sets it to the step while it works a frame in steps.

Parameters:
    _heli - The helicopter to get information from [Unit].

Returns:
    ...

Examples:
    ...

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_heli"];
#include "\bmkhs_helisim\functions\core\core.hpp"

private _deltaTime     = _heli getVariable "bmkhs_deltaTime";
private _previousTime  = _heli getVariable "bmkhs_previousTime";

private _currentTime = diag_tickTime;
_deltaTime           = _currentTime - _previousTime;
_previousTime        = _currentTime;

_deltaTime           = _deltaTime * accTime;
_deltaTime           = _deltaTime min CORE_FRAME_MAX;

_heli setVariable ["bmkhs_previousTime", _previousTime];
_heli setVariable ["bmkhs_deltaTime",    _deltaTime];
