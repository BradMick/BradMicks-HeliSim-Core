/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_inputToRotors

Description:
    What the rotors get: the pilot's controls about their trim, the SAS, the
    holds and the mixing - each held to its range.

Parameters:
    _heli       - The helicopter [Object]
    _tailFrozen - The tail rotor's control does not move [Bool]

Returns:
    Nothing

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_heli", "_tailFrozen"];

private _pitch = ([_heli getVariable "bmkhs_cyclicFwdAft", _heli getVariable "bmkhs_forceTrimPosPitch"] call bmkhs_fnc_inputFromTrim)
    + (_heli getVariable "bmkhs_fmcSasPitchOut") + (_heli getVariable "bmkhs_fmcAttHoldCycPitchOut") + (_heli getVariable "bmkhs_mixPitchOut");
private _roll  = ([_heli getVariable "bmkhs_cyclicLeftRight", _heli getVariable "bmkhs_forceTrimPosRoll"] call bmkhs_fnc_inputFromTrim)
    + (_heli getVariable "bmkhs_fmcSasRollOut") + (_heli getVariable "bmkhs_fmcAttHoldCycRollOut") + (_heli getVariable "bmkhs_mixRollOut");
private _yaw   = ([_heli getVariable "bmkhs_pedalLeftRight", _heli getVariable "bmkhs_forceTrimPosYaw"] call bmkhs_fnc_inputFromTrim)
    + (_heli getVariable "bmkhs_fmcSasYawOut") + (_heli getVariable "bmkhs_fmcHdgHoldPedalYawOut") + (_heli getVariable "bmkhs_mixYawOut");
private _coll  = (_heli getVariable "bmkhs_collectiveOutput") + (_heli getVariable "bmkhs_fmcAltHoldCollOut") + (_heli getVariable "bmkhs_mixCollOut");

//Each reaches a full 1 either side of its trim
private _ftPitch = _heli getVariable "bmkhs_forceTrimPosPitch";
private _ftRoll  = _heli getVariable "bmkhs_forceTrimPosRoll";
_heli setVariable ["bmkhs_fltCtrlPitchOut", [_pitch, _ftPitch - 1.0, _ftPitch + 1.0] call BIS_fnc_clamp];
_heli setVariable ["bmkhs_fltCtrlRollOut",  [_roll,  _ftRoll  - 1.0, _ftRoll  + 1.0] call BIS_fnc_clamp];
_heli setVariable ["bmkhs_fltCtrlCollOut",  _coll];
if (!_tailFrozen) then {
    private _ftYaw = _heli getVariable "bmkhs_forceTrimPosYaw";
    _heli setVariable ["bmkhs_fltCtrlYawOut", [_yaw, _ftYaw - 1.0, _ftYaw + 1.0] call BIS_fnc_clamp];
};
