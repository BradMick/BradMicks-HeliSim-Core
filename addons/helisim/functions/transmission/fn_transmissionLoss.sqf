/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_transmissionLoss

Description:
    What the drivetrain takes on top of what the rotors ask of the engines: the
    pack's drivetrainDrag, a constant share of the engines' 100% torque, and its
    drivetrainLoss, a share of the torque going through - gear teeth and bearings.

Parameters:
    _heli   - The helicopter [Object]
    _demand - What the rotors ask, Nm at the engine shaft [Number]

Returns:
    Nm at the engine shaft [Number]

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_heli", "_demand"];

private _loss = (_demand max 0.0) * (_heli getVariable ["bmkhs_drivetrainLoss", 0.0]);
private _drag = _heli getVariable ["bmkhs_drivetrainDrag", 0.0];
{ _loss = _loss + ((_x get "refTq") * _drag) } forEach (_heli getVariable "bmkhs_engines");
_loss
