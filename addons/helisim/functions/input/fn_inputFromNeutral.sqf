/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_inputFromNeutral

Description:
    A control as it is shown: 0 where it is rigged neutral, -1 and 1 at its
    stops. The cyclic is neutral where the blades are level, which is not the
    middle of its travel (bmkhs_cyclicNeutral). For indicators, cockpit sticks
    and rotor heads; the flight model takes the control itself.

Parameters:
    _control - The control, -1 to 1 [Number]
    _neutral - Where it is neutral, -1 to 1 [Number]

Returns:
    The control from its neutral, -1 to 1 [Number]

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_control", "_neutral"];

private _travel = [1.0 + _neutral, 1.0 - _neutral] select (_control >= _neutral);
if (_travel <= 0.0) exitWith { 0.0 };

(((_control - _neutral) / _travel) max -1.0) min 1.0
