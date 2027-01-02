/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_rotorInducedLossSolver

Description:
    How much more flow the blades meet than the ideal one: the vortices off the
    tips, and the wake's unevenness the blade elements do not have. It goes with
    the induced flow, so it grows with the thrust, goes as the aircraft flies off
    its wake, and near the ground goes with the flow the ground leaves.

Parameters:
    _heli, _rotorIndex
    _ground - The share of the induced flow the ground leaves [Number]
    _V_fwd  - The disc's speed in its own plane, m/s [Number]

Returns:
    What the induced flow is multiplied by at the blades [Number]

Author:
    BradMick
---------------------------------------------------------------------------- */
#include "\bmkhs_helisim\functions\rotor\rotor.hpp"
params ["_heli", "_rotorIndex", "_ground", "_V_fwd"];

//The induced flow of the rotor as a whole, last frame's
private _blades = (_heli getVariable "bmkhs_rotorInducedFlow") select _rotorIndex;
private _vi     = 0.0;
{ _vi = _vi + _x } forEach _blades;
_vi = (_vi / (count _blades)) max 0.1;
1.0 + (INDUCED_LOSS * _ground * _vi / (sqrt (_V_fwd^2 + _vi^2)))
