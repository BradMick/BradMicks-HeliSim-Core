/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_rotorGroundEffectSolver

Description:
    The share of the main rotor's induced flow the ground under it leaves:
        1 - strength * (R / 4z)^2 / (1 + (V / vi)^2)
    The shape is Cheeseman and Bennett's (ARC R&M 3021, 1955), z the hub's height
    over what is under the aircraft. How strong it is, is the pack's to fit. Their
    theory holds down to a hub height of 0.6 R, where it stops growing.

Parameters:
    _heli        - The helicopter [Object]
    _rotorIndex  - Which rotor [Number]
    _strength    - rotorGroundEffect, 0 for none [Number]
    _pos         - The hub, model space, m [Array]
    _bladeRadius - m [Number]
    _V_fwd       - The disc's speed in its own plane, m/s [Number]

Returns:
    The share, 1 out of ground effect [Number]

Author:
    BradMick
---------------------------------------------------------------------------- */
#include "\bmkhs_helisim\functions\rotor\rotor.hpp"
params ["_heli", "_rotorIndex", "_strength", "_pos", "_bladeRadius", "_V_fwd"];

if (_strength <= 0.0) exitWith { 1.0 };

private _surfaceASL = ((getPosASL _heli) select 2) - (_heli getVariable "bmkhs_radAlt");
private _hubHeight  = ((_heli modelToWorldWorld _pos) select 2) - _surfaceASL;

//The induced flow of the rotor as a whole, last frame's
private _blades = (_heli getVariable "bmkhs_rotorInducedFlow") select _rotorIndex;
private _vi     = 0.0;
{ _vi = _vi + _x } forEach _blades;
_vi = (_vi / (count _blades)) max 1.0;

private _near = (_bladeRadius / (4.0 * (_hubHeight max (GND_EFF_HEIGHT_MIN * _bladeRadius))))^2;

(1.0 - (_strength * _near / (1.0 + (_V_fwd / _vi)^2))) max GND_EFF_FLOW_MIN
