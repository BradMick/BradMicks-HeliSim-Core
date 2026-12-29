/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_rotorBladeAngles

Description:
    Where the BET rotor has one blade, for a pack to draw it there: how far it
    is up on its hinge, and its pitch. The same on the SQF and the DLL.

Parameters:
    _heli       - The helicopter [Object]
    _rotorIndex - Which rotor, 0 main [Number]
    _psi        - The blade's azimuth from the tail along the rotation, deg [Number]

Returns:
    [flap angle, deg, + up; pitch at 75% radius, deg, + leading edge up] [Array]

Examples:
    ([_heli, 0, 90] call bmkhs_fnc_rotorBladeAngles) params ["_flap", "_pitch"];

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_heli", "_rotorIndex", "_psi"];

private _cosPsi = cos _psi;
private _sinPsi = sin _psi;
((_heli getVariable "bmkhs_rotorFlap")    select _rotorIndex) params ["_flapCos", "_flapSin"];
((_heli getVariable "bmkhs_rotorFeather") select _rotorIndex) params ["_collFeather", "_pitchFeather", "_rollFeather"];

[ ((_heli getVariable "bmkhs_rotorCone") select _rotorIndex) + (deg ((_flapCos * _cosPsi) + (_flapSin * _sinPsi)))
, _collFeather - (_pitchFeather * _sinPsi) + (_rollFeather * _cosPsi) ]
