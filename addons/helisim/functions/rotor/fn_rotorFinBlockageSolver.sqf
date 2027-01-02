/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_rotorFinBlockageSolver

Description:
    How much of its push a tail rotor keeps with the fin in its air: the fin takes
    a push the other way. Padfield, Helicopter Flight Dynamics, equation 3.221, by
    the fin's area over the disc's. Flying forward blows the wake off the fin, and it
    is gone by FIN_BLOCKAGE_GONE, as NASA's UH-60 has it (CR-166309, page 5.4-8).
    The blades work as hard as before, so the torque does not change.

Parameters:
    _finArea     - The vertical fins', m2. 0 for a main rotor
    _bladeRadius - m
    _speed       - The aircraft's through the air, m/s

Returns:
    What its thrust on the aircraft is multiplied by [Number]

Author:
    BradMick
---------------------------------------------------------------------------- */
#include "\bmkhs_helisim\functions\core\core.hpp"
#include "\bmkhs_helisim\functions\rotor\rotor.hpp"
params ["_finArea", "_bladeRadius", "_speed"];

private _still = 1.0 - (FIN_BLOCKAGE * _finArea / (pi * _bladeRadius^2));
private _blown = (_speed / (FIN_BLOCKAGE_GONE * KNOTS_TO_MPS)) min 1.0;
_still + ((1.0 - _still) * _blown * _blown)
