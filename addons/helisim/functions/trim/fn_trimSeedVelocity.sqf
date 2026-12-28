/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_trimSeedVelocity

Description:
    Gives an aircraft placed running in the air the velocity it starts with, and
    has this frame's flight see it. The accelerations start from it, so the
    change is not read as a g load.

Parameters:
    _heli     - The helicopter [Object]
    _velocity - World space, over the ground, m/s [Array]

Returns:
    Nothing

Author:
    BradMick
---------------------------------------------------------------------------- */
#include "\bmkhs_helisim\functions\core\core.hpp"

params ["_heli", "_velocity"];

_heli setVelocity _velocity;
_heli setVariable ["bmkhs_rigidBodyVel", _velocity];
[_heli] call bmkhs_fnc_stateVelocities;

//The accelerations, at rest from this velocity (bmkhs_fnc_stateAccelerations)
(_heli getVariable "bmkhs_velModelSpaceNoWind") params ["_velX", "_velY", "_velZ"];
_heli setVariable ["bmkhs_velWorldSpaceNoWind_prev", _heli getVariable "bmkhs_velWorldSpaceNoWind"];
_heli setVariable ["bmkhs_bodyAccel",                _heli vectorWorldToModel [0.0, 0.0, GRAVITY]];
_heli setVariable ["bmkhs_velX_prev", _velX];
_heli setVariable ["bmkhs_velY_prev", _velY];
_heli setVariable ["bmkhs_velZ_prev", _velZ];
_heli setVariable ["bmkhs_accelX",    0.0];
_heli setVariable ["bmkhs_accelY",    0.0];
_heli setVariable ["bmkhs_accelZ",    0.0];
