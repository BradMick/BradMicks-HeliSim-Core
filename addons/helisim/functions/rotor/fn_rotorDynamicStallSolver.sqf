/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_rotorDynamicStallSolver

Description:
    How far a blade element's stall lags its angle. A section whose angle rises
    quickly goes on lifting past the angle it stalls at held still, and one whose
    angle falls is late to recover. The section is read that much behind its angle.

    Gormont's method, USAAMRDL TR 72-67, as NREL/TP-442-4822 has it, equations
    3.17 to 3.19. It goes by the blade's own chord, air and airfoil, so it is every rotor's.

Parameters:
    _aoa        - Its angle from no lift, deg
    _rate       - How fast that changes, rad/s
    _chord      - m
    _v          - The air's speed along its travel, m/s
    _mach       - The element's

Returns:
    What to take off its angle before the section is read, deg [Number]

Author:
    BradMick
---------------------------------------------------------------------------- */
#include "\bmkhs_helisim\functions\rotor\rotor.hpp"
params ["_aoa", "_rate", "_chord", "_v", "_mach"];

private _size   = abs _aoa;
if (_size >= STALL_DELAY_GONE) exitWith { 0.0 };

//Less of it the faster the air, and none on a section held across it
private _byMach = ((1.0 - ((_mach - STALL_DELAY_MACH) * STALL_DELAY_FALL)) max 0.0) min 1.0;
private _fade   = ((STALL_DELAY_GONE - _size) / (STALL_DELAY_GONE - STALL_DELAY_FADE)) min 1.0;
private _rising = [STALL_DELAY_FALLING, 1.0] select (_rate * _aoa >= 0.0);
private _lag    = (deg (sqrt ((abs _rate) * _chord / (2.0 * (_v max 1.0))))) * STALL_DELAY * _byMach * _fade * _rising;
//Never more than half its angle: it stays on its own side of no lift
(_lag min (_size * 0.5)) * ([-1.0, 1.0] select (_rate >= 0.0))
