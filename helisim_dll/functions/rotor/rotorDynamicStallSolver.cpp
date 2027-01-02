/* ----------------------------------------------------------------------------
Function: rotorDynamicStallSolver

Description:
    How far a blade element's stall lags its angle. A section whose angle rises
    quickly goes on lifting past the angle it stalls at held still, and one whose
    angle falls is late to recover. The section is read that much behind its angle.

    Gormont's method, USAAMRDL TR 72-67, as NREL/TP-442-4822 has it, equations
    3.17 to 3.19. It goes by the blade's own chord, air and airfoil, so it is every rotor's.

Parameters:
    aoa        - Its angle from no lift, deg
    rate       - How fast that changes, rad/s
    chord      - m
    v          - The air's speed along its travel, m/s
    mach       - The element's

Returns:
    What to take off its angle before the section is read, deg [Number]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>
#include <cmath>

#include "functions/rotor/rotor.hpp"

namespace bmkhs {

double rotorDynamicStallSolver(double aoa, double rate, double chord, double v, double mach) {
    const double size   = std::abs(aoa);
    if (size >= STALL_DELAY_GONE) return 0.0;

    //Less of it the faster the air, and none on a section held across it
    const double byMach = std::clamp(1.0 - ((mach - STALL_DELAY_MACH) * STALL_DELAY_FALL), 0.0, 1.0);
    const double fade   = std::min((STALL_DELAY_GONE - size) / (STALL_DELAY_GONE - STALL_DELAY_FADE), 1.0);
    const double rising = (rate * aoa >= 0.0) ? 1.0 : STALL_DELAY_FALLING;
    const double lag    = deg(std::sqrt(std::abs(rate) * chord / (2.0 * std::max(v, 1.0)))) * STALL_DELAY * byMach * fade * rising;
    //Never more than half its angle: it stays on its own side of no lift
    return std::copysign(std::min(lag, size * 0.5), rate);
}

}
