/* ----------------------------------------------------------------------------
Function: rotorFinBlockageSolver

Description:
    How much of its push a tail rotor keeps with the fin in its air: the fin takes
    a push the other way. Padfield, Helicopter Flight Dynamics, equation 3.221, by
    the fin's area over the disc's. Flying forward blows the wake off the fin, and it
    is gone by FIN_BLOCKAGE_GONE, as NASA's UH-60 has it (CR-166309, page 5.4-8).
    The blades work as hard as before, so the torque does not change.

Parameters:
    rotor - The rotor [Rotor]
    speed - The aircraft's through the air, m/s [Number]

Returns:
    What its thrust on the aircraft is multiplied by [Number]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>
#include <numbers>

#include "functions/core/core.hpp"
#include "functions/rotor/rotor.hpp"

namespace bmkhs {

double rotorFinBlockageSolver(const Rotor& rotor, double speed) {
    const double still = 1.0 - (FIN_BLOCKAGE * rotor.finArea / (std::numbers::pi * rotor.bladeRadius * rotor.bladeRadius));
    const double blown = std::min(speed / (FIN_BLOCKAGE_GONE * KNOTS_TO_MPS), 1.0);
    return still + ((1.0 - still) * blown * blown);
}

}
