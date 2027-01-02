/* ----------------------------------------------------------------------------
Function: rotorInducedLossSolver

Description:
    How much more flow the blades meet than the ideal one: the vortices off the
    tips, and the wake's unevenness the blade elements do not have. It goes with
    the induced flow, so it grows with the thrust, goes as the aircraft flies off
    its wake, and near the ground goes with the flow the ground leaves.

Parameters:
    heli, rotorIndex
    ground - The share of the induced flow the ground leaves [Number]
    V_fwd  - The disc's speed in its own plane, m/s [Number]

Returns:
    What the induced flow is multiplied by at the blades [Number]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>
#include <cmath>

#include "functions/rotor/rotor.hpp"

namespace bmkhs {

double rotorInducedLossSolver(const Heli& heli, int rotorIndex, double ground, double V_fwd) {
    //The induced flow of the rotor as a whole, last frame's
    const std::vector<double>& blades = heli.rotorState.rotorInducedFlow[rotorIndex];
    double vi = 0.0;
    for (const double blade : blades) vi += blade;
    vi = std::max(vi / static_cast<double>(blades.size()), 0.1);
    return 1.0 + (INDUCED_LOSS * ground * vi / std::sqrt((V_fwd * V_fwd) + (vi * vi)));
}

}
