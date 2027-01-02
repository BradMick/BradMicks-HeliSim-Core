/* ----------------------------------------------------------------------------
Function: rotorBladeElementGroup

Description:
    A blade's elements worked one by one and put together as the one blade: their
    thrust, torque and moment about its hinge, summed. Unlike a wing's
    (aeroSurfaceGroup), each meets its own air before they are grouped.

Parameters:
    heli, rotorIndex, rotor, airfoil
    blade   - The blade [RotorBlade]
    air     - The air the disc meets [BladeAir]
    omega   - rad/s [Number]
    theta   - Blade pitch at the mast, deg [Number]

Returns:
    What the blade makes, its torque the air's alone [BladeLoad]. Sets its induced flow
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <cstddef>

namespace bmkhs {

BladeLoad rotorBladeElementGroup(Heli& heli, int rotorIndex, const Rotor& rotor, const Airfoil& airfoil, const RotorBlade& blade,
    const BladeAir& air, double omega, double theta) {
    std::vector<double>& flows = heli.rotorState.rotorElementFlow[rotorIndex];
    const std::size_t first    = static_cast<std::size_t>(blade.index) * rotor.elements.size();

    BladeLoad total;
    double flow = 0.0;
    for (std::size_t e = 0; e < rotor.elements.size(); ++e) {
        const BladeElement& element = rotor.elements[e];
        const BladeLoad load = rotorBladeElement(heli, rotor, airfoil, blade, element, air, omega, theta, flows[first + e]);
        total.thrust       += load.thrust;
        total.torque       += load.torque;
        total.thrustPerDeg += load.thrustPerDeg;
        total.flapMoment   += load.flapMoment;
        flow               += flows[first + e] * element.spanSquared;
    }
    //The mean over the blade's part of the disc, for the ground effect and the wake
    heli.rotorState.rotorInducedFlow[rotorIndex][blade.index] = flow;
    return total;
}

}
