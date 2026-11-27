/* ----------------------------------------------------------------------------
Function: stateOnGround

Description:
    Returns true or false based on being in contact with the ground. With wheels
    declared it is weight on wheels: a squat-switch wheel compressed.

Parameters:
    heli - The helicopter [Heli]

Returns:
    On the ground [Bool]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>

namespace bmkhs {

bool stateOnGround(const Heli& heli) {
    if (heli.suspension.numWheels > 0) {
        const std::vector<double>& compression = heli.suspension.wheelCompression;
        const int wow = heli.suspension.wheelWow;
        if (wow >= 0) return compression[wow] >= 0.0;
        return std::any_of(compression.begin(), compression.end(), [](double c) { return c >= 0.0; });
    }

    //Metres
    return heli.sim.isTouchingGround || heli.state.radAlt < 0.15;
}

}
