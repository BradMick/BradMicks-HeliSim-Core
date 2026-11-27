/* ----------------------------------------------------------------------------
Function: stateVariables

Description:
    Initialises the derived aircraft state - velocities, accelerations and the
    aerodynamic values computed from them.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

namespace bmkhs {

void stateVariables(Heli& heli) {
    heli.state = State{};
    heli.state.loadFactor = Vec3{0.0, 0.0, 1.0};
}

}
