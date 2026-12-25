/* ----------------------------------------------------------------------------
Function: systemsUpdate

Description:
    The systems' frame: the component graph, the drivetrain's torque limits and
    the APU's fuel. The limits apply with or without systems modelled.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

namespace bmkhs {

void systemsUpdate(Heli& heli) {
    const double deltaTime = heli.state.deltaTime;

    systemsSolve(heli, deltaTime);
    systemTorque(heli, deltaTime);

    if (!heli.useSystems) return;
    apu(heli, deltaTime);
}

}
