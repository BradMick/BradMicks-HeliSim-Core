/* ----------------------------------------------------------------------------
Function: actuatorGetLagCoefB

Description:
    The lag's coefficient on its last output. Sourced from JSBSim.

Parameters:
    heli   - The helicopter [Heli]
    lagVal - The lag [Number]

Returns:
    The coefficient [Number]
---------------------------------------------------------------------------- */
#include "functions/actuator/actuator.h"

#include "functions/core/core.h"

namespace bmkhs {

double actuatorGetLagCoefB(const Heli& heli, double lagVal) {
    const double deltaTime = heli.state.deltaTime;
    const double denom     = 2.00 + deltaTime * lagVal;
    return (2.00 - deltaTime * lagVal) / denom;
}

}
