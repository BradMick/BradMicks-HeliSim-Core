/* ----------------------------------------------------------------------------
Function: actuatorLag

Description:
    A control's mechanical lag - a first order lag, stepped one frame.
    Sourced from JSBSim.

Parameters:
    heli      - The helicopter [Heli]
    inputAxis - The control's axis [ControlAxis]
    input     - The command [Number]
    lagVal    - The lag, as the pack's inputLagValue [Number]

Returns:
    The command through the lag [Number]
---------------------------------------------------------------------------- */
#include "functions/actuator/actuator.h"

#include "functions/core/core.h"

namespace bmkhs {

double actuatorLag(Heli& heli, ControlAxis inputAxis, double input, double lagVal) {
    Actuator& act = heli.actuator;
    ActuatorLag* lag = nullptr;
    switch (inputAxis) {
        case ControlAxis::pitch:      lag = &act.lagPitch; break;
        case ControlAxis::roll:       lag = &act.lagRoll;  break;
        case ControlAxis::yaw:        lag = &act.lagYaw;   break;
        case ControlAxis::collective: lag = &act.lagColl;  break;
    }

    const double ca     = actuatorGetLagCoefA(heli, lagVal);
    const double cb     = actuatorGetLagCoefB(heli, lagVal);
    const double output = ca * (input + lag->prevLagInput) + lag->prevLagOutput * cb;

    lag->prevLagInput  = input;
    lag->prevLagOutput = output;

    return output;
}

}
