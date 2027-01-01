/* ----------------------------------------------------------------------------
Function: inputFromNeutral

Description:
    A control as it is shown: 0 where it is rigged neutral, -1 and 1 at its
    stops. The cyclic is neutral where the blades are level, which is not the
    middle of its travel (Heli::cyclicNeutral). For indicators, cockpit sticks
    and rotor heads; the flight model takes the control itself.

Parameters:
    control - The control, -1 to 1 [Number]
    neutral - Where it is neutral, -1 to 1 [Number]

Returns:
    The control from its neutral, -1 to 1 [Number]
---------------------------------------------------------------------------- */
#include "functions/input/input.h"

#include <algorithm>

namespace bmkhs {

double inputFromNeutral(double control, double neutral) {
    const double travel = (control >= neutral) ? 1.0 - neutral : 1.0 + neutral;
    return (travel <= 0.0) ? 0.0 : std::clamp((control - neutral) / travel, -1.0, 1.0);
}

}
