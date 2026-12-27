/* ----------------------------------------------------------------------------
Function: stateDeltaTime

Description:
    The frame time the helicopter is solved over. The caller gives it - the
    SQF reads Arma's clock and time acceleration, and the DLL reads no sim's.
    Held to CORE_FRAME_MAX, as the SQF holds it. coreUpdate sets it to the step
    while it works a long frame in steps.

Parameters:
    heli      - The helicopter [Heli]
    deltaTime - The caller's frame time, s [Number]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>

#include "functions/core/core.hpp"

namespace bmkhs {

void stateDeltaTime(Heli& heli, double deltaTime) {
    heli.state.deltaTime = std::min(deltaTime, CORE_FRAME_MAX);
}

}
