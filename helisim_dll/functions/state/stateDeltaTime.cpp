/* ----------------------------------------------------------------------------
Function: stateDeltaTime

Description:
    The frame time the helicopter is solved over. The caller gives it - the
    SQF reads Arma's clock and time acceleration, and the DLL reads no sim's.
    Held to a tenth of a second, as the SQF holds it.

Parameters:
    heli      - The helicopter [Heli]
    deltaTime - The caller's frame time, s [Number]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>

namespace bmkhs {

void stateDeltaTime(Heli& heli, double deltaTime) {
    heli.state.deltaTime = std::min(deltaTime, 0.1);
}

}
