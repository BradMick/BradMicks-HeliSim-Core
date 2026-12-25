/* ----------------------------------------------------------------------------
Function: fmcFdSync

Description:
    Sets a flight director target to where the aircraft is now.

Parameters:
    heli   - The helicopter [Heli]
    target - "ralt", "alt", "altp", "ias" or "hdg" [String]
    snap   - Snap to the target's step [Boolean]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/fmc/fmc.h"

#include "functions/core/core.h"

#include "functions/core/core.hpp"

namespace bmkhs {

void fmcFdSync(Heli& heli, std::string_view target, bool snap) {
    double now = 0.0;
    if (target == "ralt")                          now = heli.state.radAlt;
    else if (target == "alt" || target == "altp")  now = heli.environment.barAlt * FEET_TO_METERS;
    else if (target == "ias")                      now = heli.state.velModelSpace.y;
    else if (target == "hdg")                      now = heli.sim.direction;
    else return;

    fmcFdTarget(heli, target, now, snap);
}

}