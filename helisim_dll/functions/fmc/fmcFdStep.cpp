/* ----------------------------------------------------------------------------
Function: fmcFdStep

Description:
    Steps a flight director target by its declared step.

Parameters:
    heli   - The helicopter [Heli]
    target - "ralt", "alt", "altp", "ias" or "hdg" [String]
    dir    - 1 up, -1 down [Number]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/fmc/fmc.h"

#include "functions/core/core.h"

namespace bmkhs {

void fmcFdStep(Heli& heli, std::string_view target, double dir) {
    if (!heli.fmc.flightDirector) return;
    const auto found = heli.fmc.flightDirector->targets.find(target);
    if (found == heli.fmc.flightDirector->targets.end()) return;

    fmcFdTarget(heli, target, varNumber(heli, "bmkhs_fdTgt_" + std::string(target)) + (dir * found->second.step));
}

}