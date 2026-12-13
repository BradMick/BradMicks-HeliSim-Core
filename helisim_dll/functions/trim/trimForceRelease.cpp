/* ----------------------------------------------------------------------------
Function: trimForceRelease

Description:
    Force trim switch released. Captures the current attitude, velocity and
    heading as the new hold references and re-arms the hold modes.

    The holds' references come with the FMC - not ported yet.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/trim/trim.h"

#include "functions/core/core.h"
#include "functions/input/input.h"

namespace bmkhs {

void trimForceRelease(Heli& heli) {
    if (!heli.sim.currentPilotIsPlayer) return;
    //Force trim off - the switch is unpowered
    if (!heli.trim.trimOn) return;

    heli.fmc.forceTrimInterupted = false;
    //The attitude hold's position, velocity, attitude and airspeed, and the heading hold's heading
    //and sideslip - with the FMC, not ported yet

    trimForceSet(heli);
    inputCenterTrimMode(heli);
}

}
