/* ----------------------------------------------------------------------------
Function: trimForceHold

Description:
    Force trim switch held. Interrupts the hold modes so the pilot can fly the
    aircraft to a new reference without the FMC fighting the input.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/trim/trim.h"

#include "functions/core/core.h"

namespace bmkhs {

void trimForceHold(Heli& heli) {
    if (!heli.sim.currentPilotIsPlayer) return;
    //Force trim off - the switch is unpowered
    if (!heli.trim.trimOn) return;

    heli.fmc.forceTrimInterupted = true;
}

}
