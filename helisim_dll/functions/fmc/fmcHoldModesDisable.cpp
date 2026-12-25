/* ----------------------------------------------------------------------------
Function: fmcHoldModesDisable

Description:
    Releases the attitude and altitude holds and their references. An always-on hold is not
    the pilot's to release.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/fmc/fmc.h"

#include "functions/core/core.h"

namespace bmkhs {

void fmcHoldModesDisable(Heli& heli) {
    Fmc& fmc         = heli.fmc;
    const bool attOn = fmc.attitudeHold && fmc.attitudeHold->alwaysOn == 1;

    if (fmc.altHoldActive || (!attOn && fmc.attHoldActive)) utilNotify(heli, "holdModeDisengaged");

    //De-activate attitude hold and set the reference back to 0
    if (!attOn) {
        fmc.attHoldActive     = false;
        fmc.attHoldDesiredVel = {};
        fmc.attHoldDesiredAtt = {};
        fmc.attHoldDesiredSpd = 0.0;
    }

    //De-activate altitude hold and set the reference back to 0
    fmc.altHoldActive     = false;
    fmc.altHoldDesiredAlt = 0.0;
}

}