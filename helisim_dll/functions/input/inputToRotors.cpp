/* ----------------------------------------------------------------------------
Function: inputToRotors

Description:
    What the rotors get: the pilot's controls about their trim, the SAS, the
    holds and the mixing - each held to its range.

Parameters:
    heli       - The helicopter [Heli]
    tailFrozen - The tail rotor's control does not move [Boolean]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/input/input.h"

#include "functions/core/core.h"

#include <algorithm>

namespace bmkhs {

void inputToRotors(Heli& heli, bool tailFrozen) {
    Input& input = heli.input;
    const Fmc& fmc = heli.fmc;

    const double pitch = inputCyclicFromTrim(input.cyclicFwdAft, fmc.forceTrimPosPitch)
        + fmc.fmcSasPitchOut + fmc.fmcAttHoldCycPitchOut + fmc.mixPitchOut;
    const double roll  = inputCyclicFromTrim(input.cyclicLeftRight, fmc.forceTrimPosRoll)
        + fmc.fmcSasRollOut + fmc.fmcAttHoldCycRollOut + fmc.mixRollOut;
    const double yaw   = inputGetInterp(input.pedalLeftRight, fmc.forceTrimPosYaw)
        + fmc.fmcSasYawOut + fmc.fmcHdgHoldPedalYawOut + fmc.mixYawOut;
    const double coll  = input.collectiveOutput + fmc.fmcAltHoldCollOut + fmc.mixCollOut;

    //Pitch and roll reach a full 1 either side of their trim
    input.fltCtrlPitchOut = std::clamp(pitch, fmc.forceTrimPosPitch - 1.0, fmc.forceTrimPosPitch + 1.0);
    input.fltCtrlRollOut  = std::clamp(roll, fmc.forceTrimPosRoll - 1.0, fmc.forceTrimPosRoll + 1.0);
    input.fltCtrlCollOut  = coll;
    if (!tailFrozen) {
        input.fltCtrlYawOut = std::clamp(yaw, -1.0, 1.0);
    }
}

}
