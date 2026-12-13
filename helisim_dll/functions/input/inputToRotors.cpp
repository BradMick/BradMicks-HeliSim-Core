/* ----------------------------------------------------------------------------
Function: inputToRotors

Description:
    What the rotors get: the pilot's controls about their trim, the SAS, the
    holds and the mixing - each reaching its trim ± 1.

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

    const double ftPitch = fmc.forceTrimPosPitch;
    const double ftRoll  = fmc.forceTrimPosRoll;
    const double ftYaw   = fmc.forceTrimPosYaw;
    const double pitch = inputGetInterp(input.cyclicFwdAft, ftPitch)
        + fmc.fmcSasPitchOut + fmc.fmcAttHoldCycPitchOut + fmc.mixPitchOut;
    const double roll  = inputGetInterp(input.cyclicLeftRight, ftRoll)
        + fmc.fmcSasRollOut + fmc.fmcAttHoldCycRollOut + fmc.mixRollOut;
    const double yaw   = inputGetInterp(input.pedalLeftRight, ftYaw)
        + fmc.fmcSasYawOut + fmc.fmcHdgHoldPedalYawOut + fmc.mixYawOut;
    const double coll  = input.collectiveOutput + fmc.fmcAltHoldCollOut + fmc.mixCollOut;

    input.fltCtrlPitchOut = std::clamp(pitch, ftPitch - 1.0, ftPitch + 1.0);
    input.fltCtrlRollOut  = std::clamp(roll, ftRoll - 1.0, ftRoll + 1.0);
    input.fltCtrlCollOut  = coll;
    if (!tailFrozen) {
        input.fltCtrlYawOut = std::clamp(yaw, ftYaw - 1.0, ftYaw + 1.0);
    }
}

}
