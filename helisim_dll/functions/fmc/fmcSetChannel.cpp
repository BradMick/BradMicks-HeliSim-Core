/* ----------------------------------------------------------------------------
Function: fmcSetChannel

Description:
    Enables or disables one FMC control channel. The actuator and FMC read
    these every frame to decide whether that axis is augmented.

Parameters:
    heli    - The helicopter [Heli]
    channel - "pitch", "roll", "yaw", "coll" or "trim" [String]
    state   - Enabled [Boolean]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/fmc/fmc.h"

#include "functions/core/core.h"

namespace bmkhs {

void fmcSetChannel(Heli& heli, std::string_view channel, bool state) {
    Fmc& fmc = heli.fmc;
    if (configSameName(channel, "pitch"))     fmc.fmcPitchOn = state;
    else if (configSameName(channel, "roll")) fmc.fmcRollOn  = state;
    else if (configSameName(channel, "yaw"))  fmc.fmcYawOn   = state;
    else if (configSameName(channel, "coll")) fmc.fmcCollOn  = state;
    else if (configSameName(channel, "trim")) fmc.fmcTrimOn  = state;
}

}