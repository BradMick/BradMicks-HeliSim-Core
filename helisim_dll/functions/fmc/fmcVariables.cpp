/* ----------------------------------------------------------------------------
Function: fmcVariables

Description:
    Loads the aircraft's declared FMC (class FMC - see \bmkhs_helisim\fmc.hpp), the
    casual assists' gains and the control mixes.

    Only the part the input reads is here - auto pedal's gains, the FMC's and the
    mixes' outputs, the channel switches, force trim and the attitude hold's state.
    The declared FMC, the mixes and the holds' references come with the FMC's own
    functions.

Parameters:
    heli   - The helicopter [Heli]
    config - The aircraft's HeliSim config [Config]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/fmc/fmc.h"

#include "functions/config/config.h"
#include "functions/core/core.h"

namespace bmkhs {

void fmcVariables(Heli& heli, const Config& config) {
    Fmc& fmc = heli.fmc;

    //The FMC's declared features - not ported yet

    //An undeclared row is a loop with no gains
    const auto pidFrom = [&config](const char* name) {
        const std::vector<double> gains = configNumbers(getArray(config, name));
        const auto gain = [&gains](std::size_t k) { return (k < gains.size()) ? gains[k] : 0.0; };
        return pidCreate(gain(0), gain(1), gain(2), gain(3));
    };
    fmc.pid_autoPedalHdg  = pidFrom("pidAutoPedalHdg");
    fmc.pid_autoPedalNtt  = pidFrom("pidAutoPedalNtt");
    fmc.pid_autoPedalAero = pidFrom("pidAutoPedalAero");

    //FMC output state
    fmc.fmcAttHoldCycPitchOut = 0.0;
    fmc.fmcSasPitchOut        = 0.0;
    fmc.fmcSasRollOut         = 0.0;
    fmc.fmcHdgHoldPedalYawOut = 0.0;
    fmc.fmcSasYawOut          = 0.0;
    fmc.fmcAltHoldCollOut     = 0.0;
    fmc.fmcAttHoldCycRollOut  = 0.0;
    fmc.mixPitchOut           = 0.0;
    fmc.mixRollOut            = 0.0;
    fmc.mixYawOut             = 0.0;
    fmc.mixCollOut            = 0.0;

    //Control mixing - not ported yet

    //FMC
    fmc.fmcPitchOn = true;
    fmc.fmcRollOn  = true;
    fmc.fmcYawOn   = true;
    fmc.fmcCollOn  = true;
    fmc.fmcTrimOn  = true;
    //Declared and its gate holding - set by fn_fmc
    fmc.fmcSasAvail     = false;
    fmc.fmcAttHoldAvail = false;
    //The other holds' and the flight director's - not ported yet
    //Force Trim
    fmc.forceTrimInterupted = false;
    fmc.forceTrimPosPitch   = 0.0;
    fmc.forceTrimPosRoll    = 0.0;
    fmc.forceTrimPosYaw     = 0.0;
    //Attitude Hold
    fmc.attHoldActive = false;
    //Its references, the altitude hold and the heading hold - not ported yet
}

}
