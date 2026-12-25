/* ----------------------------------------------------------------------------
Function: fmcAltitudeHoldEnable

Description:
    Engages the altitude hold on the present altitude, near level flight, or releases it.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/fmc/fmc.h"

#include "functions/core/core.h"

#include <algorithm>
#include <cmath>

#include "functions/core/core.hpp"

namespace bmkhs {

void fmcAltitudeHoldEnable(Heli& heli) {
    Fmc& fmc = heli.fmc;
    if (!fmc.altitudeHold) return;
    const AltitudeHold& alt = *fmc.altitudeHold;

    if (!fmc.altHoldActive) {
        double curAltAGL = heli.sim.posASL.z - std::max(heli.sim.terrainHeightASL, 0.0);
        if (curAltAGL > 50.0) curAltAGL = std::round(curAltAGL);
        //Engages only near level flight
        if (std::abs(heli.state.velClimb) <= alt.engageFpm * FPM_TO_MPS) {
            //Where the collective was, to tell when the pilot moves it
            fmc.altHoldCollRef = heli.input.collectiveOutput;
            //Radar below its height and speed, barometric otherwise
            if (curAltAGL < alt.radBelowFt * FEET_TO_METERS && heli.state.gndSpeed < alt.radBelowKts * KNOTS_TO_MPS) {
                fmc.altHoldDesiredAlt = curAltAGL;
                fmc.altHoldSubMode    = AltSubMode::rad;
            } else {
                fmc.altHoldDesiredAlt = std::round(heli.sim.posASL.z);
                fmc.altHoldSubMode    = AltSubMode::bar;
            }
            fmc.altHoldActive = true;
        }
    } else {
        //Reset the desired altitude and de-activate altitude hold
        fmc.altHoldDesiredAlt = 0.0;
        fmc.altHoldActive     = false;
        fmc.altHoldCollRef    = 0.0;
        utilNotify(heli, "holdModeDisengaged");
    }
}

}