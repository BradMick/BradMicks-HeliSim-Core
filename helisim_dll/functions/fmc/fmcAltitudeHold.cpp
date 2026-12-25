/* ----------------------------------------------------------------------------
Function: fmcAltitudeHold

Description:
    Altitude hold on the collective: radar below its height and speed, barometric
    otherwise. It drops at its torque limit and when the pilot moves the collective.

Parameters:
    heli - The helicopter [Heli]
    on   - Declared and its gate holding [Boolean]

Returns:
    The collective it adds [Number]
---------------------------------------------------------------------------- */
#include "functions/fmc/fmc.h"

#include "functions/core/core.h"

#include <algorithm>

#include "fmc.hpp"
#include "functions/core/core.hpp"

namespace bmkhs {

double fmcAltitudeHold(Heli& heli, bool on) {
    Fmc& fmc = heli.fmc;
    if (!fmc.altitudeHold) return 0.0;
    AltitudeHold& alt = *fmc.altitudeHold;

    const double deltaTime   = heli.state.deltaTime;
    const double curAltMSL   = heli.sim.posASL.z;
    //ASLToAGL: over the ground, or the water
    const double curAltAGL   = curAltMSL - std::max(heli.sim.terrainHeightASL, 0.0);
    const AltSubMode subMode = fmc.altHoldSubMode;
    double output            = 0.0;
    double tq                = 0.0;
    for (const EngineRuntime& runtime : heli.engineRuntime) tq = std::max(tq, runtime.engPctTq);

    //At the torque limit, de-activate altitude hold and don't allow its activation until below it
    if (tq >= alt.dropAboveTq) {
        fmc.altHoldActive = false;
        pidReset(alt.rad);
        pidReset(alt.bar);
    }

    if (on && fmc.altHoldActive) {
        //If the pilot is intentionally trying to change altitude, de-activate altitude
        //hold and allow them to do so
        const double coll = heli.input.collectiveOutput;
        if (coll >= fmc.altHoldCollRef * (1.0 + alt.collBand) || coll <= fmc.altHoldCollRef * (1.0 - alt.collBand)) {
            fmc.altHoldActive = false;
            utilNotify(heli, "holdModeDisengaged");
        }

        //Radar below its height and speed, barometric otherwise
        const bool low = curAltAGL < alt.radBelowFt * FEET_TO_METERS && heli.state.gndSpeed < alt.radBelowKts * KNOTS_TO_MPS;
        fmc.altHoldSubMode = low ? AltSubMode::rad : AltSubMode::bar;

        //Beep - a tap steps, held moves at the rate, then the fast rate
        if (alt.beep.size() >= 4 && fmc.altBeepHeld) {
            AltBeepHeld& held    = *fmc.altBeepHeld;
            const double heldFor = coreMission().missionTime - held.pressed - FMC_ALT_BEEP_HOLD_S;
            double moveFt        = 0.0;
            if (!held.stepped) {
                moveFt       = alt.beep[0];
                held.stepped = true;
            }
            if (heldFor > 0.0) moveFt += (heldFor > alt.beep[3] ? alt.beep[2] : alt.beep[1]) * deltaTime;
            fmc.altHoldDesiredAlt += held.sign * moveFt * FEET_TO_METERS;
        }

        //Radar altitude hold uses AGL altitude, barometric the ASL altitude
        if (subMode == AltSubMode::rad) output = pidRun(alt.rad, deltaTime, 0.0, curAltAGL - fmc.altHoldDesiredAlt);
        else                            output = pidRun(alt.bar, deltaTime, 0.0, curAltMSL - fmc.altHoldDesiredAlt);
    } else {
        pidReset(alt.rad);
        pidReset(alt.bar);
    }

    return output;
}

}