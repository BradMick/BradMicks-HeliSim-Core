/* ----------------------------------------------------------------------------
Function: fmcAttitudeHoldEnable

Description:
    Engages the attitude hold where the aircraft is, on the sub-mode fmcAttitudeHold has
    chosen, or releases it.

Parameters:
    heli    - The helicopter [Heli]
    byPilot - From the pilot's key, which neither engages nor releases an always-on hold [Boolean]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/fmc/fmc.h"

#include "functions/core/core.h"

namespace bmkhs {

void fmcAttitudeHoldEnable(Heli& heli, bool byPilot) {
    Fmc& fmc = heli.fmc;
    if (!fmc.attitudeHold) return;
    //Always on - the pilot's keys neither engage nor release it
    if (byPilot && fmc.attitudeHold->alwaysOn == 1) return;

    if (fmc.attHoldActive) {
        fmc.attHoldActive = false;
        utilNotify(heli, "holdModeDisengaged");
        return;
    }
    //References for the sub-mode fmcAttitudeHold has already chosen - one rule for both
    switch (fmc.attHoldSubMode) {
        case AttSubMode::pos:
            fmc.attHoldDesiredPos = heli.sim.pos;
            break;
        case AttSubMode::vel:
            fmc.attHoldDesiredVel = {-heli.state.velModelSpaceNoWind.x, heli.state.velModelSpaceNoWind.y};
            break;
        case AttSubMode::spd:
            //Airspeed captured once it settles
            fmc.attHoldSpdPending = true;
            [[fallthrough]];
        case AttSubMode::att:
            fmc.attHoldDesiredAtt = {heli.sim.pitch, heli.sim.bank};
            break;
    }
    fmc.attHoldActive = true;
}

}