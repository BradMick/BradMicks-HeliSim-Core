/* ----------------------------------------------------------------------------
Function: trimForceRelease

Description:
    Force trim switch released. Captures the current attitude, velocity and
    heading as the new hold references and re-arms the hold modes.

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

    Fmc& fmc                = heli.fmc;
    fmc.forceTrimInterupted = false;
    fmc.attHoldDesiredPos   = heli.sim.pos;
    fmc.attHoldDesiredVel   = {-heli.sim.velocityModelSpace.x, heli.sim.velocityModelSpace.y};
    fmc.attHoldDesiredAtt   = {heli.sim.pitch, heli.sim.bank};
    //Airspeed hold - captured once the speed settles
    fmc.attHoldSpdPending   = true;
    fmc.hdgHoldDesiredHdg   = heli.sim.direction;
    //A centred ball is aerodynamic trim, which is what the heading hold's yaw and trn sub-modes are for
    fmc.hdgHoldDesiredSideslip = 0.0;
    trimForceSet(heli);
    inputCenterTrimMode(heli);
}

}
