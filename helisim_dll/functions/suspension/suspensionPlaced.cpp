/* ----------------------------------------------------------------------------
Function: suspensionPlaced

Description:
    An aircraft the entry has just sat on its wheels starts at rest there, at
    static compression. The placing itself needs the sim's ground under each
    wheel, so it is the entry's (Arma's fn_suspensionPlace).

    engineSeedRunning calls it before anything asks whether the aircraft is on
    the ground, and suspensionUpdate on any other. Once only.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include "functions/suspension/suspension.hpp"

namespace bmkhs {

void suspensionPlaced(Heli& heli) {
    Suspension& suspension = heli.suspension;
    if (suspension.wheels.empty() || suspension.suspPlaced) return;
    suspension.suspPlaced = true;
    if (!heli.sim.wheelsPlaced) return;

    //At rest and at static compression, so the wheels take over with nothing to settle
    for (std::size_t i = 0; i < suspension.wheels.size(); ++i) suspension.wheelCompression[i] = suspension.wheels[i].sag;

    //Held here until the mission's long frames have passed, then straight into the rest hold with the brake on
    suspension.suspHeldPose   = SuspHeldPose{heli.sim.posWorld, heli.sim.vectorDir, heli.sim.vectorUp};
    suspension.suspSleepMass  = (heli.mass.gwt > 0.0) ? heli.mass.gwt : heli.sim.mass;
    suspension.suspLoadSteady = 0.0;
    suspension.suspLoadUntil  = coreMission().missionTime + SUSP_LOAD_MAX_TIME;
}

}
