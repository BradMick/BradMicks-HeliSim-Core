/* ----------------------------------------------------------------------------
Function: coreUpdate

Description:
    Updates all of the modules core functions. Runs the whole frame for one
    helicopter. Does nothing until the helicopter is initialised and configured.

Parameters:
    heli      - The helicopter [Heli]
    deltaTime - Frame time, s. The caller's, as the DLL reads no sim's clock [Number]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/core/core.h"

#include <algorithm>

namespace bmkhs {

void coreUpdate(Heli& heli, double deltaTime) {
    //Last frame's forces have been taken
    heli.force  = Vec3{};
    heli.moment = Vec3{};
    heli.dbgForces.clear();

    //Repair - before the idle gate: a shut-down aircraft is repaired with nobody aboard
    //repair - not ported yet

    //Idle gate - no player aboard and nothing left running
    const bool engineRunning = std::any_of(heli.engineRuntime.begin(), heli.engineRuntime.end(),
        [](const EngineRuntime& engine) { return engine.engState != EngState::off; });
    if (!heli.sim.crewHasPlayer
        && !engineRunning
        && heli.state.rtrRpm <= 0.01
        && !heli.systems.apuOn
        && !heli.systems.battBusOn) {
        //The frame clock keeps running: the wheels need the frame time, and the first frame awake does not see the whole wait
        stateDeltaTime(heli, deltaTime);
        //The wheels hold a parked aircraft; Core's rigid body has it until they do
        //suspensionUpdate - not ported yet
        rigidBodyUpdate(heli);
        return;
    }

    stateDeltaTime(heli, deltaTime);

    //Environment
    environment(heli);

    //State
    stateVelocities(heli);
    stateAccelerations(heli);
    stateAltitude(heli);

    //G-stress fatigue
    //damageGStress - not ported yet

    //Input
    //trimUpdate, fmc - not ported yet
    inputUpdate(heli);

    stateAeroValues(heli);

    //Fuel
    //fuelUpdate, fuelMgmtUpdate - not ported yet

    //Mass and Balance
    massUpdate(heli);

    //Engines
    engineUpdate(heli);

    //Transmission
    transmissionUpdate(heli);

    //Nr, from the RPM the transmission just published
    stateRtrRpm(heli);

    //Systems
    //systemsUpdate - not ported yet

    //Flight Model
    coreUpdateFlightModel(heli);

    //Wheels - after the flight model's forces, before the state goes out
    //suspensionUpdate - not ported yet
    //Core's rigid body - after every force of the frame
    rigidBodyUpdate(heli);

    //Flight log - to Core's log, for analysis
    debugFlightLog(heli);

    //The rest of fn_coreUpdate is the sim's: damageEffects' camera shake, the network, the displays and the debug readouts
}

}

void coreUpdate(int heli, double deltaTime) {
    bmkhs::Heli& helicopter = bmkhs::coreHeli(heli);
    if (!helicopter.initialised || !helicopter.configured) return;

    bmkhs::coreUpdate(helicopter, deltaTime);
}
