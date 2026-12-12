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

    stateAeroValues(heli);

    //Mass and Balance
    massUpdate(heli);

    //Engines
    engineUpdate(heli);

    //Transmission
    transmissionUpdate(heli);

    //Nr, from the RPM the transmission just published
    stateRtrRpm(heli);

    //Flight Model
    coreUpdateFlightModel(heli);

    //Wheels - after the flight model's forces, before the state goes out
    //suspensionUpdate - not ported yet
    //Core's rigid body - after every force of the frame
    rigidBodyUpdate(heli);

    //The other modules follow here as they are ported, in fn_coreUpdate's order
}

}

void coreUpdate(int heli, double deltaTime) {
    bmkhs::Heli& helicopter = bmkhs::coreHeli(heli);
    if (!helicopter.initialised || !helicopter.configured) return;

    bmkhs::coreUpdate(helicopter, deltaTime);
}
