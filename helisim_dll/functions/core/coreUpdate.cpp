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

namespace bmkhs {

void coreUpdate(Heli& heli, double deltaTime) {
    //Last frame's forces have been taken
    heli.force  = Vec3{};
    heli.moment = Vec3{};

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

    //The other modules follow here as they are ported, in fn_coreUpdate's order
}

}

void coreUpdate(int heli, double deltaTime) {
    bmkhs::Heli& helicopter = bmkhs::coreHeli(heli);
    if (!helicopter.initialised || !helicopter.configured) return;

    bmkhs::coreUpdate(helicopter, deltaTime);
}
