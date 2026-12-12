/* ----------------------------------------------------------------------------
Function: systemsVariables

Description:
    Seeds the aircraft's systems. Only the part the engine and the idle gate
    read and write is here - the buses, the APU, bleed air, hydraulic pressure,
    the rotor brake's start latch and engine bleed. The rest comes with the
    systems' own functions.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

namespace bmkhs {

void systemsVariables(Heli& heli) {
    Systems& systems = heli.systems;

    if (!systems.systemsInitialised) {
        systems.systemsInitialised = true;

        //Electrical - cold and dark. With systems the crew brings the buses up; without them
        //they come on with everything else when the aircraft wakes.
        systems.battBusOn = false;
        systems.acBusOn   = false;
        systems.dcBusOn   = false;

        //APU - an aircraft with no systems has no APU to be on, so it reads OFF.
        systems.apuOn = false;

        //Bleed air defaults available without systems, so nothing that needs it is blocked.
        systems.pneuAvail = !heli.useSystems;

        //Pressure comes up with the aircraft too, so it reads zero until then.
        systems.priHydPsi  = 0.0;
        systems.utilHydPsi = 0.0;
    }

    //Latched by a start begun with the rotor brake set; cleared only by the brake coming off.
    systems.rtrBrkStartLatch = false;
    //A running engine is a bleed air source, alongside the APU.
    systems.engBleedAvail = false;
}

}
