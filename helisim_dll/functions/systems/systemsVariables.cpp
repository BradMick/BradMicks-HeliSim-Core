/* ----------------------------------------------------------------------------
Function: systemsVariables

Description:
    Seeds the aircraft's systems, cold and dark: the crew turns it on. What the
    pack declares comes with controlsVariables and systemsComponents.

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

        //Switch states - the crew turns it on.
        varSeed(heli, "bmkhs_battSwitchOn", false, true);

        //Electrical - cold and dark. With systems the crew brings the buses up; without them
        //they come on with everything else when the aircraft wakes.
        systems.battBusOn = false;
        systems.acBusOn   = false;
        systems.dcBusOn   = false;

        //APU - an aircraft with no systems has no APU to be on, so it reads OFF.
        varSeed(heli, "bmkhs_apuBtnOn", false, true);
        varSeed(heli, "bmkhs_apuRpm_pct", 0.0, true);
        systems.apuOn = false;

        //Bleed air defaults available without systems, so nothing that needs it is blocked.
        systems.pneuAvail = !heli.useSystems;

        //Pressure comes up with the aircraft too, so it reads zero until then. The accumulator starts full.
        systems.priHydPsi  = 0.0;
        systems.utilHydPsi = 0.0;
        varSeed(heli, "bmkhs_accHydPsi", 3000.0, true);
    }

    varSeed(heli, "bmkhs_apuFuelAvail", true, true);
    varSeed(heli, "bmkhs_emerHydOn", false, true);
    //Latched by a start begun with the rotor brake set; cleared only by the brake coming off.
    systems.rtrBrkStartLatch = false;
    //A running engine is a bleed air source, alongside the APU.
    systems.engBleedAvail = false;
    //The opposite of the APU's cold start, so the first frame reports its state.
    systems.apuOnLast = true;
}

}
