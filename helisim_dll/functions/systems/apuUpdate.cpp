/* ----------------------------------------------------------------------------
Function: apu

Description:
    What the APU does besides supplying power, which is the component graph's:
    burns its fuel, drops out without it, and reports when its state changes.

Parameters:
    heli      - The helicopter [Heli]
    deltaTime - Frame time, s [Number]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>

#include "functions/core/core.hpp"

namespace bmkhs {

void apu(Heli& heli, double deltaTime) {
    Systems& systems = heli.systems;
    const bool apuOn = systems.apuOn;

    //Draws its own fuel from its own tank; no tanks modelled is always fuel.
    const auto unit = std::find_if(systems.sysProducers.begin(), systems.sysProducers.end(),
        [](const SystemComponent& c) { return c.damageRole == "apu"; });
    if (unit != systems.sysProducers.end() && !heli.fuelTanks.empty()) {
        //An armed fire handle closes the APU's fuel while DC is up.
        const bool shut = systems.dcBusOn && controlIndex(heli, "apuFireHandle") >= 0 && varTrue(heli, "bmkhs_apuFireHandleOn");
        const std::string massVar = unit->fuelTank + "Mass";
        const double mass = (unit->fuelTank.empty() || shut) ? 0.0 : varNumber(heli, massVar);
        if (apuOn && mass > EPSILON) varSet(heli, massVar, std::max(mass - (unit->fuelFlow * deltaTime), 0.0));
        varSet(heli, "bmkhs_apuFuelAvail", mass > EPSILON);
    }

    //Stopped, or no fuel: it drops out and needs a fresh press to restart.
    if (varTrue(heli, "bmkhs_apuBtnOn") && (!varTrue(heli, "bmkhs_apuFuelAvail") || (!apuOn && systems.apuOnLast))) {
        controlSet(heli, "apuBtn", 0);
    }

    //What the cockpit shows is the aircraft's business. Core reports the change.
    if (apuOn != systems.apuOnLast) {
        systems.apuOnLast = apuOn;
        utilNotify(heli, "apuStateChanged");
    }
}

}
