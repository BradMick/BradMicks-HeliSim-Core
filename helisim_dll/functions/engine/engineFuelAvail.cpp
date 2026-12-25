/* ----------------------------------------------------------------------------
Function: engineFuelAvail

Description:
    Each engine's fuel pump: draws its flow from the tank the crossfeed selects and
    reports whether it has fuel. An armed fire handle shuts it off.

    Where the sim owns the fuel, as DCS does, its entry has said whether there
    is any (dcsFuelBurn), and that stands.

Parameters:
    heli      - The helicopter [Heli]
    deltaTime - Frame time [Number]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>

#include "functions/core/core.hpp"
#include "functions/engine/engine.hpp"

namespace bmkhs {

void engineFuelAvail(Heli& heli, double deltaTime) {
    if (heli.sim.massGiven) return;

    //No tanks modelled - always fuel.
    if (heli.fuelTanks.empty()) {
        for (EngineRuntime& runtime : heli.engineRuntime) runtime.engFuelAvail = true;
        return;
    }

    const double missionTime = coreMission().missionTime;
    const auto crossfeed     = heli.fuel.crossfeedSources.find(varText(heli, "bmkhs_crossfeedMode"));
    for (std::size_t e = 0; e < heli.engineRuntime.size(); ++e) {
        EngineRuntime& runtime = heli.engineRuntime[e];

        //Its own selector's position if it has one, else the crossfeed position's source
        std::string tank;
        if (e < heli.fuel.engFuelSelectors.size() && !heli.fuel.engFuelSelectors[e].control.empty()) {
            const FuelSelector& selector = heli.fuel.engFuelSelectors[e];
            const double position        = varNumber(heli, "bmkhs_" + selector.control + "Idx");
            if (position >= 0.0 && position < static_cast<double>(selector.sources.size())) tank = selector.sources[static_cast<std::size_t>(position)];
        } else if (crossfeed != heli.fuel.crossfeedSources.end() && e < crossfeed->second.size()) {
            tank = crossfeed->second[e];
        }

        //An armed fire handle closes this engine's fuel while DC is up.
        const std::string handle = "eng" + std::to_string(e + 1) + "FireHandle";
        const bool shut   = heli.systems.dcBusOn && heli.controls.ctrlIndex.contains(handle) && varTrue(heli, "bmkhs_" + handle + "On");
        const double mass = (tank.empty() || shut) ? 0.0 : varNumber(heli, tank + "Mass");
        const bool has    = mass > EPSILON;

        if (has && runtime.engState == EngState::on) varSet(heli, tank + "Mass", std::max(mass - (runtime.engFuelFlow * deltaTime), 0.0));

        //Starved once the tank has been dry for the grace period.
        double& since = runtime.engStarvedSince;
        if (has) since = -1.0; else if (since < 0.0) since = missionTime;
        runtime.engFuelAvail = since < 0.0 || (missionTime - since) < FUEL_STARVE_GRACE_SEC;
    }
}

}
