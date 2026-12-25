/* ----------------------------------------------------------------------------
Function: damageVariables

Description:
    Finishes the damage map. The entry fills heli.damagePoints first, from the
    aircraft's own hitpoints: each role's, in the order declared. Core adds what
    every aircraft has - an engine with no hitpoint shares the sim's hitengine,
    a rotor with none takes the sim's own - and says which it needs and misses.

    A role no hitpoint claims has no damage source, so that system runs
    undamaged.

    Hitpoints are kept in lower case, here and in Sim.hitPointDamage, as Arma
    matches them in any.

Parameters:
    heli   - The helicopter [Heli]
    config - Its class BMKHS_HeliSim. Read for numEngines only [Config]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/config/config.h"
#include "functions/core/core.h"
#include "functions/damage/damage.h"

#include <algorithm>
#include <cctype>

namespace bmkhs {

void damageVariables(Heli& heli, const Config& config) {
    auto& points = heli.damagePoints;
    for (auto& role : points) {
        for (std::string& hitPoint : role.second) {
            std::transform(hitPoint.begin(), hitPoint.end(), hitPoint.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        }
    }

    //No engine hitpoints - every engine shares the sim's hitengine.
    if (points["engines"].empty()) points["engines"].assign(static_cast<std::size_t>(std::max(getNumber(config, "numEngines"), 0.0)), "hitengine");
    //No rotor hitpoints - the sim's own, which every helicopter has.
    if (points["mainRotor"].empty()) points["mainRotor"] = {"hithrotor"};
    if (points["tailRotor"].empty()) points["tailRotor"] = {"hitvrotor"};

    //With no systems modelled Core keeps the transmission itself (systemsComponents), so it needs no hitpoint.
    if (heli.useSystems && points["transmission"].empty()) {
        utilConfigError(heli, "[BMKHS] DAMAGE CONFIG ERROR: no hitpoint declares role 'transmission'. That component cannot be damaged."
            " Add bmkhsRole = \"transmission\" to the hitpoint that represents it.");
    }

    heli.damage = Damage{};
    heli.partsLost.clear();
}

}
