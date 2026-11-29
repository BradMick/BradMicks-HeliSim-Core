/* ----------------------------------------------------------------------------
Function: airfoilVariables

Description:
    Loads the aircraft's airfoil sections by name, so a rotor or wing names the
    section it uses rather than pointing at a position in a list.

Parameters:
    heli   - The helicopter [Heli]
    config - The aircraft's class BMKHS_HeliSim [Config]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/util/util.h"

#include <algorithm>
#include <cstdio>

namespace bmkhs {

void airfoilVariables(Heli& heli, const Config& config) {
    std::vector<Airfoil> airfoils;

    const int numAirfoils = static_cast<int>(getNumber(config, "numAirfoils"));
    for (int i = 1; i <= numAirfoils; ++i) {
        char className[16];
        std::snprintf(className, sizeof(className), "Airfoil%02d", i);
        const Config& a = configPath(configPath(config, "Airfoils"), className);
        const std::string& name = getText(a, "name");
        if (name.empty()) {
            utilConfigError(heli, "[BMKHS] AIRFOIL CONFIG ERROR: Airfoil" + std::to_string(i) + " has no name and cannot be referenced.");
            continue;
        }

        AirfoilTable table = configRows<3>(getArray(a, "table"));
        const auto declared = std::find_if(airfoils.begin(), airfoils.end(), [&name](const Airfoil& other) { return other.name == name; });
        if (declared != airfoils.end()) {
            utilConfigError(heli, "[BMKHS] AIRFOIL CONFIG ERROR: '" + name + "' is declared more than once; the later one wins.");
            declared->table = std::move(table);
        } else {
            airfoils.push_back(Airfoil{name, std::move(table)});
        }
    }

    heli.airfoils = std::move(airfoils);
}

}
