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

        Airfoil airfoil{name, configRows<4>(getArray(a, "table")), configNumbers(getArray(a, "mach")), {}};
        //A section by Mach: {AoA, a CL for each, a CD for each}, held as a {AoA, CL, CD} table for each
        const std::size_t count = airfoil.mach.size();
        airfoil.machTables.resize(count);
        for (const ConfigValue& entry : getArray(a, "table")) {
            const ConfigArray* cells = std::get_if<ConfigArray>(&entry.value);
            if (count < 2 || !cells) continue;
            std::vector<double> row = configNumbers(*cells);
            row.resize(1 + (2 * count), 0.0);
            for (std::size_t m = 0; m < count; ++m) airfoil.machTables[m].push_back({row[0], row[1 + m], row[1 + count + m], 0.0});
        }
        const auto declared = std::find_if(airfoils.begin(), airfoils.end(), [&name](const Airfoil& other) { return other.name == name; });
        if (declared != airfoils.end()) {
            utilConfigError(heli, "[BMKHS] AIRFOIL CONFIG ERROR: '" + name + "' is declared more than once; the later one wins.");
            *declared = std::move(airfoil);
        } else {
            airfoils.push_back(std::move(airfoil));
        }
    }

    heli.airfoils = std::move(airfoils);
}

}
