/* ----------------------------------------------------------------------------
Function: fuelVariables

Description:
    Loads the fuel tanks the aircraft declares: where each is, what it holds and
    its role. How much fuel is aboard is the sim's, where it has its own - DCS.

    Transfer, leaks and crossfeed are not ported yet.

Parameters:
    heli   - The helicopter [Heli]
    config - Its class BMKHS_HeliSim [Config]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/config/config.h"
#include "functions/core/core.h"

#include <algorithm>
#include <cctype>

namespace bmkhs {

void fuelVariables(Heli& heli, const Config& config) {
    std::vector<FuelTank> tanks;

    const int numFuelTanks = static_cast<int>(getNumber(config, "numFuelTanks"));
    const Config* declared = configClass(config, "FuelTanks");
    for (int i = 1; declared && i <= numFuelTanks; ++i) {
        const Config* t = configClass(*declared, std::string("FuelTank") + (i > 9 ? "" : "0") + std::to_string(i));
        if (!t) continue;
        FuelTank tank;
        tank.variableName = getText(*t, "variableName");
        tank.role         = getText(*t, "role");
        std::transform(tank.role.begin(), tank.role.end(), tank.role.begin(),
            [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        tank.capacity = getNumber(*t, "capacity");
        const std::vector<double> arm = configNumbers(getArray(*t, "arm"));
        if (arm.size() == 3) tank.arm = frameDeclaredPosition(heli, Vec3{arm[0], arm[1], arm[2]});
        tanks.push_back(tank);
    }

    heli.fuelTanks = tanks;
}

}
