/* ----------------------------------------------------------------------------
Function: fuelLeak

Description:
    Drains damaged tanks. The hitpoint that damages a tank claims role
    "fuelTanks" at that tank's index, so a tank with no such hitpoint cannot
    leak. The rate ramps linearly from the onset threshold to full damage.

Parameters:
    heli  - The helicopter [Heli]
    frame - The frame's fuel, its tanks' masses changed in place [FuelFrame]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>

#include "functions/fuel/fuel.hpp"

namespace bmkhs {

void fuelLeak(const Heli& heli, FuelFrame& frame) {
    for (std::size_t i = 0; i < heli.fuelTanks.size(); ++i) {
        double& mass = frame.fuelMass[i];
        if (mass <= 0.0 || !fuelTankFitted(heli, heli.fuelTanks[i])) continue;

        const double damage = damageGet(heli, "fuelTanks", static_cast<int>(i));
        if (damage > TANK_LEAK_START_DMG) {
            const double frac = std::min((damage - TANK_LEAK_START_DMG) / (1 - TANK_LEAK_START_DMG), 1.0);
            mass -= std::min(TANK_LEAK_MAX_RATE_KGS * frac * frame.deltaTime, mass);
        }
    }
}

}
