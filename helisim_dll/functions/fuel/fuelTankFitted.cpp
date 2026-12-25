/* ----------------------------------------------------------------------------
Function: fuelTankFitted, fuelAuxPresent

Description:
    Whether a tank is on the aircraft: a removable fuel tank while its Installed
    variable says so, an aux tank while a pylon of its station carries one.

Parameters:
    heli - The helicopter [Heli]
    tank - The tank [FuelTank, AuxTank]

Returns:
    It is [Boolean]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>

namespace bmkhs {

bool fuelTankFitted(const Heli& heli, const FuelTank& tank) {
    return !tank.removable || varTrue(heli, tank.varName + "Installed");
}

bool fuelAuxPresent(const Heli& heli, const AuxTank& tank) {
    if (tank.station < 1 || static_cast<std::size_t>(tank.station) > heli.mass.stations.size()) return false;
    const std::vector<int>& pylons = heli.mass.stations[tank.station - 1].pylons;
    return std::any_of(pylons.begin(), pylons.end(), [&heli](int pylon) { return massNameHas(massPylonMagazine(heli, pylon), "auxTank"); });
}

}
