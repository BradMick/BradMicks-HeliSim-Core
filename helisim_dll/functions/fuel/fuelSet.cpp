/* ----------------------------------------------------------------------------
Function: fuelSet

Description:
    Distributes the sim's fuel fraction across the aircraft's tanks and
    publishes the resulting per-tank masses.

    Internal capacity fills first; whatever is left over goes to the auxiliary
    tanks actually fitted. Each tank takes a share of the load proportional to
    its own capacity. An uninstalled removable tank holds nothing.

    A sim that owns the mass owns the fuel, as DCS does: nothing is done.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>

namespace bmkhs {

void fuelSet(Heli& heli) {
    if (heli.sim.massGiven) return;
    const std::vector<AuxTank>& auxTanks = heli.fuel.auxTanks;

    //Capacity, counting only the tanks that are fitted
    std::vector<double> fuelCapacity;
    std::vector<double> auxCapacity;
    double maxInt = 0.0;
    double maxExt = 0.0;
    for (const FuelTank& tank : heli.fuelTanks) {
        fuelCapacity.push_back(fuelTankFitted(heli, tank) ? tank.capacity : 0.0);
        maxInt += fuelCapacity.back();
    }
    for (const AuxTank& tank : auxTanks) {
        auxCapacity.push_back(fuelAuxPresent(heli, tank) ? tank.capacity : 0.0);
        maxExt += auxCapacity.back();
    }

    const double maxTot = maxInt + maxExt;
    if (maxTot <= 0.0) return;

    //Internal fills first; the aux tanks get whatever is above internal capacity.
    const double tot         = maxTot * heli.sim.fuel;
    const double intFuelMass = std::min(tot, maxInt);
    const double extFuelMass = std::min(std::max(0.0, tot - intFuelMass), maxExt);

    double actual = 0.0;
    for (std::size_t i = 0; i < fuelCapacity.size(); ++i) {
        const double mass = (maxInt > 0.0) ? intFuelMass * (fuelCapacity[i] / maxInt) : 0.0;
        varSet(heli, heli.fuelTanks[i].varName + "Mass", mass);
        actual += mass;
    }
    for (std::size_t i = 0; i < auxCapacity.size(); ++i) {
        const double mass = (maxExt > 0.0) ? extFuelMass * (auxCapacity[i] / maxExt) : 0.0;
        varSet(heli, auxTanks[i].varName + "Mass", mass);
        actual += mass;
    }

    varSet(heli, "bmkhs_totFuelMass", actual);
    varSet(heli, "bmkhs_maxTotFuelMass", maxTot);
}

}
