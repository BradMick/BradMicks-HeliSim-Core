/* ----------------------------------------------------------------------------
Function: massUpdateStation

Description:
    Totals the mass carried on one wing station: the launcher, its remaining
    rounds, and the fuel in an external tank. What a store weighs comes from
    the aircraft's Stores table.

Parameters:
    heli      - The helicopter [Heli]
    stationNo - Station number, from 1 [Number]

Returns:
    Station mass, kg [Number]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>

namespace bmkhs {

double massUpdateStation(const Heli& heli, int stationNo) {
    const std::vector<int>& pylons = heli.mass.stations[stationNo - 1].pylons;

    //The store fitted to this station is whatever its first loaded pylon carries.
    std::string fitted;
    for (const int pylon : pylons) {
        fitted = massPylonMagazine(heli, pylon);
        if (!fitted.empty()) break;
    }
    if (fitted.empty()) return 0.0;

    const auto store = std::find_if(heli.mass.stores.begin(), heli.mass.stores.end(),
        [&fitted](const MassStore& entry) { return massNameHas(fitted, entry.match); });
    if (store == heli.mass.stores.end()) return 0.0;

    if (store->isTank) {
        for (const AuxTank& tank : heli.fuel.auxTanks) {
            if (tank.station == stationNo) return store->launcherMass + varNumber(heli, tank.varName + "Mass");
        }
        return store->launcherMass;
    }

    double rounds = 0.0;
    const std::vector<double>& ammo = heli.sim.load.pylonAmmo;
    for (const int pylon : pylons) {
        if (!massPylonMagazine(heli, pylon).empty() && static_cast<std::size_t>(pylon) <= ammo.size()) rounds += ammo[pylon - 1];
    }
    return store->launcherMass + (rounds * store->massPerRound);
}

}
