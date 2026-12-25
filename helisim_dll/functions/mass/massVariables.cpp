/* ----------------------------------------------------------------------------
Function: massVariables

Description:
    Loads the mass and balance configuration - the datum, the empty aircraft
    and the seat, station, magazine, store and equipment tables. The tanks are
    fuelVariables'.

Parameters:
    heli   - The helicopter [Heli]
    config - Its class BMKHS_HeliSim [Config]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

namespace bmkhs {

void massVariables(Heli& heli, const Config& config) {
    Mass mass;

    const auto position = [](const Config& entry, const char* name) {
        const std::vector<double> v = configNumbers(getArray(entry, name));
        return (v.size() >= 3) ? Vec3{v[0], v[1], v[2]} : (v.size() == 2) ? Vec3{v[0], v[1], 0.0} : Vec3{};
    };
    //Class names are padded to two digits: Seat01, Store01
    const auto entries = [&config](const char* table, const std::string& prefix, const char* count) {
        std::vector<const Config*> out;
        const int n = static_cast<int>(getNumber(config, count));
        for (int i = 1; i <= n; ++i) out.push_back(&configPath(configPath(config, table), prefix + (i > 9 ? "" : "0") + std::to_string(i)));
        return out;
    };

    mass.fsDatum       = getNumber(config, "fsDatum");
    mass.comCorrection = position(config, "comCorrection");
    mass.emptyMass     = getNumber(config, "emptyMass");
    mass.emptyMom      = getNumber(config, "emptyMom");
    mass.maxGrossMass  = getNumber(config, "maxGrossMass");
    for (const std::unique_ptr<Config>& variant : configPath(config, "EmptyMassVariants").classes) {
        mass.emptyMassVariants.push_back({getText(*variant, "animation"), getNumber(*variant, "phase"), getNumber(*variant, "mass"),
            getNumber(*variant, "moment")});
    }

    for (const Config* seat : entries("Seats", "Seat", "numSeats")) mass.seats.push_back({position(*seat, "arm"), getNumber(*seat, "mass")});
    for (const Config* station : entries("Stations", "Station", "numStations")) {
        MassStation entry{position(*station, "arm"), {}};
        for (const double pylon : configNumbers(getArray(*station, "pylons"))) entry.pylons.push_back(static_cast<int>(pylon));
        mass.stations.push_back(std::move(entry));
    }
    for (const Config* magazine : entries("Magazines", "Mag", "numMagazines")) {
        mass.magazines.push_back({getText(*magazine, "match"), position(*magazine, "arm"), getNumber(*magazine, "massPerRound")});
    }
    for (const Config* store : entries("Stores", "Store", "numStores")) {
        mass.stores.push_back({getText(*store, "match"), getNumber(*store, "launcherMass"), getNumber(*store, "massPerRound"),
            getNumber(*store, "isTank") > 0});
    }
    //Parts fitted or removed by the aircraft's own animation sources
    for (const Config* part : entries("Equipment", "Equipment", "numEquipment")) {
        mass.equipment.push_back({getText(*part, "animation"), getNumber(*part, "installedPhase"), getNumber(*part, "mass"),
            position(*part, "arm")});
    }

    heli.mass = std::move(mass);
}

}
