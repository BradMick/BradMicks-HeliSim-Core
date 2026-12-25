/* ----------------------------------------------------------------------------
Function: armaLoad, armaDamage, armaVars, armaLimits

Description:
    What the SQF tells the DLL when it changes, and not every frame:
      armaLoad   - what is aboard, for the weight and balance (fn_dllLoad)
      armaDamage - the hitpoints' damage
      armaVars   - variables something other than Core has written on the aircraft:
                   a pack's fire handle, a tank fitted, a channel switched off
      armaLimits - the torque and Nr limits, which a pack may change in flight

Parameters:
    id    - The SQF's number for the aircraft [Number]
    given - armaLoad:   [seats occupied, equipment phases, empty mass variants' phases,
                        [[magazine, rounds], ...], pylon magazines, pylon ammo]
            armaDamage: [[hitpoint, damage], ...]
            armaVars:   [[name, value], ...]
            armaLimits: [nrLimits, [each engine's tqLimits]]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/arma/arma.h"
#include "functions/core/core.h"

namespace bmkhs {

namespace {

const ConfigArray& list(const ConfigArray& array, std::size_t i) {
    static const ConfigArray none;
    const ConfigArray* inner = i < array.size() ? std::get_if<ConfigArray>(&array[i].value) : nullptr;
    return inner ? *inner : none;
}
double number(const ConfigArray& array, std::size_t i) {
    const double* value = i < array.size() ? std::get_if<double>(&array[i].value) : nullptr;
    return value ? *value : 0.0;
}
std::string text(const ConfigArray& array, std::size_t i) {
    const std::string* value = i < array.size() ? std::get_if<std::string>(&array[i].value) : nullptr;
    return value ? *value : std::string();
}

}

void armaLoad(int id, const ConfigArray& given) {
    SimLoad& load = coreHeli(id).sim.load;
    load = SimLoad{};
    for (const double occupied : configNumbers(list(given, 0))) load.seatOccupied.push_back(occupied > 0.5);
    load.equipmentPhase    = configNumbers(list(given, 1));
    load.emptyVariantPhase = configNumbers(list(given, 2));
    const ConfigArray& magazines = list(given, 3);
    for (std::size_t i = 0; i < magazines.size(); ++i) load.magazines.emplace_back(text(list(magazines, i), 0), number(list(magazines, i), 1));
    const ConfigArray& pylons = list(given, 4);
    for (std::size_t i = 0; i < pylons.size(); ++i) load.pylonMagazines.push_back(text(pylons, i));
    load.pylonAmmo = configNumbers(list(given, 5));
}

void armaDamage(int id, const ConfigArray& given) {
    Heli& heli = coreHeli(id);
    for (std::size_t i = 0; i < given.size(); ++i) {
        std::string hitPoint = text(list(given, i), 0);
        for (char& c : hitPoint) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        heli.sim.hitPointDamage[hitPoint] = number(list(given, i), 1);
    }
}

void armaVars(int id, const ConfigArray& given) {
    Heli& heli = coreHeli(id);
    for (std::size_t i = 0; i < given.size(); ++i) {
        const ConfigArray& pair = list(given, i);
        const std::string name  = text(pair, 0);
        if (name.empty() || pair.size() < 2) continue;
        if (const std::string* words = std::get_if<std::string>(&pair[1].value)) {
            varSet(heli, name, *words);
        } else if (std::holds_alternative<double>(pair[1].value)) {
            //Arma's true comes as 1: a truth stays one
            const double value = number(pair, 1);
            if (std::holds_alternative<bool>(varGet(heli, name)) && (value == 0.0 || value == 1.0)) varSet(heli, name, value != 0.0);
            else varSet(heli, name, value);
        }
    }
}

void armaLimits(int id, const ConfigArray& given) {
    Heli& heli    = coreHeli(id);
    heli.nrLimits = configNumbers(list(given, 0));
    const ConfigArray& engines = list(given, 1);
    for (std::size_t e = 0; e < engines.size() && e < heli.engines.size(); ++e) heli.engines[e].tqLimits = configRows<3>(list(engines, e));
}

}