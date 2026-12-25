/* ----------------------------------------------------------------------------
Function: massNameHas, massPylonMagazine

Description:
    massNameHas looks for one name inside another in any case, as
    BIS_fnc_inString does: how a pack's match finds its magazine or store.
    massPylonMagazine is what a pylon carries.

Parameters:
    name  - What is looked in [String]
    part  - What is looked for [String]
    heli  - The helicopter [Heli]
    pylon - Counted from 1 [Number]

Returns:
    It is in it [Boolean]; the magazine, "" for none [String]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>
#include <cctype>

namespace bmkhs {

bool massNameHas(std::string_view name, std::string_view part) {
    const auto same = [](char a, char b) { return std::tolower(static_cast<unsigned char>(a)) == std::tolower(static_cast<unsigned char>(b)); };
    return std::search(name.begin(), name.end(), part.begin(), part.end(), same) != name.end() || part.empty();
}

const std::string& massPylonMagazine(const Heli& heli, int pylon) {
    static const std::string none;
    const std::vector<std::string>& magazines = heli.sim.load.pylonMagazines;
    return (pylon >= 1 && static_cast<std::size_t>(pylon) <= magazines.size()) ? magazines[pylon - 1] : none;
}

}
