/* ----------------------------------------------------------------------------
Function: wingUpdate

Description:
    Applies the aerodynamic forces of every lifting surface the aircraft
    declares - wings, fins and the stabilator.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>
#include <string_view>

#include "functions/core/core.hpp"
#include "functions/damage/gStress.hpp"

namespace bmkhs {

void wingUpdate(Heli& heli) {
    //Surfaces gone with the tail structure (damageGStress)
    static constexpr std::string_view stabilatorWings[] = GSTRESS_WINGS_STABILATOR;
    static constexpr std::string_view finWings[]        = GSTRESS_WINGS_FIN;
    const auto lost = [&heli](const char* part) {
        return std::find(heli.partsLost.begin(), heli.partsLost.end(), part) != heli.partsLost.end();
    };
    const bool stabilatorLost = lost("stabilator");
    const bool finLost        = lost("verticalFin");

    for (std::size_t i = 0; i < heli.wings.size(); ++i) {
        const Wing& surface = heli.wings[i];
        std::string name = surface.name;
        std::transform(name.begin(), name.end(), name.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        const bool gone = (stabilatorLost && std::find(std::begin(stabilatorWings), std::end(stabilatorWings), name) != std::end(stabilatorWings))
                       || (finLost && std::find(std::begin(finWings), std::end(finWings), name) != std::end(finWings));
        if (gone) continue;

        wing(heli, static_cast<int>(i), surface);
    }
}

}
