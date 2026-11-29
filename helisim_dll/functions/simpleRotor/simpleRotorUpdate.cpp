/* ----------------------------------------------------------------------------
Function: simpleRotorUpdate

Description:
    Runs every simple rotor the aircraft declares. A rotor is destroyed past
    RTR_DMG_THRESH on its own damage role, and a tail rotor with the fin or
    the tailboom gone.

    The rotor's sounds and shake, rotorEffects in the SQF, are the sim's.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/damage/damage.h"

#include <algorithm>

#include "functions/core/core.hpp"
#include "functions/rotor/rotor.hpp"

namespace bmkhs {

void simpleRotorUpdate(Heli& heli) {
    const bool tailGone = std::any_of(heli.partsLost.begin(), heli.partsLost.end(),
        [](const std::string& part) { return part == "verticalFin" || part == "tailboom"; });

    for (std::size_t rotorIndex = 0; rotorIndex < heli.simpleRotors.size(); ++rotorIndex) {
        const SimpleRotor& rotor = heli.simpleRotors[rotorIndex];
        const bool destroyed     = damageGet(heli, rotor.damageRole) > RTR_DMG_THRESH || (tailGone && rotor.type == TAIL);

        simpleRotor(heli, static_cast<int>(rotorIndex), rotor, destroyed);
    }
}

}
