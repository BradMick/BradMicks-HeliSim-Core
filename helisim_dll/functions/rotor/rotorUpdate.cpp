/* ----------------------------------------------------------------------------
Function: rotorUpdate

Description:
    Runs every blade element rotor the aircraft declares.

    The rotor's sounds and shake, rotorEffects in the SQF, are the sim's.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include "functions/rotor/rotor.hpp"

namespace bmkhs {

void rotorUpdate(Heli& heli) {
    if (!heli.rotorConfigured) return;

    //Hitpoint damage past which a rotor is gone: main, tail
    constexpr double DMG_THRESHOLD[] = {0.99, 0.85};

    for (std::size_t rotorIndex = 0; rotorIndex < heli.rotors.size(); ++rotorIndex) {
        const Rotor& declared  = heli.rotors[rotorIndex];
        const auto hit         = heli.sim.hitPointDamage.find(declared.hitPoint);
        const double damage    = (hit != heli.sim.hitPointDamage.end()) ? hit->second : 0.0;
        const double threshold = DMG_THRESHOLD[declared.type == TAIL ? 1 : 0];
        if (damage < threshold) rotor(heli, static_cast<int>(rotorIndex), declared);
    }
}

}
