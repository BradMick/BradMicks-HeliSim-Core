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

    for (std::size_t i = 0; i < heli.rotors.size(); ++i) rotor(heli, static_cast<int>(i), heli.rotors[i]);
}

}
