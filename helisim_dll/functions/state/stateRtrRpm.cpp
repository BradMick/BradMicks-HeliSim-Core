/* ----------------------------------------------------------------------------
Function: stateRtrRpm

Description:
    Returns the rotor RPM, as a fraction of the engines' design rpm at the
    shaft the transmission turns.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Rotor rpm [Number]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/damage/damage.h"

namespace bmkhs {

double stateRtrRpm(Heli& heli) {
    double rtrRpm = heli.state.rtrRpm;

    if (damageGet(heli, "mainRotor") == 1.0) {
        rtrRpm = 0.0;
    } else {
        rtrRpm = heli.xmsnOutputRpm / heli.engDesignRpm;
    }
    heli.state.rtrRpm = rtrRpm;

    return rtrRpm;
}

}
