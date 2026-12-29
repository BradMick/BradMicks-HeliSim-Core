/* ----------------------------------------------------------------------------
Function: coreUpdateFlightModel

Description:
    The forces on the aircraft: its rotors, then its fuselage and wings.

    The rotor model is the setting's: the simple rotor or the blade element
    rotor.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

namespace bmkhs {

void coreUpdateFlightModel(Heli& heli) {
    if (coreSettings().rotorModel == 1) {
        rotorUpdate(heli);
    } else {
        simpleRotorUpdate(heli);
    }

    //Fuselage
    fuselageUpdate(heli);

    //Wings
    wingUpdate(heli);
}

}
