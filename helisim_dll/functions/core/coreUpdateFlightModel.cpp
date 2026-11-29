/* ----------------------------------------------------------------------------
Function: coreUpdateFlightModel

Description:
    The forces on the aircraft: its rotors, then its fuselage and wings.

    The simple rotor is the rotor model. The blade element rotor is not in
    the DLL.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

namespace bmkhs {

void coreUpdateFlightModel(Heli& heli) {
    simpleRotorUpdate(heli);

    //Fuselage
    fuselageUpdate(heli);

    //Wings follow here as they are ported
}

}
