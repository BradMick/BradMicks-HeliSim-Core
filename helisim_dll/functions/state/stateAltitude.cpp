/* ----------------------------------------------------------------------------
Function: stateAltitude

Description:
    Publishes the helicopter's height above the ground, exact.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

namespace bmkhs {

void stateAltitude(Heli& heli) {
    //Height above the ground, METRES, exact - the flight model works in metres. An instrument's
    //steps and range are the reader's; the barometric altitude is environment's.
    heli.state.radAlt = heli.sim.pos.z;
}

}
