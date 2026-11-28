/* ----------------------------------------------------------------------------
Function: massUpdate

Description:
    The aircraft's gross weight and centre of mass.

    Where the sim owns them they are taken from it - massGiven. Core's own
    totalling, from the seats, tanks, stations, magazines and equipment a pack
    declares, is not ported yet: it reads the fuel and damage groups, which
    come first. Until it is, a sim that does not give the mass is told so.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/util/util.h"

namespace bmkhs {

void massUpdate(Heli& heli) {
    if (heli.sim.massGiven) {
        massGiven(heli);
        return;
    }

    utilConfigError(heli, "[BMKHS] MASS: Core's own mass and balance is not in the DLL yet. The sim must give the aircraft's mass.");
}

}
