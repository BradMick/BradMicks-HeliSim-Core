/* ----------------------------------------------------------------------------
Function: coreInit

Description:
    Initialises a helicopter. Called once per aircraft, before coreConfig.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/core/core.h"

namespace bmkhs {

void coreInit(Heli& heli) {
    heli.initialised = true;
}

}

void coreInit(int heli) {
    bmkhs::coreInit(bmkhs::coreHeli(heli));
}
