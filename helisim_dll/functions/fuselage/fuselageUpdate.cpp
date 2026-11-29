/* ----------------------------------------------------------------------------
Function: fuselageUpdate

Description:
    The fuselage's forces: its front, top and side panels.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

namespace bmkhs {

void fuselageUpdate(Heli& heli) {
    fuselageFront(heli);
    fuselageTop(heli);
    fuselageSide(heli);
}

}
