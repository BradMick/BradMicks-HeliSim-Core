/* ----------------------------------------------------------------------------
Function: fuselageSide

Description:
    The lift and drag of the fuselage's side panels, as one element, from the
    set's own coefficients.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing. Adds the set's lift and drag.
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

namespace bmkhs {

void fuselageSide(Heli& heli) {
    const FuselagePanelSet* panelSet = fuselagePanelSet(heli, "fuselageSide");
    if (!panelSet) return;

    aeroSurfaceAddForce(heli, "fuse side", panelSet->elements, panelSet->coefTable);
}

}
