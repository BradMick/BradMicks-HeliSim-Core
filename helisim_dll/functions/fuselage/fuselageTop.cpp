/* ----------------------------------------------------------------------------
Function: fuselageTop

Description:
    The lift and drag of the fuselage's top panels, as one element, from the
    set's own coefficients.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing. Adds the set's lift and drag.
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

namespace bmkhs {

void fuselageTop(Heli& heli) {
    const FuselagePanelSet* panelSet = fuselagePanelSet(heli, "fuselageTop");
    if (!panelSet) return;

    aeroSurfaceAddForce(heli, "fuse top", panelSet->elements, panelSet->coefTable,
        rotorWakeSolver(heli, panelSet->rotorWakeDown, panelSet->rotorWakeAft));
}

}
