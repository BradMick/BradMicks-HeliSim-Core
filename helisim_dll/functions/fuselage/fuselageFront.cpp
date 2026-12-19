/* ----------------------------------------------------------------------------
Function: fuselageFront

Description:
    The drag of the fuselage's front panels, as one element: no lift, and the
    set's drag coefficient by pressure altitude at every angle of attack.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing. Adds the set's drag.
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

namespace bmkhs {

void fuselageFront(Heli& heli) {
    const FuselagePanelSet* panelSet = fuselagePanelSet(heli, "fuselageFront");
    if (!panelSet) return;

    const double CD = mathLinearInterp(panelSet->dragCoefTable, heli.environment.barAlt)[1];

    //Drag only - CL 0 and the altitude's CD at every AoA
    const std::array<std::array<double, 4>, 1> coefTable{{{0.0, 0.0, CD, 0.0}}};
    aeroSurfaceAddForce(heli, "fuse front", panelSet->elements, coefTable);
}

}
