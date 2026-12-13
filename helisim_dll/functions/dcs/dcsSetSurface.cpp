/* ----------------------------------------------------------------------------
Function: dcsSetSurface

Description:
    ed_fm_set_surface: the ground under the aircraft, before the frame.

Parameters:
    h           - The terrain's height under the aircraft's center, m above sea level [Number]
    hObj        - The same, objects on it [Number]
    surfaceType - DCS's surface type [Number]
    normalX..Z  - The surface's normal [Number]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/dcs/dcs.h"

void dcsSetSurface(double h, double hObj, unsigned surfaceType, double normalX, double normalY, double normalZ) {
    bmkhs::Dcs& dcs          = bmkhs::dcsEntry();
    dcs.surfaceHeight        = h;
    dcs.surfaceHeightObjects = hObj;
}
