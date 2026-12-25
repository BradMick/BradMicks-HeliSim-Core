/* ----------------------------------------------------------------------------
Function: dcsSetInternalFuel

Description:
    ed_fm_set_internal_fuel: the fuel DCS puts in the aircraft, at its start and
    on refueling. DCS's mass does not have it: dcsChangeMass gives it back.

Parameters:
    fuel - kg [Number]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/dcs/dcs.h"

#include <algorithm>
#include <cmath>

void dcsSetInternalFuel(double fuel) {
    if (!std::isfinite(fuel)) return;
    bmkhs::Dcs& dcs = bmkhs::dcsEntry();
    dcs.fuelGiven         = true;
    dcs.internalFuel.mass = std::max(0.0, fuel);
}
