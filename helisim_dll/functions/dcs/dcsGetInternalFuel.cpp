/* ----------------------------------------------------------------------------
Function: dcsGetInternalFuel

Description:
    ed_fm_get_internal_fuel: the fuel left in the aircraft.

Parameters:
    None

Returns:
    kg [Number]
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/dcs/dcs.h"

double dcsGetInternalFuel() {
    return bmkhs::dcsEntry().internalFuel.mass;
}
