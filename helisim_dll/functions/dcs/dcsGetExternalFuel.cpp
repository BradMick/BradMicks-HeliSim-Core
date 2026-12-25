/* ----------------------------------------------------------------------------
Function: dcsGetExternalFuel

Description:
    ed_fm_get_external_fuel: the fuel left in the tank on a station.

Parameters:
    None

Returns:
    kg [Number]
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/dcs/dcs.h"

double dcsGetExternalFuel() {
    return bmkhs::dcsEntry().externalFuel.mass;
}
