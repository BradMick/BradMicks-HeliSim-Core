/* ----------------------------------------------------------------------------
Function: dcsUnlimitedFuel

Description:
    ed_fm_unlimited_fuel: DCS's unlimited fuel option.

Parameters:
    unlimited - On [Boolean]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/dcs/dcs.h"

void dcsUnlimitedFuel(bool unlimited) {
    bmkhs::dcsEntry().fuelUnlimited = unlimited;
}
