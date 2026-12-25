/* ----------------------------------------------------------------------------
Function: dcsRelease

Description:
    ed_fm_release: DCS is done with the aircraft. What it gave goes with it: the
    next one starts dry, and its fuel is added to its own mass.

Parameters:
    None

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/dcs/dcs.h"

void dcsRelease() {
    bmkhs::dcsEntry() = bmkhs::Dcs{};
}
