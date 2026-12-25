/* ----------------------------------------------------------------------------
Function: dcsSetEquipment

Description:
    Whether the aircraft shows a part, as the cockpit reads it of DCS.

Parameters:
    index  - The part's place in class DcsEquipment, 0 up [Number]
    fitted - It is on the aircraft [Boolean]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/dcs/dcs.h"

void dcsSetEquipment(int index, bool fitted) {
    if (index < 0 || index >= bmkhs::DCS_EQUIPMENT) return;
    bmkhs::dcsEntry().equipmentFitted[index] = fitted;
}