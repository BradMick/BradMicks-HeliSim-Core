/* ----------------------------------------------------------------------------
Function: trimForceReset

Description:
    Force trim panic button. Zeroes the trim references and the accumulated
    keyboard input so the controls return to centre.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/trim/trim.h"

#include "functions/core/core.h"

namespace bmkhs {

void trimForceReset(Heli& heli) {
    //Force-trim reference positions
    heli.fmc.forceTrimPosPitch = coreSettings().springlessCyclic ? 0.0 : heli.cyclicNeutral[0];
    heli.fmc.forceTrimPosRoll  = coreSettings().springlessCyclic ? 0.0 : heli.cyclicNeutral[1];
    heli.fmc.forceTrimPosYaw   = 0.0;
    //Keyboard sticky input accumulated values
    Input& input = heli.input;
    input.cyclicPitchValue = 0.0;
    input.cyclicRollValue  = 0.0;
    input.pedalYawValue    = 0.0;
    //prev* shadow values used by the sticky-interrupt branch of inputRead
    input.prevCyclicPitchValue = 0.0;
    input.prevCyclicRollValue  = 0.0;
    input.prevPedalYawValue    = 0.0;
}

}
