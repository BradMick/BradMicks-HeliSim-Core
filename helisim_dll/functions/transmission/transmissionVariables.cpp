/* ----------------------------------------------------------------------------
Function: transmissionVariables

Description:
    Seeds the transmission: stopped.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

namespace bmkhs {

void transmissionVariables(Heli& heli) {
    heli.xmsnOutputRpm = 0.0;
    heli.xmsnDeltaRpm  = 0.0;
}

}
