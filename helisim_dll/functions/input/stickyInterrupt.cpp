/* ----------------------------------------------------------------------------
Function: stickyInterrupt

Description:
    Sticky-control interrupt. While held, keyboard cyclic/pedal input stops
    accumulating so the pilot can recentre.

Parameters:
    heli  - The helicopter [Heli]
    state - Held [Boolean]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/input/input.h"

#include "functions/core/core.h"

namespace bmkhs {

void stickyInterrupt(Heli& heli, bool state) {
    heli.input.kbStickyInterupt = state;
}

}
