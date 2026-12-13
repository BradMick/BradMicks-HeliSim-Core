/* ----------------------------------------------------------------------------
Function: inputUpdate

Description:
    Reads the player's input, then turns it into the control positions.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/input/input.h"

#include "functions/core/core.h"

namespace bmkhs {

void inputUpdate(Heli& heli) {
    const bool piloted = inputRead(heli);
    inputWrite(heli, piloted);
}

}
