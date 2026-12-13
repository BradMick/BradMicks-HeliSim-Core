/* ----------------------------------------------------------------------------
Function: trimVariables

Description:
    Loads the aircraft's declared trim (class Trim - see \bmkhs_helisim\fmc.hpp).
    Force trim is always there; no class Trim is force trim with no beep.

    Beep trim comes with trimUpdate - not ported yet.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/trim/trim.h"

#include "functions/core/core.h"

namespace bmkhs {

void trimVariables(Heli& heli) {
    //Beep - not ported yet

    //Trim switch state as last seen by fn_trimUpdate - the change is what captures or zeroes
    heli.trim.trimOn = true;
}

}
