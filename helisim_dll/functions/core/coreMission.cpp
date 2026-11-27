/* ----------------------------------------------------------------------------
Function: coreMission

Description:
    What the caller's sim says of the mission: its clock, sky and wind. One for
    every helicopter, as the commands that give them are in Arma.

Parameters:
    None

Returns:
    The mission
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

namespace bmkhs {

Mission& coreMission() {
    static Mission mission;
    return mission;
}

}
