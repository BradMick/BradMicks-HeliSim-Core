/* ----------------------------------------------------------------------------
Function: inputControlHandle

Description:
    Dispatches HeliSim's discrete flight-control actions - force trim, beep
    trim, hold modes, the flight director, the sticky-input interrupt, and the parking brake
    and tail wheel lock toggles. Bound from Core's CfgUserActions; a cockpit control calls it
    with the same action name.

    Force trim, its panic button and the sticky-input interrupt are here. The
    wheels, the flight director, beep trim, the altitude beep, the hold modes and
    the controls' visibility come with their groups - not ported yet.

Parameters:
    heli  - The helicopter [Heli]
    name  - Action name [String]
    state - Pressed [Boolean]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/core/core.h"
#include "functions/input/input.h"
#include "functions/trim/trim.h"

namespace bmkhs {

void inputControlHandle(Heli& heli, std::string_view name, bool state) {
    if (!heli.initialised) return;

    if (state) {
        if (name == "bmkhs_forceTrim")             trimForceHold(heli);
        else if (name == "bmkhs_stickyInterrupt")  stickyInterrupt(heli, true);
    } else {
        if (name == "bmkhs_forceTrim")             trimForceRelease(heli);
        else if (name == "bmkhs_forceTrimPanic")   trimForceReset(heli);
        else if (name == "bmkhs_stickyInterrupt")  stickyInterrupt(heli, false);
    }
}

}

void inputControlHandle(int heli, const char* name, bool state) {
    bmkhs::inputControlHandle(bmkhs::coreHeli(heli), name ? name : "", state);
}
