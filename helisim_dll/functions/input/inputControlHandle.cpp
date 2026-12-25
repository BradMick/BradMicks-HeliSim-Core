/* ----------------------------------------------------------------------------
Function: inputControlHandle

Description:
    Dispatches HeliSim's discrete flight-control actions - force trim, beep
    trim, hold modes, the flight director, the sticky-input interrupt, and the parking brake
    and tail wheel lock toggles. Bound from Core's CfgUserActions; a cockpit control calls it
    with the same action name.

    Which seat may work the brake and the locks is the entry's to check. The controls'
    display is the sim's.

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
#include "functions/controls/controls.h"
#include "functions/trim/trim.h"

#include <algorithm>

namespace bmkhs {

void inputControlHandle(Heli& heli, std::string_view name, bool state) {
    if (!heli.initialised) return;

    //Wheels - on the press, step the brake control, or each castoring wheel's lock
    if (name == "bmkhs_parkingBrake" || name == "bmkhs_tailWheelLock") {
        if (!state) return;
        std::vector<std::string> controls;
        if (name == "bmkhs_parkingBrake") {
            controls.push_back(heli.suspension.brakeControl);
        } else {
            for (const auto& wheel : heli.suspension.wheels) {
                if (std::find(controls.begin(), controls.end(), wheel.lockControl) == controls.end()) controls.push_back(wheel.lockControl);
            }
        }
        for (const std::string& control : controls) {
            if (!control.empty()) controlStep(heli, control, 1);
        }
        return;
    }

    //Flight director - mode toggles, target steps and syncs, on the press
    for (const auto& [label, mode] : {std::pair{"Ralt", "ralt"}, std::pair{"Alt", "alt"}, std::pair{"Altp", "altp"}, std::pair{"Ias", "ias"},
                                      std::pair{"Hdg", "hdg"}, std::pair{"Nav", "nav"}, std::pair{"Hvr", "hvr"}}) {
        const std::string action = std::string("bmkhs_fd") + label;
        const bool isTarget      = std::string_view(mode) != "nav" && std::string_view(mode) != "hvr";
        if (name == action)                          { if (state) fmcFdMode(heli, mode); return; }
        if (isTarget && name == action + "Up")       { if (state) fmcFdStep(heli, mode, 1.0); return; }
        if (isTarget && name == action + "Dn")       { if (state) fmcFdStep(heli, mode, -1.0); return; }
        if (isTarget && name == action + "Sync")     { if (state) fmcFdSync(heli, mode); return; }
    }

    //Beep trim - held, both edges; {axis, sign}, roll + = left
    if (name == "bmkhs_beepTrimForward")  { trimBeepKey(heli, name, 0, 1.0, state); return; }
    if (name == "bmkhs_beepTrimBackward") { trimBeepKey(heli, name, 0, -1.0, state); return; }
    if (name == "bmkhs_beepTrimLeft")     { trimBeepKey(heli, name, 1, 1.0, state); return; }
    if (name == "bmkhs_beepTrimRight")    { trimBeepKey(heli, name, 1, -1.0, state); return; }

    //Altitude beep - held, both edges; fmcAltitudeHold moves the reference
    if (name == "bmkhs_altBeepUp" || name == "bmkhs_altBeepDn") {
        if (!state) heli.fmc.altBeepHeld.reset();
        else if (heli.sim.currentPilotIsPlayer) heli.fmc.altBeepHeld = AltBeepHeld{(name == "bmkhs_altBeepUp") ? 1.0 : -1.0, coreMission().missionTime, false};
        return;
    }
    if (state) {
        if (name == "bmkhs_forceTrim")             trimForceHold(heli);
        else if (name == "bmkhs_holdModeAltitude") fmcAltitudeHoldEnable(heli);
        else if (name == "bmkhs_holdModeAttitude") fmcAttitudeHoldEnable(heli, true);
        else if (name == "bmkhs_holdModesOff")     fmcHoldModesDisable(heli);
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
