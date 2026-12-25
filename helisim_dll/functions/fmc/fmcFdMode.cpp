/* ----------------------------------------------------------------------------
Function: fmcFdEngaged, fmcFdMode

Description:
    fmcFdEngaged says whether a flight director mode is declared and on.

    fmcFdMode toggles one. Engaging it cancels the others on its axis -
    vertical {ralt, alt, altp}, longitudinal {ias, hvr}, lateral {hdg, nav}. HVR slows
    to a stop and holds it on the attitude hold, releasing that when it disengages.

    RALT, ALT, IAS and HDG engage on where the aircraft is; ALTP flies to its preselect.

    Refused while the flight director's gate is shut, off the ground for anything
    but the vertical modes, for NAV with no waypoint, below floorKts for any mode
    but RALT and HVR, and for HVR above 40 kt ground speed.

Parameters:
    heli    - The helicopter [Heli]
    mode    - "ralt", "alt", "altp", "ias", "hdg", "nav" or "hvr" [String]
    capture - Engage on the present value [Boolean]

Returns:
    fmcFdEngaged - On [Boolean]
---------------------------------------------------------------------------- */
#include "functions/fmc/fmc.h"

#include "functions/core/core.h"

#include <algorithm>

#include "fmc.hpp"
#include "functions/core/core.hpp"

namespace bmkhs {

bool fmcFdEngaged(const Heli& heli, std::string_view mode) {
    if (!heli.fmc.flightDirector) return false;
    const std::vector<std::string>& modes = heli.fmc.flightDirector->modes;
    return std::find(modes.begin(), modes.end(), mode) != modes.end() && varTrue(heli, "bmkhs_fd_" + std::string(mode));
}

void fmcFdMode(Heli& heli, std::string_view mode, bool capture) {
    Fmc& fmc = heli.fmc;
    if (!fmc.flightDirector) return;
    const FlightDirector& fd = *fmc.flightDirector;
    if (std::find(fd.modes.begin(), fd.modes.end(), mode) == fd.modes.end()) return;

    //Off, releasing what the mode holds
    const auto off = [&heli, &fmc](const std::string& which) {
        if (!varTrue(heli, "bmkhs_fd_" + which)) return;
        varSet(heli, "bmkhs_fd_" + which, false);
        if (which == "hvr" && fmc.attHoldActive) fmcAttitudeHoldEnable(heli);
        utilNotify(heli, "fdModeChanged", {which, false});
    };
    const std::string name(mode);
    if (varTrue(heli, "bmkhs_fd_" + name)) {
        off(name);
        return;
    }

    const bool vertical = name == "ralt" || name == "alt" || name == "altp";
    if (!fmc.fmcFdAvail) return;
    if (!vertical && stateOnGround(heli)) return;
    if (name == "nav" && !fmc.fdWaypoint) return;
    if (name == "hvr" && !fmc.fmcAttHoldAvail) return;
    if (name == "hvr" && heli.state.gndSpeed > FMC_FD_HVR_BELOW_KTS * KNOTS_TO_MPS) return;
    if (name != "ralt" && name != "hvr" && heli.state.velModelSpace.y < fd.floorKts * KNOTS_TO_MPS) return;

    const std::vector<std::string> axis = vertical                         ? std::vector<std::string>{"ralt", "alt", "altp"}
                                        : (name == "ias" || name == "hvr") ? std::vector<std::string>{"ias", "hvr"}
                                        :                                    std::vector<std::string>{"hdg", "nav"};
    for (const std::string& other : axis) {
        if (other != name) off(other);
    }

    //HVR slows the aircraft itself, then engages the attitude hold over the spot it stops on
    if (name == "hvr" && fmc.attHoldActive) fmcAttitudeHoldEnable(heli);

    //Engage on the present value
    if (capture && (name == "ralt" || name == "alt" || name == "ias" || name == "hdg")) fmcFdSync(heli, name, false);

    varSet(heli, "bmkhs_fd_" + name, true);
    utilNotify(heli, "fdModeChanged", {name, true});
}

}