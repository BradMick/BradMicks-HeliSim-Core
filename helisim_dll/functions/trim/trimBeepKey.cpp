/* ----------------------------------------------------------------------------
Function: trimBeepKey

Description:
    A beep trim switch pressed or released. trimUpdate moves the trim while
    it is held. A press belongs to what it started on - a flight director
    target or the stick - until it is released.

Parameters:
    heli  - The helicopter [Heli]
    name  - The action [String]
    axis  - 0 pitch, 1 roll [Number]
    sign  - 1 forward / left, -1 backward / right [Number]
    state - Pressed [Boolean]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/trim/trim.h"

#include "functions/core/core.h"

namespace bmkhs {

void trimBeepKey(Heli& heli, std::string_view name, std::size_t axis, double sign, bool state) {
    if (!state) {
        const auto held = heli.trim.trimBeepHeld.find(name);
        if (held != heli.trim.trimBeepHeld.end()) heli.trim.trimBeepHeld.erase(held);
        return;
    }
    if (!heli.sim.currentPilotIsPlayer) return;

    const auto on   = [&heli](const char* mode) { return varTrue(heli, std::string("bmkhs_fd_") + mode); };
    const bool onFd = (axis == 0) ? (on("ias") || on("hvr")) : (on("hdg") || on("nav") || on("hvr"));
    heli.trim.trimBeepHeld[std::string(name)] = {axis, sign, coreMission().missionTime, onFd};
}

}