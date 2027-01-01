/* ----------------------------------------------------------------------------
Function: trimUpdate

Description:
    The trim, each frame. Force trim off (fmcTrimOn) holds the trim
    position at 0; turning it back on captures the stick where it is. With it
    on, a held beep switch moves the trim position at its rate - or, a press
    started on a flight director axis, that director target. trimBeepDelta
    carries this frame's stick travel to the holds, trimBeepFd a target's.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/trim/trim.h"

#include "functions/core/core.h"

#include <algorithm>

#include "fmc.hpp"

namespace bmkhs {

void trimUpdate(Heli& heli) {
    Trim& trim    = heli.trim;
    Fmc& fmc      = heli.fmc;
    const bool on = fmc.fmcTrimOn;

    trim.trimBeepDelta = {};
    trim.trimBeepFd    = {};

    if (on != trim.trimOn) {
        trim.trimOn = on;
        if (on) trimForceSet(heli);
        //The force trim switch is dead with it - a hold interrupt it left set would never clear
        else    fmc.forceTrimInterupted = false;
    }

    if (!on) {
        fmc.forceTrimPosPitch = coreSettings().springlessCyclic ? 0.0 : heli.cyclicNeutral[0];
        fmc.forceTrimPosRoll  = coreSettings().springlessCyclic ? 0.0 : heli.cyclicNeutral[1];
        fmc.forceTrimPosYaw   = 0.0;
        return;
    }

    //Beep
    if (!trim.beep || trim.trimBeepHeld.empty() || !utilGateOpen(heli, trim.beep->gate)) return;

    //A press started on a director target stays on it - dead if that mode drops - and one started
    //on the stick stays on the stick
    const auto engaged = [&heli](const char* mode) { return varTrue(heli, std::string("bmkhs_fd_") + mode); };
    const std::array<bool, 2> fdOn{engaged("ias") || engaged("hvr"), engaged("hdg") || engaged("nav") || engaged("hvr")};
    std::array<double, 2> dirStick{};
    std::array<double, 2> dirFd{};
    for (const auto& [name, held] : trim.trimBeepHeld) {
        if (coreMission().missionTime - held.pressed < TRIM_BEEP_LAG) continue;
        if (!held.onFd)           dirStick[held.axis] += held.sign;
        else if (fdOn[held.axis]) dirFd[held.axis] += held.sign;
    }

    //A keyboard or mouse axis takes no force trim (trimForceSet)
    const bool springless = coreSettings().springlessCyclic;
    const std::array<bool, 2> blocked{springless || heli.input.pitchScheme != CyclicScheme::hotasGamepad,
                                      springless || heli.input.rollScheme != CyclicScheme::hotasGamepad};
    const std::array<double*, 2> position{&fmc.forceTrimPosPitch, &fmc.forceTrimPosRoll};
    for (std::size_t axis = 0; axis < 2; ++axis) {
        const double rate     = trim.beep->rate[axis] * heli.state.deltaTime;
        trim.trimBeepFd[axis] = dirFd[axis] * rate;
        if (dirStick[axis] == 0.0 || blocked[axis]) continue;
        const double was         = *position[axis];
        *position[axis]          = std::clamp(was + dirStick[axis] * rate, -1.0, 1.0);
        trim.trimBeepDelta[axis] = *position[axis] - was;
    }
}

}