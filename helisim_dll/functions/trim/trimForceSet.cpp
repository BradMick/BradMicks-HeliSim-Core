/* ----------------------------------------------------------------------------
Function: trimForceSet

Description:
    Sets the trim position to where the controls are - force trim release, and
    force trim switched back on.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/trim/trim.h"

#include "functions/core/core.h"
#include "functions/input/input.h"

#include <algorithm>

namespace bmkhs {

void trimForceSet(Heli& heli) {
    if (!heli.sim.currentPilotIsPlayer) return;

    const Settings& settings = coreSettings();
    const Input& input       = heli.input;
    Fmc& fmc                 = heli.fmc;

    //A keyboard or mouse axis is not trimmed from the stick. The rate command keeps its own trim; sticky has none.
    const bool noTrimPitch = input.pitchScheme == CyclicScheme::kb || input.pitchScheme == CyclicScheme::mouse;
    const bool noTrimRoll  = input.rollScheme == CyclicScheme::kb || input.rollScheme == CyclicScheme::mouse;

    //Cyclic pitch trim - the trim stays within the stops
    const double pitchTrimVal = std::clamp(inputGetInterp(input.cyclicFwdAft, fmc.forceTrimPosPitch), -1.0, 1.0);
    if (!input.rateCommandPitch.on) {
        fmc.forceTrimPosPitch = (settings.springlessCyclic || noTrimPitch) ? 0.0 : pitchTrimVal;
    }
    //Cyclic roll trim
    const double rollTrimVal = std::clamp(inputGetInterp(input.cyclicLeftRight, fmc.forceTrimPosRoll), -1.0, 1.0);
    if (!input.rateCommandRoll.on) {
        fmc.forceTrimPosRoll = (settings.springlessCyclic || noTrimRoll) ? 0.0 : rollTrimVal;
    }
    //Pedal trim - the feet keep their own (auto pedal, unless HOTAS pedals are in use)
    if (!(settings.autoPedal && input.pedalScheme != PedalScheme::hotas)) {
        const double pedalTrimVal = std::clamp(inputGetInterp(input.pedalLeftRight, fmc.forceTrimPosYaw), -1.0, 1.0);
        fmc.forceTrimPosYaw = (settings.springlessPedals
            || (settings.keyboardGamepadStickyYaw && input.pedalScheme == PedalScheme::kbGamepad)) ? 0.0 : pedalTrimVal;
    }
}

}
