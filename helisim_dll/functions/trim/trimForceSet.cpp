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

    //A trim stays within the stops
    //Cyclic pitch trim
    const double pitchTrimVal = inputCyclic(input.cyclicFwdAft, fmc.forceTrimPosPitch);
    if (!input.rateCommandPitch.on) {
        fmc.forceTrimPosPitch = settings.springlessCyclic ? 0.0 : noTrimPitch ? heli.cyclicNeutral[0] : pitchTrimVal;
    }
    //Cyclic roll trim
    const double rollTrimVal = inputCyclic(input.cyclicLeftRight, fmc.forceTrimPosRoll);
    if (!input.rateCommandRoll.on) {
        fmc.forceTrimPosRoll = settings.springlessCyclic ? 0.0 : noTrimRoll ? heli.cyclicNeutral[1] : rollTrimVal;
    }
    //Pedal trim - the feet keep their own (auto pedal, unless HOTAS pedals are in use)
    if (!(settings.autoPedal && input.pedalScheme != PedalScheme::hotas)) {
        const double pedalTrimVal = std::clamp(inputFromTrim(input.pedalLeftRight, fmc.forceTrimPosYaw), -1.0, 1.0);
        fmc.forceTrimPosYaw = (settings.springlessPedals
            || (settings.keyboardGamepadStickyYaw && input.pedalScheme == PedalScheme::kbGamepad)) ? 0.0 : pedalTrimVal;
    }
}

}
