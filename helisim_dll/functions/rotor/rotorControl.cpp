/* ----------------------------------------------------------------------------
Function: rotorControl

Description:
    Blade pitch from the controls: a main rotor's cyclic and collective, a tail
    rotor's from the pedals.

Parameters:
    heli  - The helicopter [Heli]
    rotor - The rotor [Rotor]

Returns:
    Pitch, roll and collective feather, deg [RotorFeather]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>

#include "functions/rotor/rotor.hpp"

namespace bmkhs {

RotorFeather rotorControl(const Heli& heli, const Rotor& rotor) {
    const double yawInput   = heli.input.fltCtrlYawOut;
    const double collInput  = heli.input.fltCtrlCollOut;

    //The cyclic: the trim is the input's zero, so the same input is the same travel from any trim, a full one a full 1. What the SAS,
    //the holds and the mixing add stays as it is.
    const auto fromTrim = [](double input, double trim, double control) {
        return trim + std::clamp(input, -1.0, 1.0) + (control - inputFromTrim(input, trim));
    };

    RotorFeather feather;
    switch (rotor.type) {
        case MAIN: {
            //The cyclic fades with the collective on the ground alone, for taxi: in the air it is all there.
            //{scale at the floor, collective at the floor, collective at full}
            const std::vector<double>& fade = heli.cyclicFade;
            const double scale = (fade.empty() || !stateOnGround(heli)) ? 1.0
                : mathLinearInterp(InterpPair{{{fade[1], fade[0]}, {fade[2], 1.0}}}, heli.input.collectiveOutput)[1];
            const double pitchInput = scale * fromTrim(heli.input.cyclicFwdAft, heli.fmc.forceTrimPosPitch, heli.input.fltCtrlPitchOut);
            const double rollInput  = scale * fromTrim(heli.input.cyclicLeftRight, heli.fmc.forceTrimPosRoll, heli.input.fltCtrlRollOut);
            feather.pitch = mathLinearInterpFromCenter(-1, 1, pitchInput, rotor.pitchMin, rotor.pitchMid, rotor.pitchMax);
            //The range is as the aircraft is rigged, left - and right +. The stick and the blades' roll are + left
            feather.roll  = -mathLinearInterpFromCenter(-1, 1, -rollInput, rotor.rollMin, rotor.rollMid, rotor.rollMax);
            feather.coll  = mathLinearInterp(InterpPair{{{0.0, rotor.collMin}, {1.0, rotor.collMax}}}, collInput)[1];
            break;
        }
        case TAIL: {
            feather.coll  = mathLinearInterpFromCenter(-1, 1, -yawInput, rotor.collMin, rotor.collMid, rotor.collMax);
            break;
        }
        default: break;
    }
    return feather;
}

}
