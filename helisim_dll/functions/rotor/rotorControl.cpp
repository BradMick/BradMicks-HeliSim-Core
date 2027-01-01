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

    //A push rod is a straight line from one stop to the other
    const auto rodded = [](double control, double min, double max) { return mathLinearInterp(InterpPair{{{-1.0, min}, {1.0, max}}}, control)[1]; };

    RotorFeather feather;
    switch (rotor.type) {
        case MAIN: {
            //The cyclic fades with the collective on the ground alone, for taxi: in the air it is all there.
            //{scale at the floor, collective at the floor, collective at full}
            const std::vector<double>& fade = heli.cyclicFade;
            const double scale = (fade.empty() || !stateOnGround(heli)) ? 1.0
                : mathLinearInterp(InterpPair{{{fade[1], fade[0]}, {fade[2], 1.0}}}, heli.input.collectiveOutput)[1];
            //It fades about where the blades are level
            const auto faded = [scale](double level, double input) { return level + scale * (input - level); };
            const double pitchInput = faded(heli.cyclicNeutral[0], heli.input.fltCtrlPitchOut);
            const double rollInput  = faded(heli.cyclicNeutral[1], heli.input.fltCtrlRollOut);
            feather.pitch = rodded(pitchInput, rotor.pitchMin, rotor.pitchMax);
            //The range is as the aircraft is rigged, left - and right +. The stick and the blades' roll are + left
            feather.roll  = -rodded(-rollInput, rotor.rollMin, rotor.rollMax);
            feather.coll  = mathLinearInterp(InterpPair{{{0.0, rotor.collMin}, {1.0, rotor.collMax}}}, collInput)[1];
            break;
        }
        case TAIL: {
            feather.coll  = rodded(-yawInput, rotor.collMin, rotor.collMax);
            break;
        }
        default: break;
    }
    return feather;
}

}
