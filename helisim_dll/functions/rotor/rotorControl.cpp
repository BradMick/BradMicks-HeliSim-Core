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

#include "functions/rotor/rotor.hpp"

namespace bmkhs {

RotorFeather rotorControl(const Heli& heli, const Rotor& rotor) {
    const double pitchInput = heli.input.fltCtrlPitchOut;
    const double rollInput  = heli.input.fltCtrlRollOut;
    const double yawInput   = heli.input.fltCtrlYawOut;
    const double collInput  = heli.input.fltCtrlCollOut;

    RotorFeather feather;
    switch (rotor.type) {
        case MAIN: {
            feather.pitch = mathLinearInterpFromCenter(-1, 1, pitchInput, rotor.pitchMin, rotor.pitchMid, rotor.pitchMax);
            //The range is as the aircraft is rigged, left - and right +. The stick and the blades' roll are + left
            feather.roll  = -mathLinearInterpFromCenter(-1, 1, -rollInput, rotor.rollMin, rotor.rollMid, rotor.rollMax);
            feather.coll  = linearConversion(0, 1, collInput, rotor.collMin, rotor.collMax, true);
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
