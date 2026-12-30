/* ----------------------------------------------------------------------------
Function: simpleRotorControl

Description:
    What the flight controls ask of one rotor, for the aircraft's control
    scheme.

Parameters:
    heli       - The helicopter [Heli]
    rotorIndex - Which rotor [Number]
    rotor      - That rotor's config [SimpleRotor]

Returns:
    Pitch, roll and collective for the rotor, the tandem's pitch and yaw, and
    its LCT [SimpleRotorControls]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/input/input.h"

#include <algorithm>

#include "functions/core/core.hpp"
#include "functions/rotor/rotor.hpp"

namespace bmkhs {

SimpleRotorControls simpleRotorControl(Heli& heli, int rotorIndex, const SimpleRotor& rotor) {
    const double pitchInput = heli.input.fltCtrlPitchOut;
    const double rollInput  = heli.input.fltCtrlRollOut;
    const double yawInput   = heli.input.fltCtrlYawOut;
    const double collInput  = heli.input.fltCtrlCollOut;

    const auto clamp = [](double value, double low, double high) { return std::min(std::max(value, low), high); };

    //A main rotor's cyclic: the trim is the input's zero, so a full input is a full 1 on top of it, either way, whatever the trim.
    //The SAS, the holds and the mixing add to it as they do to the stick.
    const auto fromTrim = [&](double input, double trim, double control) {
        return trim + clamp(input, -1.0, 1.0) + (control - inputFromTrim(input, trim));
    };

    SimpleRotorControls controls;

    switch (heli.controlScheme) {
        case CONVENTIONAL: {
            switch (rotor.type) {
                case MAIN: {
                    controls.pitchOutput = fromTrim(heli.input.cyclicFwdAft, heli.fmc.forceTrimPosPitch, pitchInput);
                    controls.rollOutput  = fromTrim(heli.input.cyclicLeftRight, heli.fmc.forceTrimPosRoll, rollInput);
                    controls.collOutput  = clamp(collInput, 0.0, 1.0);
                    break;
                }
                case TAIL: {
                    controls.collOutput = yawInput;
                    break;
                }
                default: break;
            }
            break;
        }
        case TANDEM: {
            //Fore/aft cyclic moves lift from one rotor to the other - it does not touch collective, so
            //it does not move torque. Pedal is lateral cyclic on each rotor, opposite ways: blade pitch
            //and disc tilt. Forward stick takes lift off the front rotor and puts it on the rear;
            //right pedal tilts the front disc right and the rear disc left. Lateral cyclic and
            //collective are the conventional ones.
            const double sign = (rotor.position == FRONT) ? -1.0
                              : (rotor.position == REAR)  ?  1.0
                              : 0.0;
            controls.rollOutput        = fromTrim(heli.input.cyclicLeftRight, heli.fmc.forceTrimPosRoll, rollInput);
            controls.collOutput        = clamp(collInput, 0.0, 1.0);
            controls.tandemPitchOutput = sign * pitchInput;
            controls.tandemYawOutput   = sign * yawInput;
            //LCT - the mast tilts on its schedule (airspeed by pressure altitude), - forward, + aft.
            //The actuator travels its full stroke in lctTime seconds. Casual and realistic alike.
            //On the ground the proximity switches drive it to GND - 0, perpendicular to the mast.
            if (!rotor.lctSchedule.rows.empty()) {
                SimpleRotorRuntime& runtime = heli.simpleRotorRuntime[rotorIndex];
                const double kts    = heli.state.vel2D * MPS_TO_KNOTS;
                const double target = stateOnGround(heli) ? 0.0
                                    : mathLinearInterp2D(rotor.lctSchedule, kts, heli.environment.barAlt);
                double lctPos = runtime.lctPos.value_or(target);
                if (rotor.lctTime > 0) {
                    const double step = (rotor.lctStroke / rotor.lctTime) * heli.state.deltaTime;
                    lctPos = lctPos + std::min(std::max(target - lctPos, 0 - step), step);
                } else {
                    lctPos = target;
                }
                runtime.lctPos     = lctPos;
                controls.lctOutput = lctPos;
            }
            break;
        }
        default: break;
    }

    return controls;
}

}
