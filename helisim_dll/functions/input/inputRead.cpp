/* ----------------------------------------------------------------------------
Function: inputRead

Description:
    Reads the player's cyclic, pedals and collective and publishes them as input*.

    Whether the player is at the controls - the game's focus, its menus and
    map, Zeus, freelook, a loadout being applied, the frame after getting in -
    is the sim's, and so is what it gives while they are not.

Parameters:
    heli - The helicopter [Heli]

Returns:
    True when this player is flying the aircraft [Boolean]
---------------------------------------------------------------------------- */
#include "functions/input/input.h"

#include "functions/core/core.h"

#include <algorithm>
#include <cmath>

namespace bmkhs {

namespace {

//Keyboard sticky on one axis: a held key accumulates the control. While interrupted, the key moves
//the control over where it was left.
double sticky(double axisIn, bool interrupt, double& value, double& prevValue) {
    if (interrupt) return std::clamp(inputFromTrim(axisIn, prevValue), -1.0, 1.0);

    if (axisIn > 0.1) value += 0.01;
    if (axisIn < -0.1) value -= 0.01;

    const double out = std::clamp(value, -1.0, 1.0);
    prevValue = value;
    value     = out;
    return out;
}

}

bool inputRead(Heli& heli) {
    if (!heli.sim.currentPilotIsPlayer) return false;

    const Settings& settings = coreSettings();
    Input& input             = heli.input;
    const double deltaTime   = heli.state.deltaTime;

    //Keyboard sticky
    const bool kbStickyInterupt = input.kbStickyInterupt;

    /////////////////////////////////////////////////////////////////////////////////////////////
    // Cyclic & Pedal Input /////////////////////////////////////////////////////////////////////
    /////////////////////////////////////////////////////////////////////////////////////////////
    //Each axis reads the control scheme last used on it
    double cyclicFwdAft    = std::clamp(input.pitchBinds.of(input.pitchScheme).position(), -1.0, 1.0);
    double cyclicLeftRight = std::clamp(input.rollBinds.of(input.rollScheme).position(), -1.0, 1.0);
    input.inputPedalBind   = input.pedalBinds.of(input.pedalScheme).position();
    double pedalLeftRight  = std::clamp(input.inputPedalBind, -1.0, 1.0);

    //Cyclic Pitch
    if (settings.keyboardStickyPitch && input.pitchScheme == CyclicScheme::kb) {
        cyclicFwdAft = sticky(cyclicFwdAft, kbStickyInterupt, input.cyclicPitchValue, input.prevCyclicPitchValue);
    }
    //Cyclic Roll
    if (settings.keyboardStickyRoll && input.rollScheme == CyclicScheme::kb) {
        cyclicLeftRight = sticky(cyclicLeftRight, kbStickyInterupt, input.cyclicRollValue, input.prevCyclicRollValue);
    }
    //Pedal yaw
    if (settings.keyboardGamepadStickyYaw && input.pedalScheme == PedalScheme::kbGamepad && !settings.autoPedal) {
        pedalLeftRight = sticky(pedalLeftRight, kbStickyInterupt, input.pedalYawValue, input.prevPedalYawValue);
    }

    //Mouse sensitivity, on the axes the mouse has
    if (input.pitchScheme == CyclicScheme::mouse) cyclicFwdAft    *= settings.mouseSense;
    if (input.rollScheme == CyclicScheme::mouse)  cyclicLeftRight *= settings.mouseSense;
    if (input.pedalScheme == PedalScheme::mouse)  pedalLeftRight  *= settings.mouseSense;

    input.inputPitch = cyclicFwdAft;
    input.inputRoll  = cyclicLeftRight;
    input.inputPedal = pedalLeftRight;

    /////////////////////////////////////////////////////////////////////////////////////////////
    // Collective           /////////////////////////////////////////////////////////////////////
    /////////////////////////////////////////////////////////////////////////////////////////////
    double collectiveValue = input.collectiveOutput;
    bool collectiveMoved   = false;
    int collectiveKey      = 0;
    if (input.keyboardCollective) {
        const AxisBinds& keys = input.collectiveBinds.keys;
        collectiveKey = ((keys.plus > 0.1) ? 1 : 0) - ((keys.minus > 0.1) ? 1 : 0);
        if (settings.proportionalCollective) {
            //The proportional collective moves the lever itself (inputWrite)
            collectiveMoved = collectiveKey != 0;
        } else {
            //The keys move the lever from where it is
            if (keys.plus > 0.1)  collectiveValue += (1.0 / 4.0) * deltaTime;
            if (keys.minus > 0.1) collectiveValue -= (1.0 / 4.0) * deltaTime;
            collectiveValue = std::clamp(collectiveValue, 0.0, 1.0);
            collectiveMoved = keys.plus > 0.1 || keys.minus > 0.1;
        }
    } else {
        const double axis     = std::clamp((input.collectiveBinds.hotas.position() + 1.0) / 2.0, 0.0, 1.0);
        const double axisPrev = input.collectiveAxisPrev.value_or(axis);
        input.collectiveAxisPrev = axis;
        collectiveValue = axis;
        collectiveMoved = std::abs(axis - axisPrev) > 0.0005;
    }
    input.inputCollective      = collectiveValue;
    input.inputCollectiveMoved = collectiveMoved;
    input.inputCollectiveKey   = collectiveKey;

    return true;
}

}
