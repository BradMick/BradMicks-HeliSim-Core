/* ----------------------------------------------------------------------------
Function: inputRateCommand

Description:
    Keyboard or mouse cyclic on one axis, or the pedal while auto pedal has it held. The control
    commands a rate and releasing it holds the attitude. The control is driven from the error
    between the commanded and the measured rate.

Parameters:
    heli       - The helicopter [Heli]
    deltaTime  - Frame time [Number]
    axis       - Pitch, roll or yaw [ControlAxis]
    key        - The key or mouse, in the control's sense: + forward, + left, + right pedal, -1..1 [Number]
    isKeyboard - The control is a key: the cyclic's rate builds up, a short press of the pedal is a tap at the tap rate [Boolean]
    measured   - Measured rate in the control's sense: + nose down, + roll left, + yaw right, deg/s [Number]
    attitude   - Pitch (+ nose up), bank (+ right) or minus the heading, deg [Number]
    onGround   - Weight on the ground [Boolean]
    share      - Share of its rate the key asks for; the rest asks rest. 0 on the wheels, under 1 climbing out of a rolling takeoff [Number]
    rest       - The rate the rest of the key asks for, in the control's sense, deg/s [Number]
    ease       - The pedal's: taking the control, the rate asked builds from start at this, deg/s2; 0 at once. The cyclic's has its own [Number]
    start      - The rate it builds from, in the control's sense, deg/s [Number]

Returns:
    The control, in its own sense [Number]
---------------------------------------------------------------------------- */
#include "functions/input/input.h"

#include "functions/core/core.h"
#include "functions/core/core.hpp"
#include "functions/util/util.h"

#include <algorithm>
#include <cmath>

namespace bmkhs {

double inputRateCommand(Heli& heli, double deltaTime, ControlAxis axis, double key, bool isKeyboard, double measured,
    double attitude, bool onGround, double share, double rest, double ease, double start) {
    Input& input = heli.input;
    Fmc& fmc     = heli.fmc;
    RateCommand* rateCommand = &input.rateCommandPitch;
    double* trim             = &fmc.forceTrimPosPitch;
    if (axis == ControlAxis::roll) {
        rateCommand = &input.rateCommandRoll;
        trim        = &fmc.forceTrimPosRoll;
    } else if (axis == ControlAxis::yaw) {
        rateCommand = &input.rateCommandYaw;
        trim        = &fmc.forceTrimPosYaw;
    }
    Pid& pid    = rateCommand->pid;
    double ref  = rateCommand->ref;
    double held = rateCommand->held;
    const double rateTap  = rateCommand->rateTap;
    const double rateHold = rateCommand->rateHold;

    //A mouse at rest is not exactly zero
    if (std::abs(key) < RATECMD_DEADBAND) key = 0.0;

    //Taking the axis, or resting on the ground: hold the attitude the aircraft has
    if (!rateCommand->on || (onGround && key == 0)) ref = attitude;
    //Nothing rotates on the ground for the loop to wind up against - but wheels turn the aircraft in yaw
    if (!rateCommand->on || (onGround && (axis != ControlAxis::yaw || heli.suspension.numWheels == 0))) pidReset(pid);

    const bool released = held > 0 && key == 0;
    held = (key != 0) ? held + deltaTime : 0.0;

    //The rate asked for, in the cyclic's sense
    double command = 0.0;
    if (key != 0) {
        //A pedal key's tap is slow, its hold quick. The mouse's travel is the rate.
        command = key * ((axis == ControlAxis::yaw && isKeyboard && held <= RATECMD_TAP_TIME) ? rateTap : rateHold);
        //On the wheels, or climbing out of a rolling takeoff, the key is all or partly the ground's
        if (share < 1.0) command = share * command + (1.0 - share) * rest;
        //Eased in as the control is taken
        if (ease > 0.0) {
            const double from = rateCommand->on ? rateCommand->rate : start;
            command = from + std::clamp(command - from, -ease * deltaTime, ease * deltaTime);
        }
        //A cyclic key's builds from nothing, as a hand moves the stick
        if (axis != ControlAxis::yaw && isKeyboard) {
            const double sense = (command < 0.0) ? -1.0 : 1.0;
            const double was   = std::max(rateCommand->on ? sense * rateCommand->rate : 0.0, 0.0);
            command = sense * std::min(std::abs(command), was + (rateHold * deltaTime / RATECMD_EASE_CYCLIC));
        }
    } else {
        //Hold where the rate asked for would have stopped: a tap is let go before the aircraft has turned. Forward and left both lower the attitude
        if (released) ref = attitude - rateCommand->rate * RATECMD_COAST;
        command = RATECMD_HOLD_GAIN * simplifyAngle180(attitude - ref);
        command = std::clamp(command, -rateHold, rateHold);
    }

    rateCommand->ref  = ref;
    rateCommand->held = held;
    rateCommand->rate = command;
    rateCommand->on   = true;

    //Cyclic from the rate error; its derivative is the angular acceleration. On the wheels no integral: nothing
    //damps the yaw there, so what it gathers getting up to the rate would carry the turn past it.
    double out = std::clamp(pidRun(pid, deltaTime, command, measured, !onGround), -1.0, 1.0);

    //Trim - where a centred stick rests, so another crew member takes the controls without a jump
    double settled = rateCommand->settled;
    settled = (key == 0 && !onGround && std::abs(measured) < RATECMD_TRIM_RATE && std::abs(command) < RATECMD_TRIM_RATE)
        ? settled + deltaTime : 0.0;
    if (fmc.fmcTrimOn) {
        //Neutral on the ground
        if (onGround) {
            const double rest = (axis == ControlAxis::pitch) ? heli.cyclicNeutral[0] : (axis == ControlAxis::roll) ? heli.cyclicNeutral[1] : 0.0;
            *trim = utilSmooth(*trim, rest, deltaTime, RATECMD_TRIM_TIME);
        }
        //Settled with the control released: the stick's position becomes the trim and the stick centres
        if (settled > RATECMD_TRIM_TIME && std::abs(out) > RATECMD_DEADBAND) {
            *trim = (axis == ControlAxis::yaw) ? std::clamp(inputFromTrim(out, *trim), -1.0, 1.0) : inputCyclic(out, *trim);
            pidReset(pid);
            out     = 0.0;
            settled = 0.0;
        }
    }
    rateCommand->settled = settled;

    return out;
}

}
