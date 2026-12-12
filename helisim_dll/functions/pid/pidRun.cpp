/* ----------------------------------------------------------------------------
Function: pidRun

Description:
    Steps a PID loop one frame.

Parameters:
    pid        - The loop [Pid]
    deltaTime  - Frame time, s [Number]
    desiredVal - What it is to hold [Number]
    actualVal  - Where it is [Number]
    integrate  - false holds the integral at zero: proportional and derivative
                 only [Boolean]

Returns:
    The loop's output [Number]
---------------------------------------------------------------------------- */
#include "functions/pid/pid.h"

#include <algorithm>

namespace bmkhs {

double pidRun(Pid& pid, double deltaTime, double desiredVal, double actualVal, bool integrate) {
    const double error = desiredVal - actualVal;
    //Fresh from create or reset, the loop starts from where it is - no derivative kick
    const double prevError = pid.prevError.value_or(error);
    const double integral  = integrate ? std::min(std::max(pid.integral + (error * deltaTime), -pid.ki_clamp), pid.ki_clamp) : 0.0;
    const double rawDeriv  = (deltaTime == 0) ? 0.0 : (error - prevError) / deltaTime;

    //Derivative low-pass filter. Raw (error - prevError) / dt divides frame-to-frame error noise by a
    //jittery dt, so at the noise floor the derivative explodes and kd slams the output rail to rail.
    //A 1st-order low-pass kills that while keeping the low-frequency derivative every loop relies on.
    const double derivFilt  = pid.derivFilt.value_or(rawDeriv);
    const double derivative = derivFilt + (pid.dCoef * (rawDeriv - derivFilt));
    const double output     = (pid.kp * error) + (pid.ki * integral) + (pid.kd * derivative);

    pid.prevError = error;
    pid.integral  = integral;
    pid.derivFilt = derivative;

    return output;
}

}
