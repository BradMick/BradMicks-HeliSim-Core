/* ----------------------------------------------------------------------------
Function: pidCreate

Description:
    Makes a PID loop from a pack's {kp, ki, kd, limit}.

Parameters:
    kp    - Proportional gain [Number]
    ki    - Integral gain [Number]
    kd    - Derivative gain [Number]
    limit - The most the integral can push, in the loop's output units [Number]

Returns:
    The loop [Pid]
---------------------------------------------------------------------------- */
#include "functions/pid/pid.h"

namespace bmkhs {

Pid pidCreate(double kp, double ki, double kd, double limit) {
    Pid pid;
    pid.kp = kp;
    pid.ki = ki;
    pid.kd = kd;
    //limit - most the integral can push, output units; ki_clamp is its error-seconds
    pid.ki_clamp = (ki != 0) ? limit / ki : 0.0;
    return pid;
}

}
