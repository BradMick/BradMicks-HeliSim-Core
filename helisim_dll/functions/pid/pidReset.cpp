/* ----------------------------------------------------------------------------
Function: pidReset

Description:
    Clears what a PID loop carries, so engaging it again is not a step.

Parameters:
    pid - The loop [Pid]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/pid/pid.h"

namespace bmkhs {

void pidReset(Pid& pid) {
    //No previous error - the next run starts from its own, so engaging a loop is not a step
    pid.prevError.reset();
    pid.integral  = 0.0;
    pid.derivFilt = 0.0;
}

}
