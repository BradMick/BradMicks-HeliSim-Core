/* ----------------------------------------------------------------------------
Function: fmcSas

Description:
    Stability augmentation: proportional rate damping on every axis, always. It holds no
    reference; the holds do, on top of it.

Parameters:
    heli - The helicopter [Heli]
    on   - Declared and its gate holding [Boolean]

Returns:
    Its pitch, roll and yaw [Array]
---------------------------------------------------------------------------- */
#include "functions/fmc/fmc.h"

#include "functions/core/core.h"

#include <algorithm>

namespace bmkhs {

std::array<double, 3> fmcSas(Heli& heli, bool on) {
    if (!on) return {0.0, 0.0, 0.0};

    Sas& sas               = *heli.fmc.sas;
    const Vec3 rate        = heli.state.angVelModelSpace;    //rad/s: pitch, roll, yaw
    const double deltaTime = heli.state.deltaTime;
    const auto damp = [deltaTime](Pid& pid, double measured, double authority) {
        return std::clamp(pidRun(pid, deltaTime, 0.0, measured), -authority, authority);
    };
    return {damp(sas.pitch, rate.x, sas.authority[0]), damp(sas.roll, rate.y, sas.authority[1]), damp(sas.yaw, rate.z, sas.authority[2])};
}

}