#ifndef BMKHS_HELISIM_DLL_SUSPENSION_H
#define BMKHS_HELISIM_DLL_SUSPENSION_H

#include "functions/math/math.h"

#include <optional>
#include <vector>

namespace bmkhs {

//Where the wheels hold a parked aircraft
struct SuspHeldPose {
    Vec3 posASL;
    Vec3 vectorDir;
    Vec3 vectorUp;
};

//The wheels. Only what the state group reads is here; the rest comes with the suspension's own functions.
//It starts as fn_suspensionVariables leaves an aircraft that declares no wheels.
struct Suspension {
    int numWheels = 0;
    int wheelWow = -1;                          //the squat-switch wheel, or -1 for any wheel
    std::vector<double> wheelCompression;       //per wheel; -1 off the ground
    std::optional<SuspHeldPose> suspHeldPose;   //none while the wheels are not holding it
};

}

#endif
