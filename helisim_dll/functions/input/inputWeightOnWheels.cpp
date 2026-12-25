/* ----------------------------------------------------------------------------
Function: inputWeightOnWheels

Description:
    Weight on the gear, as auto taxi and auto pedal go by it: the squat strut's
    compression as a fraction of its sag, or the most loaded wheel's where none
    is named.

Parameters:
    heli - The helicopter [Heli]

Returns:
    0 as the wheel lifts, 1 at static load and over [Number]
---------------------------------------------------------------------------- */
#include "functions/input/input.h"

#include "functions/core/core.h"

#include <algorithm>

namespace bmkhs {

double inputWeightOnWheels(const Heli& heli) {
    const Suspension& suspension = heli.suspension;
    double weight = 0.0;
    for (std::size_t i = 0; i < suspension.wheels.size(); ++i) {
        if (suspension.wheelWow >= 0 && static_cast<int>(i) != suspension.wheelWow) continue;
        weight = std::max(weight, suspension.wheelCompression[i] / suspension.wheels[i].sag);
    }
    return std::min(weight, 1.0);
}

}