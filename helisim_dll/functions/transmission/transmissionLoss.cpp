/* ----------------------------------------------------------------------------
Function: transmissionLoss

Description:
    What the drivetrain takes on top of what the rotors ask of the engines: the
    pack's drivetrainDrag, a constant share of the engines' 100% torque, and its
    drivetrainLoss, a share of the torque going through - gear teeth and bearings.

Parameters:
    heli   - The helicopter [Heli]
    demand - What the rotors ask, Nm at the engine shaft [Number]

Returns:
    Nm at the engine shaft [Number]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>

namespace bmkhs {

double transmissionLoss(const Heli& heli, double demand) {
    double loss = std::max(demand, 0.0) * heli.drivetrainLoss;
    for (const Engine& engine : heli.engines) loss += engine.refTq * heli.drivetrainDrag;
    return loss;
}

}
