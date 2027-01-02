/* ----------------------------------------------------------------------------
Function: transmissionVariables

Description:
    Seeds the transmission, stopped, and loads the drivetrain's own drag.

Parameters:
    heli   - The helicopter [Heli]
    config - The aircraft's HeliSim config [Config]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

namespace bmkhs {

void transmissionVariables(Heli& heli, const Config& config) {
    heli.xmsnOutputRpm = 0.0;
    heli.xmsnDeltaRpm  = 0.0;
    //Drivetrain drag - constant torque, as a fraction of each engine's 100% torque. 0 when not declared
    heli.drivetrainDrag = getNumber(config, "drivetrainDrag");
    //And what it loses of the torque going through, a share. 0 when not declared
    heli.drivetrainLoss = getNumber(config, "drivetrainLoss");
}

}
