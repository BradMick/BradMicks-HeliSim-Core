/* ----------------------------------------------------------------------------
Function: actuatorVariables

Description:
    Loads the aircraft's hydraulic boost and seeds each control's mechanical lag.

Parameters:
    heli   - The helicopter [Heli]
    config - The aircraft's HeliSim config [Config]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/actuator/actuator.h"

#include "functions/core/core.h"

namespace bmkhs {

void actuatorVariables(Heli& heli, const Config& config) {
    Actuator& actuator = heli.actuator;

    //Hydraulic boost - an aircraft without an FMC declares it to keep its controls crisp. Undeclared,
    //the controls are mechanical. hydBoostOn is the boost switch.
    actuator.hydBoost     = isClass(config, "HydraulicBoost");
    actuator.hydBoostGate = getArray(configPath(config, "HydraulicBoost"), "gate");
    actuator.hydBoostOn   = true;

    actuator.lagPitch = ActuatorLag{};
    actuator.lagYaw   = ActuatorLag{};
    actuator.lagRoll  = ActuatorLag{};
    actuator.lagColl  = ActuatorLag{};
}

}
