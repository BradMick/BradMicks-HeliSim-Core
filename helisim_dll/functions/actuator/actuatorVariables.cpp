/* ----------------------------------------------------------------------------
Function: actuatorVariables

Description:
    Loads the aircraft's hydraulic boost or mechanical controls and seeds each control's mechanical lag.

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

    //Rods, cables and bellcranks from the stick to the swashplate, no hydraulics: the stick lags by lagCyclic and the pedals by lagPedals, s, and nothing freezes them
    actuator.mechanicalControls = isClass(config, "MechanicalControls");
    actuator.mechanicalLagCyclic = getNumber(configPath(config, "MechanicalControls"), "lagCyclic");
    actuator.mechanicalLagPedals = getNumber(configPath(config, "MechanicalControls"), "lagPedals");

    actuator.lagPitch = ActuatorLag{};
    actuator.lagYaw   = ActuatorLag{};
    actuator.lagRoll  = ActuatorLag{};
    actuator.lagColl  = ActuatorLag{};
}

}
