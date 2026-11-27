/* ----------------------------------------------------------------------------
Function: environmentVariables

Description:
    Seeds the atmosphere, wind and gust state, then solves it once so an init
    that reads the conditions gets the real values.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>

#include "functions/core/core.hpp"

namespace bmkhs {

void environmentVariables(Heli& heli) {
    const Mission& mission = coreMission();
    Environment& env = heli.environment;

    env.barAlt      = 0.0;
    env.fat         = 0.0;
    env.pressure    = ISA_PRESSURE_HPA;
    env.dewPoint    = -DEG_C_TO_KELVIN;
    env.rho         = ISA_STD_DAY_AIR_DENSITY;
    env.rainCooling = 0.0;

    //What the environment eases, started where it is now
    env.envAgl     = std::max(heli.sim.posASL.z - std::max(heli.sim.terrainHeightASL, 0.0), 0.0);
    env.windSteady = Vec3{mission.wind.x, mission.wind.y, 0.0};
    env.gustState  = Vec3{};

    env.windSpeed         = 0.0;
    env.windDirFrom       = 0.0;
    env.velWindWorldSpace = Vec3{};
    env.velGustWorldSpace = Vec3{};

    environment(heli);
}

}
