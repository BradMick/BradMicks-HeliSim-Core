/* ----------------------------------------------------------------------------
Function: environmentGiven

Description:
    The air the aircraft is in, where the sim has its own - DCS. Its
    temperature, pressure, density and wind are taken as they are, so the
    aircraft flies in the same air as everything else in the mission. No
    humidity comes with it, so the air is dry. The wind has its gusts in it
    already, so none is added and it is not eased.

    Not in the SQF: Arma has no air of its own to give.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include "functions/core/core.hpp"

namespace bmkhs {

void environmentGiven(Heli& heli) {
    const Settings& settings = coreSettings();
    Environment& env = heli.environment;

    env.fat      = heli.sim.airTemperature;
    env.pressure = heli.sim.airPressure;
    env.rho      = heli.sim.airDensity;
    //Pressure altitude, ft: the height the standard atmosphere has that pressure at - environmentPressure, turned
    //round. Through FEET_TO_METERS, as environment gets its pressure from its altitude, so the two agree exactly.
    env.barAlt   = ((ISA_TEMP_K / ISA_LAPSE) * (1.0 - std::pow(env.pressure / ISA_PRESSURE_HPA, 1.0 / ISA_EXPONENT))) / FEET_TO_METERS;
    env.dewPoint    = -DEG_C_TO_KELVIN;
    env.rainCooling = 0.0;

    const Vec3 windFelt = settings.windDisabled ? Vec3{} : heli.sim.airWind;
    environmentWind(heli, windFelt, Vec3{});
}

}
