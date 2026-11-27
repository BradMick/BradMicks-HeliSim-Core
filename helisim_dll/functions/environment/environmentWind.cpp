/* ----------------------------------------------------------------------------
Function: environmentWind

Description:
    Publishes the wind the airframe feels and the gust on it: its speed, the
    direction it blows FROM, and both in world space for the airspeed
    stateVelocities works out. The end of fn_environment, shared with
    environmentGiven.

Parameters:
    heli     - The helicopter [Heli]
    windFelt - The wind, world space m/s [Vec3]
    gust     - The gust on it, world space m/s [Vec3]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

namespace bmkhs {

void environmentWind(Heli& heli, const Vec3& windFelt, const Vec3& gust) {
    Environment& env = heli.environment;

    const double windSpeed = vectorMagnitude(windFelt);
    env.windSpeed   = windSpeed;
    env.windDirFrom = windSpeed > 0.0
        ? std::fmod(std::round(std::fmod(atan2Deg(windFelt.x, windFelt.y) + 540.0, 360.0)), 360.0)
        : 0.0;

    env.velWindWorldSpace = windFelt;
    env.velGustWorldSpace = gust;
}

}
