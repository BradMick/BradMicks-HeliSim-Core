/* ----------------------------------------------------------------------------
Function: environmentGusts

Description:
    The gust on the steady wind: the Dryden turbulence model of MIL-F-8785C.

    Its strength follows the wind. Below 1,000 ft above the ground the
    vertical gust is a tenth of the wind at 20 ft - the mission's wind stands
    for it - and the gusts along and across the wind are stronger the nearer
    the ground; a gust's size grows with height. Above 2,000 ft the
    specification's table gives the strength (figure 7: light, moderate and
    severe, which it pairs with 15, 30 and 45 kt of wind), read between its
    rows by the wind. The mission's gusts setting scales the result, none at 0
    and the specification's own at 1.

    The specification has the aircraft fly through the gusts at its
    airspeed. Here that is its speed through the air mass, so in a hover the
    gusts blow past at the wind's speed.

Parameters:
    heli      - The helicopter [Heli]
    wind      - The steady wind, world space m/s [Vec3]
    agl       - Height above the ground, m [Number]
    deltaTime - Frame time, s [Number]

Returns:
    The gust, world space m/s [Vec3]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>
#include <random>

#include "functions/core/core.hpp"

namespace bmkhs {
namespace {

//A draw from the bell curve, made the way the SQF makes one
double noise() {
    static std::mt19937 generator{std::random_device{}()};
    static std::uniform_real_distribution<double> random(0.0, 1.0);
    return std::sqrt(-2.0 * std::log(std::max(random(generator), 0.000001))) * cosDeg(random(generator) * 360.0);
}

}

Vec3 environmentGusts(Heli& heli, const Vec3& wind, double agl, double deltaTime) {
    Environment& env = heli.environment;

    const double windSpeed = vectorMagnitude(wind);
    const double severity  = coreMission().gusts;
    if (severity <= 0.0 || windSpeed <= 0.0) {
        env.gustState = Vec3{};
        return Vec3{};
    }

    //Height above ground, and the speed through the air mass
    const double h = std::max(agl, GUST_HEIGHT_MIN);
    const double v = std::max(vectorMagnitude(heli.sim.velocity - wind), GUST_AIRSPEED_MIN);

    //Below 1,000 ft: strength from the wind, size from the height. The specification's shape is per foot.
    const double low   = std::min(h, GUST_LOW_TOP);
    const double shape = 0.177 + (0.000823 * METERS_TO_FEET * low);
    double lu = low / std::pow(shape, 1.2);
    double lw = low;
    double sw = 0.1 * windSpeed;
    double su = sw / std::pow(shape, 0.4);
    if (h > GUST_LOW_TOP) {
        //Above 2,000 ft: the specification's table - [height ft, light, moderate, severe], ft/s - read at this
        //height and between its rows by the wind; from 1,000 to 2,000 ft, between the two
        constexpr std::array<std::array<double, 4>, 12> intensity{{
            {  500.0,  6.6,  8.6, 15.6},
            { 1750.0,  6.9,  9.6, 17.6},
            { 3750.0,  7.4, 10.6, 23.0},
            { 7500.0,  6.7, 10.1, 23.6},
            {15000.0,  4.6,  8.0, 22.1},
            {25000.0,  2.7,  6.6, 20.0},
            {35000.0,  0.4,  5.0, 16.0},
            {45000.0,  0.0,  4.2, 15.1},
            {55000.0,  0.0,  2.7, 12.1},
            {65000.0,  0.0,  0.0,  7.9},
            {75000.0,  0.0,  0.0,  6.2},
            {80000.0,  0.0,  0.0,  5.1}
        }};
        const std::array<double, 4> row = mathLinearInterp(intensity, h * METERS_TO_FEET);
        const std::array<double, 4> steps{0.0, row[1] * FEET_TO_METERS, row[2] * FEET_TO_METERS, row[3] * FEET_TO_METERS};
        const double at      = std::min(std::max(windSpeed / GUST_WIND_STEP, 0.0), 3.0);
        const int    lowStep = std::min(static_cast<int>(std::floor(at)), 2);
        const double high    = steps[lowStep] + ((steps[lowStep + 1] - steps[lowStep]) * (at - lowStep));
        const double blend   = std::min(std::max((h - GUST_LOW_TOP) / (GUST_HIGH_BASE - GUST_LOW_TOP), 0.0), 1.0);
        lu = GUST_LOW_TOP + (blend * (GUST_HIGH_SIZE - GUST_LOW_TOP));
        lw = lu;
        su = sw + (blend * (high - sw));
        sw = su;
    }
    su = su * severity;
    sw = sw * severity;

    //Each component eases toward zero and is pushed by its own noise, at a rate set by how fast the aircraft
    //crosses a gust: the specification's filters (Yeager, NASA CR-1998-206937, eq. 30-32), stepped exactly so
    //the gusts are the same at any frame rate
    const double keepU = std::exp(-deltaTime * v / lu);
    const double keepV = std::exp(-2.0 * deltaTime * v / lu);
    const double keepW = std::exp(-2.0 * deltaTime * v / lw);
    const double gustU = (keepU * env.gustState.x) + (su * std::sqrt(1.0 - (keepU * keepU)) * noise());
    const double gustV = (keepV * env.gustState.y) + (su * std::sqrt(1.0 - (keepV * keepV)) * noise());
    const double gustW = (keepW * env.gustState.z) + (sw * std::sqrt(1.0 - (keepW * keepW)) * noise());
    env.gustState = Vec3{gustU, gustV, gustW};

    //Along the wind, across it, and vertical
    const double alongX = wind.x / windSpeed;
    const double alongY = wind.y / windSpeed;
    return Vec3{
        (alongX * gustU) + (alongY * gustV),
        (alongY * gustU) - (alongX * gustV),
        gustW
    };
}

}
