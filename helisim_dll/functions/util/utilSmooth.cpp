/* ----------------------------------------------------------------------------
Function: utilSmooth

Description:
    Smooths a noisy value over a time in seconds, the same at any frame rate.

Parameters:
    previous  - The smoothed value last frame [Number or Vec3]
    now       - This frame's reading [Number or Vec3]
    deltaTime - Frame time, s [Number]
    time      - Smoothing time, s [Number]

Returns:
    The smoothed value [Number or Vec3]
---------------------------------------------------------------------------- */
#include "functions/util/util.h"

namespace bmkhs {

double utilSmooth(double previous, double now, double deltaTime, double time) {
    //The share of the way to the new reading this frame covers
    const double share = 1.0 - std::exp(-deltaTime / time);
    return previous + (now - previous) * share;
}

Vec3 utilSmooth(const Vec3& previous, const Vec3& now, double deltaTime, double time) {
    const double share = 1.0 - std::exp(-deltaTime / time);
    return previous + ((now - previous) * share);
}

}
