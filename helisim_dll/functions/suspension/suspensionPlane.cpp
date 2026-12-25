/* ----------------------------------------------------------------------------
Function: suspensionPlane

Description:
    The upward normal of the least-squares plane through a set of points.

Parameters:
    points - Three or more positions [Array]

Returns:
    Unit normal, z positive [Vec3], or none when the points are in a line
---------------------------------------------------------------------------- */
#include "functions/suspension/suspension.h"

#include <cmath>

namespace bmkhs {

std::optional<Vec3> suspensionPlane(const std::vector<Vec3>& points) {
    if (points.size() < 3) return std::nullopt;

    //About the centroid, so the constant term drops out and world coordinates stay well conditioned
    Vec3 mid;
    for (const Vec3& point : points) mid = mid + point;
    mid = mid * (1.0 / static_cast<double>(points.size()));

    double sxx = 0.0;
    double sxy = 0.0;
    double syy = 0.0;
    double sxz = 0.0;
    double syz = 0.0;
    for (const Vec3& point : points) {
        const Vec3 p = point - mid;
        sxx += p.x * p.x;
        sxy += p.x * p.y;
        syy += p.y * p.y;
        sxz += p.x * p.z;
        syz += p.y * p.z;
    }

    //z = a x + b y
    const double det = (sxx * syy) - (sxy * sxy);
    if (std::abs(det) < 0.000001) return std::nullopt;
    const double a = ((syy * sxz) - (sxy * syz)) / det;
    const double b = ((sxx * syz) - (sxy * sxz)) / det;

    return vectorNormalized(Vec3{-a, -b, 1.0});
}

}
