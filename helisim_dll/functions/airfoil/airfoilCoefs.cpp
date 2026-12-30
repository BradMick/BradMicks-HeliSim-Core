/* ----------------------------------------------------------------------------
Function: airfoilCoefs

Description:
    A section's lift and drag coefficients at an angle of attack and a Mach.

    A section by Mach is read between the two columns either side, the end ones
    held past them. A low speed section gives its {AoA, CL, CD} at any.

Parameters:
    airfoil - The section [Airfoil]
    aoa     - deg [Number]
    mach    - [Number]

Returns:
    CL, CD, how fast each changes with the angle and the two rows' angles it is between [AirfoilCoefs] - between them a
    move of the angle needs no second read
---------------------------------------------------------------------------- */
#include "functions/airfoil/airfoil.h"
#include "functions/math/math.h"

#include <array>
#include <vector>

namespace bmkhs {

AirfoilCoefs airfoilCoefs(const Airfoil& airfoil, double aoa, double mach) {
    const std::vector<double>& machs = airfoil.mach;
    if (machs.size() < 2) {
        InterpSegment<std::array<double, 4>> at;
        const auto row = mathLinearInterp(airfoil.table, aoa, &at);
        return {row[1], row[2], at.slopes[1], at.slopes[2], at.low, at.high};
    }

    //{Mach, CL, CD, their slopes} at this angle, read at the blade's Mach
    std::vector<std::array<double, 5>> byMach;
    InterpSegment<std::array<double, 4>> at;
    byMach.reserve(machs.size());
    for (std::size_t m = 0; m < machs.size(); ++m) {
        const auto row = mathLinearInterp(airfoil.machTables[m], aoa, &at);
        byMach.push_back({machs[m], row[1], row[2], at.slopes[1], at.slopes[2]});
    }
    const auto coefs = mathLinearInterp(byMach, mach);
    return {coefs[1], coefs[2], coefs[3], coefs[4], at.low, at.high};
}

}
