/* ----------------------------------------------------------------------------
Function: airfoilCoefs

Description:
    A section's lift and drag coefficients at an angle of attack and a Mach.

    A section by Mach is read between the two columns either side, the end ones
    held past them, and no other column is worked out. A low speed section gives
    its {AoA, CL, CD} at any. Only the half of the table the angle is in is
    searched, from no angle out.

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

#include <algorithm>
#include <array>
#include <span>
#include <vector>

namespace bmkhs {

AirfoilCoefs airfoilCoefs(const Airfoil& airfoil, double aoa, double mach) {
    static const AirfoilTable none;     //a section not declared: no lift
    const std::vector<AirfoilTable>& columns = (aoa < airfoil.split) ? airfoil.below : airfoil.above;
    const std::vector<double>& machs         = airfoil.mach;
    InterpSegment<std::array<double, 4>> at;
    if (machs.size() < 2) {
        const auto row = mathLinearInterp(columns.empty() ? none : columns[0], aoa, &at);
        return {row[1], row[2], at.slopes[1], at.slopes[2], at.low, at.high};
    }

    //The column either side of the blade's Mach, the end one alone past it: {Mach, CL, CD, their slopes} at this angle, read at that Mach
    const auto upper        = static_cast<std::size_t>(std::find_if(machs.begin(), machs.end(), [mach](double column) { return column > mach; }) - machs.begin());
    const std::size_t first = (upper > 0) ? upper - 1 : 0;
    const std::size_t last  = std::min(upper, machs.size() - 1);
    std::array<std::array<double, 5>, 2> byMach{};
    for (std::size_t m = first; m <= last; ++m) {
        const auto row     = mathLinearInterp(columns[m], aoa, &at);
        byMach[m - first] = {machs[m], row[1], row[2], at.slopes[1], at.slopes[2]};
    }
    const auto coefs = mathLinearInterp(std::span(byMach).first(last - first + 1), mach);
    return {coefs[1], coefs[2], coefs[3], coefs[4], at.low, at.high};
}

}
