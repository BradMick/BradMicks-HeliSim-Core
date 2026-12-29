/* ----------------------------------------------------------------------------
Function: inputFromTrim

Description:
    A control over its trim: pitch, roll or the pedals. The trim is where the
    input starts from, and the input is the share of the travel from there to the stop
    on its side. So from any trim a full input reaches the stop, -1 or 1, and
    no trim takes any of the control away.

Parameters:
    input - The input, -1 to 1 [Number]
    trim  - The trim, -1 to 1 [Number]

Returns:
    The control, -1 to 1 [Number]
---------------------------------------------------------------------------- */
#include "functions/input/input.h"

#include <algorithm>
#include <cmath>

namespace bmkhs {

double inputFromTrim(double input, double trim) {
    const double share = std::clamp(input, -1.0, 1.0);
    const double stop  = (share < 0.0) ? -1.0 : 1.0;

    return std::clamp(trim + ((stop - trim) * std::abs(share)), -1.0, 1.0);
}

}
