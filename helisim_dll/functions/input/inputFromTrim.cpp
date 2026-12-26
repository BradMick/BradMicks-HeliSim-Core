/* ----------------------------------------------------------------------------
Function: inputFromTrim

Description:
    A control over its trim: pitch, roll or the pedals. The trim is the input's
    zero: it moves the control from there one for one, a full 1 either way. So off a trim
    that is not centered it goes past 1. The rotors take that; what is saved as
    a trim or drawn is held to -1 to 1 by whoever saves or draws it.

Parameters:
    input - The input, -1 to 1 [Number]
    trim  - The trim, -1 to 1 [Number]

Returns:
    The control, the trim + or - 1 at the most [Number]
---------------------------------------------------------------------------- */
#include "functions/input/input.h"

#include <algorithm>

namespace bmkhs {

double inputFromTrim(double input, double trim) {
    return trim + std::clamp(input, -1.0, 1.0);
}

}
