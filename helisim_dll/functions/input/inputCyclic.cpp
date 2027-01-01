/* ----------------------------------------------------------------------------
Function: inputCyclic

Description:
    The cyclic on one axis: its trim and the stick off it, added. The same
    stick is the same travel from any trim, and a trim set where the stick is
    moves nothing. The pedals' is inputFromTrim.

Parameters:
    input - The stick, from its trim, -1 to 1 [Number]
    trim  - The trim, -1 to 1 [Number]

Returns:
    The control, -1 to 1 [Number]
---------------------------------------------------------------------------- */
#include "functions/input/input.h"

#include <algorithm>

namespace bmkhs {

double inputCyclic(double input, double trim) {
    return std::clamp(trim + std::clamp(input, -1.0, 1.0), -1.0, 1.0);
}

}
