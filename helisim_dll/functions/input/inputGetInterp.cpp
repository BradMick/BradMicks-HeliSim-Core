/* ----------------------------------------------------------------------------
Function: inputGetInterp

Description:
    A control over its trim.

Parameters:
    currentInput  - The input [Number]
    previousInput - The trim [Number]

Returns:
    The control, -1 to 1 [Number]
---------------------------------------------------------------------------- */
#include "functions/input/input.h"

#include <algorithm>
#include <cmath>

namespace bmkhs {

double inputGetInterp(double currentInput, double previousInput) {
    //The input is the share of the travel left from the trim to the stop on its side - full input reaches the stop
    const double targetOutput = (currentInput > 0.0) ? 1.0 : ((currentInput < 0.0) ? -1.0 : previousInput);
    return std::clamp(previousInput + (targetOutput - previousInput) * std::abs(currentInput), -1.0, 1.0);
}

}
