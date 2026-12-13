/* ----------------------------------------------------------------------------
Function: inputGetInterp

Description:
    A control over its trim.

Parameters:
    currentInput  - The input [Number]
    previousInput - The trim [Number]

Returns:
    The control [Number]
---------------------------------------------------------------------------- */
#include "functions/input/input.h"

namespace bmkhs {

double inputGetInterp(double currentInput, double previousInput) {
    //The input moves the control from its trim one for one, either way - full input is the trim ± 1.
    //Past the stops is allowed: the caller limits it.
    return previousInput + currentInput;
}

}
