/* ----------------------------------------------------------------------------
Function: coreHeli

Description:
    The helicopter a caller's number stands for. A number not seen before is a
    new helicopter, with nothing initialised.

Parameters:
    heli - The caller's number for the aircraft [Number]

Returns:
    The helicopter
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <unordered_map>

namespace bmkhs {

Heli& coreHeli(int heli) {
    static std::unordered_map<int, Heli> helis;
    return helis[heli];
}

}
