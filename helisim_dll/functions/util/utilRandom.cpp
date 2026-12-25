/* ----------------------------------------------------------------------------
Function: utilRandom

Description:
    A random number - the SQF's random.

Parameters:
    top - The number it stays under [Number]

Returns:
    0 up to top [Number]
---------------------------------------------------------------------------- */
#include "functions/util/util.h"

#include <random>

namespace bmkhs {

double utilRandom(double top) {
    static std::mt19937 source{std::random_device{}()};
    return std::uniform_real_distribution<double>(0.0, 1.0)(source) * top;
}

}