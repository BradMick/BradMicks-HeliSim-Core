/* ----------------------------------------------------------------------------
Function: environmentDewPoint

Description:
    The dew point of a vapour pressure - absolute zero in dry air.

Parameters:
    vapour - Vapour pressure, hPa [Number]

Returns:
    The dew point, deg C
---------------------------------------------------------------------------- */
#include "functions/environment/environment.h"

#include "functions/core/core.hpp"

namespace bmkhs {

double environmentDewPoint(double vapour) {
    if (vapour <= 0.0) return -DEG_C_TO_KELVIN;
    const double g = std::log(vapour / 6.112);
    return (243.12 * g) / (17.62 - g);
}

}
