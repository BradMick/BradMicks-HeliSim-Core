/* ----------------------------------------------------------------------------
Function: environmentSaturation

Description:
    Saturation vapour pressure at a temperature (WMO-No. 8).

Parameters:
    temperature - deg C [Number]

Returns:
    The vapour pressure, hPa
---------------------------------------------------------------------------- */
#include "functions/environment/environment.h"

namespace bmkhs {

double environmentSaturation(double temperature) {
    return 6.112 * std::exp((17.62 * temperature) / (243.12 + temperature));
}

}
