/* ----------------------------------------------------------------------------
Function: environmentPressure

Description:
    The standard atmosphere's pressure at a pressure altitude.

Parameters:
    altitude - Pressure altitude, m [Number]

Returns:
    The pressure, hPa
---------------------------------------------------------------------------- */
#include "functions/environment/environment.h"

#include "functions/core/core.hpp"

namespace bmkhs {

double environmentPressure(double altitude) {
    return ISA_PRESSURE_HPA * std::pow(1.0 - ((ISA_LAPSE * altitude) / ISA_TEMP_K), ISA_EXPONENT);
}

}
