/* ----------------------------------------------------------------------------
Function: environmentWetBulb

Description:
    The wet-bulb temperature of air: the temperature it reaches once rain has
    saturated it. The rain evaporates into the air until it can hold no more,
    and the heat for the evaporation comes out of the air itself, so it ends
    up cooler as well as wetter (Stull, Practical Meteorology, eq. 4.17 and
    4.18).

Parameters:
    temperature - The air's temperature, deg C [Number]
    vapour      - Its vapour pressure, hPa [Number]
    pressure    - Its pressure, hPa [Number]

Returns:
    The wet-bulb temperature, deg C [Number]
---------------------------------------------------------------------------- */
#include "functions/environment/environment.h"

#include "functions/core/core.hpp"

namespace bmkhs {

double environmentWetBulb(double temperature, double vapour, double pressure) {
    //The heat the air gives up in cooling to the wet-bulb is the heat of the vapour it gains in saturating
    //there. Halved in from 40 deg C below: 14 halvings is within 0.003 deg C.
    const double mixing = (VAPOUR_MASS_RATIO * vapour) / (pressure - vapour);
    double lo = temperature - 40.0;
    double hi = temperature;
    for (int i = 1; i <= 14; ++i) {
        const double mid = (lo + hi) / 2.0;
        const double saturated = environmentSaturation(mid);
        if ((SPECIFIC_HEAT_AIR * (temperature - mid)) > (LATENT_HEAT_VAPOUR * (((VAPOUR_MASS_RATIO * saturated) / (pressure - saturated)) - mixing))) lo = mid;
        else hi = mid;
    }
    return (lo + hi) / 2.0;
}

}
