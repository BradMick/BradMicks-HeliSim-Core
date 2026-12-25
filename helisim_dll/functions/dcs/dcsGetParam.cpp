/* ----------------------------------------------------------------------------
Function: dcsGetParam

Description:
    ed_fm_get_param: what DCS asks of the aircraft for its rotors, gear and fuel, kg.
    DCS's propeller n is Core's rotor n, as the pack declares them: its rpm
    (coreRotorRpm), and its integrity, 1 less its damage. Every gear is down:
    Core has no gear that retracts. Anything else is 0.

Parameters:
    param - ed_fm_param_enum's number [Number]

Returns:
    The value [Number]
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/core/core.h"
#include "functions/damage/damage.h"
#include "functions/dcs/dcs.h"

#include <algorithm>

double dcsGetParam(unsigned param) {
    using namespace bmkhs;
    const Heli& heli = coreHeli(DCS_HELI);

    //A rotor's
    if (param < DCS_PARAM_ENGINE_END) {
        const int rotor      = static_cast<int>(param / DCS_PARAM_ENGINE_STRIDE);
        const unsigned which = param % DCS_PARAM_ENGINE_STRIDE;
        if (which == DCS_PARAM_PROPELLER_RPM) return coreRotorRpm(DCS_HELI, rotor);
        if (which == DCS_PARAM_PROPELLER_INTEGRITY) {
            if (rotor >= static_cast<int>(heli.simpleRotors.size())) return 1.0;
            return std::clamp(1.0 - damageGet(heli, heli.simpleRotors[rotor].damageRole), 0.0, 1.0);
        }
        return 0.0;
    }

    if (param == DCS_PARAM_INTERNAL_FUEL) return dcsGetInternalFuel();
    if (param == DCS_PARAM_TOTAL_FUEL) return dcsGetInternalFuel() + dcsGetExternalFuel();

    //A gear's
    if (param >= DCS_PARAM_GEAR_POST_STATE) {
        const unsigned offset = param - DCS_PARAM_GEAR_POST_STATE;
        if (offset % DCS_PARAM_SUSPENSION_STRIDE == 0 && offset / DCS_PARAM_SUSPENSION_STRIDE < DCS_PARAM_SUSPENSION_COUNT) {
            return 1.0;
        }
    }
    return 0.0;
}
