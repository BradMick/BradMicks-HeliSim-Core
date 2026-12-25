/* ----------------------------------------------------------------------------
Function: trimVariables

Description:
    Loads the aircraft's declared trim (class Trim - see \bmkhs_helisim\fmc.hpp).
    Force trim is always there; no class Trim is force trim with no beep.

Parameters:
    heli   - The helicopter [Heli]
    config - The aircraft's HeliSim config [Config]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/trim/trim.h"

#include "functions/core/core.h"

#include "fmc.hpp"

namespace bmkhs {

void trimVariables(Heli& heli, const Config& config) {
    heli.trim = Trim{};

    //Beep - undeclared, the aircraft has none
    if (const Config* beep = configClass(configPath(config, "Trim"), "Beep")) {
        TrimBeep declared{getArray(*beep, "gate"), TRIM_BEEP_RATE};
        if (isArray(*beep, "rate")) {
            const std::vector<double> rate = configNumbers(getArray(*beep, "rate"));
            for (std::size_t i = 0; i < 2; ++i) declared.rate[i] = i < rate.size() ? rate[i] : 0.0;
        }
        heli.trim.beep = std::move(declared);
    }

    //Trim switch state as last seen by trimUpdate - the change is what captures or zeroes
    heli.trim.trimOn = true;
}

}
