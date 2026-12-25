/* ----------------------------------------------------------------------------
Function: fuelTankVarName

Description:
    Validates a tank's variableName and returns the full variable prefix Core
    publishes it under: variableName = "fwdTank" is bmkhs_fwdTank, so its
    variables are bmkhs_fwdTankMass, bmkhs_fwdTankMax and so on. A name written
    with bmkhs_ already is taken as it is.

    A name missing or used twice is said, and a fallback used in its place.

Parameters:
    heli      - The helicopter [Heli]
    tank      - The tank's config entry [Config]
    kind      - "FuelTank" or "AuxTank" [String]
    index     - Tank number, from 1 [Number]
    seenNames - Full names earlier tanks have [Array]

Returns:
    The full variable prefix, e.g. "bmkhs_fwdTank" [String]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>
#include <cctype>

namespace bmkhs {

std::string fuelTankVarName(Heli& heli, const Config& tank, const std::string& kind, int index, const std::vector<std::string>& seenNames) {
    std::string raw = getText(tank, "variableName");
    if (raw.starts_with("bmkhs_")) raw = raw.substr(6);

    std::string fallback = "bmkhs_";
    for (const char c : kind) fallback += static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    fallback += std::to_string(index);

    if (raw.empty()) {
        utilConfigError(heli, "[BMKHS] FUEL CONFIG ERROR: " + kind + std::to_string(index) + " has no variableName. Falling back to "
            + fallback + " - the aircraft's displays will not find this tank.");
        return fallback;
    }

    const std::string name = "bmkhs_" + raw;
    if (std::any_of(seenNames.begin(), seenNames.end(), [&name](const std::string& seen) { return configSameName(seen, name); })) {
        utilConfigError(heli, "[BMKHS] FUEL CONFIG ERROR: " + kind + std::to_string(index) + " reuses variableName '" + raw
            + "', already taken by an earlier tank. Falling back to " + fallback + " - fix the config, two tanks cannot share one variable.");
        return fallback;
    }
    return name;
}

}
