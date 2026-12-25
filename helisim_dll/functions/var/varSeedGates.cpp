/* ----------------------------------------------------------------------------
Function: varSeedGates

Description:
    Declares every variable the aircraft's declarations read by name and nothing
    of Core's writes - a pack's own switch, named in a gate - so the entry knows
    to pass it on. False until it does.

Parameters:
    heli   - The helicopter [Heli]
    config - The aircraft's class BMKHS_HeliSim, or a class in it [Config]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

namespace bmkhs {

void varSeedGates(Heli& heli, const Config& config) {
    const auto seed = [&heli](const std::string& name) {
        if (!name.empty() && !varHas(heli, name)) varSeed(heli, name, false);
    };
    for (const char* list : {"gate", "enabledBy", "inhibitedBy"}) {
        for (const ConfigValue& entry : getArray(config, list)) {
            if (const std::string* name = std::get_if<std::string>(&entry.value)) seed(*name);
        }
    }
    seed(getText(config, "startedBy"));
    for (const std::unique_ptr<Config>& child : config.classes) varSeedGates(heli, *child);
}

}