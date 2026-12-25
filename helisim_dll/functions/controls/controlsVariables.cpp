/* ----------------------------------------------------------------------------
Function: controlsVariables

Description:
    Reads the aircraft's declared controls once (controls.hpp) and seeds each
    at its rest position, so a gate that names one finds it when the component
    graph is built. Runs before systemsComponents.

Parameters:
    heli   - The helicopter [Heli]
    config - The aircraft's class BMKHS_HeliSim [Config]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>

namespace bmkhs {

void controlsVariables(Heli& heli, const Config& config) {
    Controls& controls = heli.controls;
    controls = Controls{};

    for (const std::unique_ptr<Config>& c : configPath(config, "Controls").classes) {
        Control ctl;
        ctl.variableName = getText(*c, "variableName");
        const std::string varName = "bmkhs_" + ctl.variableName;
        ctl.idxVar      = varName + "Idx";
        ctl.valVar      = varName + "Val";
        ctl.onVar       = varName + "On";
        ctl.gateWhyVar  = varName + "GateWhy";
        ctl.enabledBy   = getArray(*c, "enabledBy");
        ctl.inhibitedBy = getArray(*c, "inhibitedBy");
        ctl.wraps       = getNumber(*c, "wraps") > 0.0;
        ctl.networked   = getNumber(*c, "networked") > 0.0;
        ctl.steps       = isNumber(*c, "steps") ? getNumber(*c, "steps") : 1.0;
        ctl.interlocked = !ctl.enabledBy.empty() || !ctl.inhibitedBy.empty();

        for (const std::unique_ptr<Config>& p : configPath(*c, "Positions").classes) {
            ControlPosition position;
            position.name        = p->name;
            position.flagVar     = varName + "_" + p->name;
            position.value       = getNumber(*p, "value");
            position.springsBack = getNumber(*p, "springsBack") > 0.0;
            position.enabledBy   = getArray(*p, "enabledBy");
            position.inhibitedBy = getArray(*p, "inhibitedBy");
            ctl.interlocked = ctl.interlocked || !position.enabledBy.empty() || !position.inhibitedBy.empty();
            ctl.positions.push_back(std::move(position));
        }
        //A control with no positions has nothing to move to.
        if (ctl.positions.empty()) continue;

        if (isArray(*c, "crew")) {
            ctl.crew.emplace();
            for (const ConfigValue& seat : getArray(*c, "crew")) {
                if (const std::string* name = std::get_if<std::string>(&seat.value)) ctl.crew->push_back(*name);
            }
        }

        const int last = static_cast<int>(ctl.positions.size()) - 1;
        ctl.rest = std::clamp(static_cast<int>(getNumber(*c, "rest")), 0, last);
        if (isNumber(*c, "running")) ctl.running = std::clamp(static_cast<int>(getNumber(*c, "running")), 0, last);

        controls.ctrlIndex[ctl.variableName] = static_cast<int>(controls.ctrlList.size());
        controls.ctrlList.push_back(std::move(ctl));
    }

    for (const Control& ctl : controls.ctrlList) {
        const double value = ctl.positions[ctl.rest].value;
        varSeed(heli, ctl.gateWhyVar, std::string());
        varSeed(heli, ctl.idxVar, static_cast<double>(ctl.rest), ctl.networked);
        varSeed(heli, ctl.valVar, value, ctl.networked);
        varSeed(heli, ctl.onVar, value != 0.0, ctl.networked);
        for (std::size_t p = 0; p < ctl.positions.size(); ++p) {
            varSeed(heli, ctl.positions[p].flagVar, static_cast<int>(p) == ctl.rest, ctl.networked);
        }
    }
}

}
