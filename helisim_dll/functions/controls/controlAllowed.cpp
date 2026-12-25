/* ----------------------------------------------------------------------------
Function: controlAllowed

Description:
    Whether a control may move to a position: its enabledBy[] and
    inhibitedBy[], and that position's.

Parameters:
    heli   - The helicopter [Heli]
    index  - Which, in ctrlList [Number]
    pos    - Position index [Number]
    record - Write what stopped it to its GateWhy [Boolean]

Returns:
    It may move there [Boolean]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

namespace bmkhs {

namespace {

//The first of the entries that holds, or that does not, or null
const ConfigValue* firstThat(const Heli& heli, const ConfigArray& entries, bool holds) {
    for (const ConfigValue& entry : entries) {
        if (utilGateOpen(heli, ConfigArray{entry}) == holds) return &entry;
    }
    return nullptr;
}

//A gate's circuit, or its variable without bmkhs_
std::string gateName(const ConfigValue& entry) {
    if (const ConfigArray* circuit = std::get_if<ConfigArray>(&entry.value)) {
        const std::string* name = circuit->empty() ? nullptr : std::get_if<std::string>(&(*circuit)[0].value);
        return name ? *name : std::string();
    }
    const std::string* name = std::get_if<std::string>(&entry.value);
    return (name && name->size() > 6) ? name->substr(6) : std::string();
}

}

bool controlAllowed(Heli& heli, int index, int pos, bool record) {
    if (index < 0 || index >= static_cast<int>(heli.controls.ctrlList.size())) return false;
    const Control& ctl = heli.controls.ctrlList[index];
    if (pos < 0 || pos >= static_cast<int>(ctl.positions.size())) return false;
    const ControlPosition& position = ctl.positions[pos];

    const ConfigValue* why = nullptr;
    if (ctl.interlocked) {
        why = firstThat(heli, ctl.enabledBy, false);
        if (!why) why = firstThat(heli, position.enabledBy, false);
        if (!why) why = firstThat(heli, ctl.inhibitedBy, true);
        if (!why) why = firstThat(heli, position.inhibitedBy, true);
    }
    if (record) varSet(heli, ctl.gateWhyVar, why ? gateName(*why) : std::string());
    return !why;
}

}
