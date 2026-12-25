/* ----------------------------------------------------------------------------
Function: utilGateOpen

Description:
    Whether a gate[] holds - the same form as a component gate: each entry a
    variable name, or {circuit, threshold}; all must hold. An empty gate holds.

Parameters:
    heli - The helicopter [Heli]
    gate - The gate [Array]

Returns:
    Holds [Boolean]
---------------------------------------------------------------------------- */
#include "functions/util/util.h"

#include "functions/core/core.h"
#include "functions/systems/systems.h"

namespace bmkhs {

bool utilGateOpen(const Heli& heli, const ConfigArray& gate) {
    for (const ConfigValue& entry : gate) {
        if (const std::string* variable = std::get_if<std::string>(&entry.value)) {
            if (!varTrue(heli, *variable)) return false;
            continue;
        }
        const ConfigArray* circuit = std::get_if<ConfigArray>(&entry.value);
        if (!circuit) return false;

        const std::string* name   = (circuit->size() > 0) ? std::get_if<std::string>(&(*circuit)[0].value) : nullptr;
        const double* threshold   = (circuit->size() > 1) ? std::get_if<double>(&(*circuit)[1].value) : nullptr;
        if (systemCircuit(heli, name ? *name : std::string()) < (threshold ? *threshold : 0.0)) return false;
    }
    return true;
}

}
