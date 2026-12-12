/* ----------------------------------------------------------------------------
Function: utilGateOpen

Description:
    Whether a gate[] holds - the same form as a component gate: each entry a
    variable name, or {circuit, threshold}; all must hold. An empty gate holds.

    A variable name does not hold yet, whatever Core has set: the DLL keeps
    typed fields and reads none by name until the controls and systems are in.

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
        const ConfigArray* circuit = std::get_if<ConfigArray>(&entry.value);
        if (!circuit) return false;

        const std::string* name   = (circuit->size() > 0) ? std::get_if<std::string>(&(*circuit)[0].value) : nullptr;
        const double* threshold   = (circuit->size() > 1) ? std::get_if<double>(&(*circuit)[1].value) : nullptr;
        if (systemCircuit(heli, name ? *name : std::string()) < (threshold ? *threshold : 0.0)) return false;
    }
    return true;
}

}
