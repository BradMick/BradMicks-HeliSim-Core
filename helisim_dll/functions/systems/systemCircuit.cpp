/* ----------------------------------------------------------------------------
Function: systemCircuit

Description:
    What a circuit is carrying, in whatever unit its domain uses - PSI, volts,
    Nr as a fraction. Highest feeder wins rather than summing, so two pumps
    give 3000 psi and not 6000. Capacity and load are not modelled.

Parameters:
    heli    - The helicopter [Heli]
    circuit - Circuit name, as declared by whatever feeds or reads it [String]

Returns:
    The circuit's value, or 0 if nothing feeds it [Number]
---------------------------------------------------------------------------- */
#include "functions/systems/systems.h"

#include "functions/core/core.h"

namespace bmkhs {

double systemCircuit(const Heli& heli, const std::string& circuit) {
    if (circuit.empty()) return 0.0;

    const auto fed = heli.systems.sysCircuits.find(circuit);
    return (fed != heli.systems.sysCircuits.end()) ? fed->second : 0.0;
}

}
