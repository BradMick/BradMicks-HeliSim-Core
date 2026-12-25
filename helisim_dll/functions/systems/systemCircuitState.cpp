/* ----------------------------------------------------------------------------
Function: systemCircuitState

Description:
    Publishes whether each circuit the aircraft named is up. A bus being up is
    a fact about the circuit, not something drawing from it.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

namespace bmkhs {

void systemCircuitState(Heli& heli) {
    for (const SystemNamed& named : heli.systems.sysNamed) {
        varSet(heli, named.varName, systemCircuit(heli, named.circuit) >= named.minValue);
    }
}

}
