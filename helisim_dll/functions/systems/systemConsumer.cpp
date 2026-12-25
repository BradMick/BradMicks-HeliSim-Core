/* ----------------------------------------------------------------------------
Function: systemConsumer

Description:
    Publishes whether each consumer has supply: any one of the circuits it
    names, or all of them with needsAll. What that means is the aircraft's
    business.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>

namespace bmkhs {

void systemConsumer(Heli& heli) {
    for (const SystemConsumer& consumer : heli.systems.sysConsumers) {
        const auto up = [&heli](const SystemConsumer::Supply& supply) {
            return systemCircuit(heli, supply.circuit) >= supply.threshold;
        };
        const bool supplied = consumer.needsAll
            ? std::all_of(consumer.circuits.begin(), consumer.circuits.end(), up)
            : std::any_of(consumer.circuits.begin(), consumer.circuits.end(), up);
        varSet(heli, consumer.varName, supplied);
    }
}

}
