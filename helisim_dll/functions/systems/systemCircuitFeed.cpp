/* ----------------------------------------------------------------------------
Function: systemCircuitFeed

Description:
    Records what one component puts onto one circuit, and works the circuit out
    again from every feeder: the highest wins. Each feeder's share is kept, so
    a component that does not run still counts.

Parameters:
    heli     - The helicopter [Heli]
    circuit  - The circuit fed [String]
    source   - What feeds it, its varName [String]
    value    - What it gives [Number]
    producer - A producer or converter; false, a store [Boolean]

Returns:
    The circuit's value changed [Boolean]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>

namespace bmkhs {

bool systemCircuitFeed(Heli& heli, const std::string& circuit, const std::string& source, double value, bool producer) {
    if (circuit.empty()) return false;
    Systems& systems = heli.systems;

    auto& node      = systems.sysFeeds[circuit];
    const auto feed = node.find(source);
    if (feed != node.end() && feed->second.value == value) return false;
    node[source] = {value, producer};

    double total    = 0.0;
    double fromProd = 0.0;
    for (const auto& [name, share] : node) {
        total = std::max(total, share.value);
        if (share.producer) fromProd = std::max(fromProd, share.value);
    }

    double& carried  = systems.sysCircuits[circuit];
    const double was = carried;
    carried = total;
    systems.sysProducerFeed[circuit] = fromProd;

    return total != was;
}

}
