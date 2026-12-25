/* ----------------------------------------------------------------------------
Function: systemConverter

Description:
    Runs one converter - a rectifier, an inverter, a gearbox. It takes from one
    circuit and feeds others, and creates nothing: without its input it has
    nothing to pass on.

Parameters:
    heli  - The helicopter [Heli]
    index - Which, in sysConverters [Number]

Returns:
    Its output or a circuit it feeds moved [Boolean]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/damage/damage.h"

#include <cmath>

#include "functions/systems/systems.hpp"

namespace bmkhs {

bool systemConverter(Heli& heli, int index) {
    SystemComponent& comp = heli.systems.sysConverters[index];

    const bool damaged = damageGet(heli, comp.damageRole, comp.index) > SYS_COMP_DMG_THRESH;
    const bool gateOn  = utilGateOpen(heli, comp.gates);
    const double in    = systemCircuit(heli, comp.input);

    //A nominal converts to a level; without one it scales its input, as a gearbox does.
    double out = 0.0;
    if (!damaged && gateOn && in > comp.minInput) out = (comp.nominal > 0.0) ? comp.nominal : in * comp.ratio;
    if (comp.increment > 0.0) out = std::round(out / comp.increment) * comp.increment;

    bool moved = out != varNumber(heli, comp.varName);
    varSet(heli, comp.varName, out);
    if (!comp.stateVar.empty()) varSet(heli, comp.stateVar, out >= comp.stateAbove);

    for (const SystemOutput& output : comp.outputs) {
        if (output.circuit.empty()) continue;
        if (!output.disengageOn.empty() && systemCircuit(heli, output.disengageOn) >= output.disengageAt) continue;

        const double value = (out <= 0.0) ? 0.0 : (output.nominal > 0.0) ? output.nominal : out * output.ratio;
        if (systemCircuitFeed(heli, output.circuit, comp.varName, value)) moved = true;
    }

    return moved;
}

}
