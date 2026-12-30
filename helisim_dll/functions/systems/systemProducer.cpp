/* ----------------------------------------------------------------------------
Function: systemProducer

Description:
    Runs one producer - a pump, a generator, the APU. It feeds its circuits
    while undamaged, gated on and driven fast enough, scaled by the level it
    draws from, ramping toward its target.

Parameters:
    heli      - The helicopter [Heli]
    index     - Which, in sysProducers [Number]
    deltaTime - Frame time, s [Number]

Returns:
    Its output or a circuit it feeds moved, or it is still ramping [Boolean]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/damage/damage.h"

#include <algorithm>
#include <cmath>

#include "functions/systems/systems.hpp"

namespace bmkhs {

bool systemProducer(Heli& heli, int index, double deltaTime) {
    SystemComponent& comp = heli.systems.sysProducers[index];

    const bool damaged = damageGet(heli, comp.damageRole, comp.index) > SYS_COMP_DMG_THRESH;
    //Every gate has to hold; none is always armed. One gated off is not failed - it contributes nothing.
    const bool gateOn = utilGateOpen(heli, comp.gates);
    //Its own threshold: an autorotating rotor drives hydraulics at 0.45 but not generators at 0.85.
    const bool driven = comp.drivenBy.empty() || systemCircuit(heli, comp.drivenBy) > comp.minDrive;

    //Scales rather than gates, so a leak shows as falling pressure; zero below the level where it loses prime.
    const double supply = comp.requiresVar.empty() ? 1.0
        : mathLinearInterp(InterpPair{{{comp.requiresAbove, 0.0}, {1.0, 1.0}}}, varNumber(heli, comp.requiresVar, 1.0))[1];

    //No nominal carries whatever drives it, as a shaft does.
    const double full    = (comp.nominal > 0.0) ? comp.nominal : systemCircuit(heli, comp.drivenBy);
    const double target  = ((!damaged && gateOn && driven) ? full : 0.0) * supply;
    const double current = varNumber(heli, comp.varName);

    //Nothing left to move means no pressure at once.
    const double rate = (supply <= 0.0) ? 0.0 : comp.rampRate;
    double out        = target;
    if (rate > 0.0) {
        const double step = rate * deltaTime;
        out = (current < target) ? std::min(current + step, target) : std::max(current - step, target);
    }
    //Gauges read in steps, not single units.
    if (comp.increment > 0.0) out = std::round(out / comp.increment) * comp.increment;

    comp.awake = out != target;
    bool moved = out != current;
    varSet(heli, comp.varName, out);

    //Whether it is running is a property of the component, not of a circuit
    if (!comp.stateVar.empty()) varSet(heli, comp.stateVar, out >= comp.stateAbove);

    for (const SystemOutput& output : comp.outputs) {
        if (output.circuit.empty()) continue;
        //A clutch drops this output out - an APU leaves the accessory section to the rotor, its bleed air carrying on.
        if (!output.disengageOn.empty() && systemCircuit(heli, output.disengageOn) >= output.disengageAt) continue;

        const double value = (out <= 0.0) ? 0.0 : (output.nominal > 0.0) ? output.nominal : out * output.ratio;
        if (systemCircuitFeed(heli, output.circuit, comp.varName, value)) moved = true;
    }

    return moved || comp.awake;
}

}
