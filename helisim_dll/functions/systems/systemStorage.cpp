/* ----------------------------------------------------------------------------
Function: systemStorage

Description:
    Runs one store - an accumulator, a battery, a reservoir. It runs twice a
    solve: first it puts its charge onto its circuits, before anything upstream
    is solved, then, on the settle pass, the charge moves off the result.

Parameters:
    heli      - The helicopter [Heli]
    index     - Which, in sysStorage [Number]
    deltaTime - Frame time, s [Number]
    settle    - The charge moves; false, it only supplies [Boolean]

Returns:
    A circuit it feeds moved [Boolean]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/damage/damage.h"

#include <algorithm>

#include "functions/systems/systems.hpp"

namespace bmkhs {

bool systemStorage(Heli& heli, int index, double deltaTime, bool settle) {
    SystemStorage& comp  = heli.systems.sysStorage[index];
    const double nominal = comp.nominal;
    double charge        = varNumber(heli, comp.chargeVar, 1.0);

    double damage = damageGet(heli, comp.damageRole, comp.index);
    for (const std::string& role : comp.drainedBy) damage += damageGet(heli, role);
    const bool damaged = damage > SYS_COMP_DMG_THRESH;
    const bool gateOn  = utilGateOpen(heli, comp.gates);

    //A holed store empties with nothing drawing from it, from the threshold to full damage. Destroyed holds nothing.
    if (settle && comp.leakStartDmg > 0.0 && damage > comp.leakStartDmg) {
        if (damage >= 1.0) {
            charge = 0.0;
        } else {
            const double frac = std::min((damage - comp.leakStartDmg) / (1.0 - comp.leakStartDmg), 1.0);
            charge = std::max(charge - (comp.leakRate * frac * deltaTime), 0.0);
        }
    }

    //Below this it is spent - for a gas-charged store the precharge, which is not usable pressure.
    const double spentFrac = (nominal > 0.0) ? comp.stopBelow / nominal : 0.0;

    //Spent once when the start gate rises: what it cranks only comes up seconds later. startOk holds whether there
    //was enough, since the draw itself drops the store below startAbove.
    if (settle && !comp.startedBy.empty()) {
        if (varTrue(heli, comp.startedBy)) {
            if (!comp.drawn) {
                const bool ok = nominal <= 0.0 || charge * nominal >= comp.startAbove;
                if (ok && nominal > 0.0) charge = spentFrac;
                varSeed(heli, comp.startOkVar, ok, true);
                comp.drawn = true;
            }
        } else if (comp.drawn || !varTrue(heli, comp.startOkVar, true)) {
            comp.drawn = false;
            varSeed(heli, comp.startOkVar, true, true);
        }
    }

    //Anything else holding its circuits up makes the store a reserve. The producers' share alone, or it would read
    //its own supply back as somebody else's.
    double elseFeed = 0.0;
    for (const std::string& circuit : comp.feeds) {
        const auto fed = heli.systems.sysProducerFeed.find(circuit);
        if (fed != heli.systems.sysProducerFeed.end()) elseFeed = std::max(elseFeed, fed->second);
    }

    const bool live = !damaged && gateOn && charge > spentFrac;

    //Drains while nothing covers for it: its charging circuit where it has one, else whatever feeds its output.
    const bool covered = comp.rechargedBy.empty() ? elseFeed > 0.0 : systemCircuit(heli, comp.rechargedBy) > comp.minRecharge;
    if (settle && live && !covered && comp.emerRate > 0.0) charge = std::max(charge - (comp.emerRate * deltaTime), 0.0);

    //Refills over the usable band, so the declared time is what it takes.
    if (settle && covered && !comp.rechargedBy.empty() && charge < 1.0) {
        const double rate = comp.rechargeRate * (1.0 - spentFrac);
        if (rate > 0.0) charge = std::min(charge + (rate * deltaTime), 1.0);
    }

    if (!comp.stateVar.empty()) varSet(heli, comp.stateVar, charge * nominal >= comp.stateAbove);
    varSet(heli, comp.chargeVar, charge);
    varSet(heli, comp.varName, charge * nominal);

    //Only feeds while it is the one supplying. When it stops, its share is cleared.
    const bool supplying = live && elseFeed <= 0.0;
    bool moved = false;
    for (const SystemOutput& output : comp.outputs) {
        if (output.circuit.empty()) continue;
        const double value = !supplying ? 0.0 : (output.nominal > 0.0) ? output.nominal : charge * nominal * output.ratio;
        if (systemCircuitFeed(heli, output.circuit, comp.varName, value, false)) moved = true;
    }

    //Draining or refilling, it has more to do next frame.
    comp.awake = settle && live && ((!covered && comp.emerRate > 0.0) || (covered && !comp.rechargedBy.empty() && charge < 1.0));

    return moved;
}

}
