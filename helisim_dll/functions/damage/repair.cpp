/* ----------------------------------------------------------------------------
Function: repair

Description:
    Restores the state that goes with a repaired component.

    Runs when a hitpoint has gone down since the last read, about once a second.
    A repaired store comes back full, since charge is a quantity a repair
    replaces; pressure is not restored, because that depends on something
    turning the pumps and the solve will produce it on the next frame.

    Each component is set to EPSILON once handled, so it reads as not exactly
    zero and does not trigger again.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/damage/damage.h"

#include <algorithm>
#include <cstdio>

#include "functions/core/core.hpp"
#include "functions/damage/gStress.hpp"

namespace bmkhs {

void repair(Heli& heli) {
    Damage& damage = heli.damage;
    const auto& now = heli.sim.hitPointDamage;
    const double missionTime = coreMission().missionTime;

    //The main rotor's hitpoint doubles as the rotor lock (engineUpdate), held at 0.9 while shiftLocked. Its
    //drop is a repair only when the lock was not holding it at the last read.
    const auto isRotor = [&heli](const std::string& hitPoint) {
        const auto rotor = heli.damagePoints.find("mainRotor");
        return rotor != heli.damagePoints.end() && std::find(rotor->second.begin(), rotor->second.end(), hitPoint) != rotor->second.end();
    };
    const auto text = [](const char* format, auto... values) {
        char line[160];
        std::snprintf(line, sizeof(line), format, values...);
        return std::string(line);
    };

    //Any hitpoint lower than at the last read is a repair
    if (missionTime >= damage.repairReadT + 1.0) {
        damage.repairReadT = missionTime;
        if (damage.repairLastDmg && damage.repairLastDmg->size() == now.size()) {
            for (const auto& [name, value] : now) {
                const auto last = damage.repairLastDmg->find(name);
                if (last == damage.repairLastDmg->end() || (damage.repairLastLocked && isRotor(name))) continue;
                if (value < last->second - 0.0001) {
                    damage.repairPending = true;
                    diagLog(heli, "[BMKHS] repair seen: " + name + text(" %g -> %g", last->second, value));
                    break;
                }
            }
        }
        damage.repairLastDmg    = now;
        damage.repairLastLocked = damage.shiftLocked;

        //The repair marker - a repair zeroes it, which is the drop above; it goes straight back
        if (damageGet(heli, "tailRotor") == 0.0) damageSet(heli, "tailRotor", GSTRESS_REPAIR_MARK);
    }

    if (!damage.repairPending) return;
    damage.repairPending = false;

    //Stores come back full - fluid and charge are what a repair replaces. A store with no damage role has no
    //hitpoint to read, so it simply refills.
    for (const auto& store : heli.systems.sysStorage) {
        if (!store.damageRole.empty() && damageGet(heli, store.damageRole, store.index) != 0.0) continue;
        varSet(heli, store.varName + "Charge", 1.0);
        if (!store.damageRole.empty()) damageSet(heli, store.damageRole, EPSILON, store.index);
    }

    //Producers and converters hold no state of their own, so they only need the marker.
    const auto mark = [&heli](const auto& components) {
        for (const auto& component : components) {
            if (!component.damageRole.empty() && damageGet(heli, component.damageRole, component.index) == 0.0) {
                damageSet(heli, component.damageRole, EPSILON, component.index);
            }
        }
    };
    mark(heli.systems.sysProducers);
    mark(heli.systems.sysConverters);

    //Drive parts whose damage Core keeps have no hitpoint to repair, so a repair replaces them.
    for (const auto& part : heli.systems.sysTorqued) if (!part.damageVar.empty()) varSet(heli, part.damageVar, 0.0);

    //Engines are not components - a repair clears their latches.
    for (std::size_t e = 0; e < heli.engineRuntime.size(); ++e) {
        const int index = static_cast<int>(e);
        if (damageGet(heli, "engines", index) != 0.0) continue;
        EngineRuntime& runtime     = heli.engineRuntime[e];
        runtime.engineOverspeed    = false;
        runtime.engChips           = false;
        runtime.engFailed          = false;
        runtime.lowOilPsiFailure   = false;
        runtime.engOilPsiLow       = false;
        runtime.engOilHealth       = 1.0;
        if (damage.engFailureResult == index) damage.engFailureResult = -1;
        damageSet(heli, "engines", EPSILON, index);
    }

    //G-stress - only a full repair replaces the structure
    const bool full = std::none_of(now.begin(), now.end(), [&](const auto& hit) {
        //Under the lock the rotor's own damage, unless the repair has reached its hitpoint
        return ((damage.shiftLocked && isRotor(hit.first)) ? std::min(hit.second, damage.rtrLockDmg) : hit.second) > GSTRESS_REPAIR_MARK;
    });
    diagLog(heli, std::string("[BMKHS] repair: full ") + (full ? "true" : "false") + text(", fatigue %g", damage.gFatigue));
    if (!full) return;

    for (const std::string& part : heli.partsLost) utilNotify(heli, "partLost", {part, false});
    for (std::size_t r = 0; r < heli.simpleRotorRuntime.size(); ++r) {
        std::vector<BladeState>& blades = heli.simpleRotorRuntime[r].bladeState;
        for (std::size_t b = 0; b < blades.size(); ++b) {
            if (blades[b].failureMode == BLADE_SEPARATED) {
                utilNotify(heli, "partLost", {"rotor" + std::to_string(r) + "_blade" + std::to_string(b + 1), false});
            }
            blades[b] = BladeState{};
        }
    }
    damage.gFatigue = 0.0;
    heli.partsLost.clear();
}

}
