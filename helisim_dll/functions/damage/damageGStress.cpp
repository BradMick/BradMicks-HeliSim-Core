/* ----------------------------------------------------------------------------
Function: damageGStress

Description:
    Accrues g-stress fatigue and rolls the failures it causes - main rotor blades
    and the tail structure. A part that comes off is told to the entry as
    partLost [part, true], which shows it.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/damage/damage.h"

#include <algorithm>
#include <cmath>
#include <iterator>

#include "functions/damage/gStress.hpp"
#include "functions/rotor/rotor.hpp"

namespace bmkhs {

namespace {

//The blades of a rotor still on it
std::vector<std::size_t> intactBlades(const std::vector<BladeState>& blades) {
    std::vector<std::size_t> intact;
    for (std::size_t b = 0; b < blades.size(); ++b) if (blades[b].failureMode != BLADE_SEPARATED) intact.push_back(b);
    return intact;
}

std::size_t pick(const std::vector<std::size_t>& from) {
    return from[std::min(static_cast<std::size_t>(utilRandom(static_cast<double>(from.size()))), from.size() - 1)];
}

void bladeLost(Heli& heli, std::size_t rotor, std::size_t blade) {
    utilNotify(heli, "partLost", {"rotor" + std::to_string(rotor) + "_blade" + std::to_string(blade + 1), true});
}

}

void damageGStress(Heli& heli) {
    static constexpr double limits[]   = GSTRESS_LIMITS;
    static constexpr double divisors[] = GSTRESS_DIVISORS;
    static constexpr double steps[]    = GSTRESS_PROGRESS_STEPS;
    static constexpr double mults[]    = GSTRESS_PROGRESS_MULT;

    const double deltaTime = heli.state.deltaTime;
    double& fatigue        = heli.damage.gFatigue;
    const double g         = std::min(heli.state.loadFactor.z, GSTRESS_G_CAP);

    //Rotor imbalance tears the transmission off its mounts, and the other blades off the hub
    double imbalance = 0.0;
    for (const SimpleRotorRuntime& rotor : heli.simpleRotorRuntime) imbalance += rotor.rtrImbalance;
    if (imbalance > GSTRESS_MOUNT_RATING) {
        const double rate = ((imbalance - GSTRESS_MOUNT_RATING) / GSTRESS_MOUNT_DIVISOR) * deltaTime;
        for (const auto& part : heli.systems.sysTorqued) {
            if (part.damageRole != "transmission" && part.varName != "bmkhs_transmission") continue;
            if (!part.damageVar.empty()) {
                varSet(heli, part.damageVar, std::min(varNumber(heli, part.damageVar) + rate, 1.0));
            } else {
                damageSet(heli, "transmission", std::min(damageGet(heli, "transmission", part.index) + rate, 1.0), part.index);
            }
            break;
        }
        if (utilRandom() < rate * GSTRESS_SHED_SCALE) {
            for (std::size_t r = 0; r < heli.simpleRotorRuntime.size(); ++r) {
                std::vector<BladeState>& blades       = heli.simpleRotorRuntime[r].bladeState;
                const std::vector<std::size_t> intact = intactBlades(blades);
                if (intact.size() == blades.size() || intact.empty()) continue;
                const std::size_t blade = pick(intact);
                blades[blade]           = BladeState{BLADE_SEPARATED, 0.0};
                bladeLost(heli, r, blade);
            }
        }
    }

    if (fatigue >= 1.0 || g <= limits[0] || stateOnGround(heli)) return;

    double accrue = 0.0;
    for (std::size_t i = 0; i < std::size(limits); ++i) if (g > limits[i]) accrue += (g - limits[i]) / divisors[i];
    double mult = 1.0;
    for (std::size_t i = 0; i < std::size(steps); ++i) if (fatigue > steps[i]) mult = mults[i];
    const double gained = std::min(accrue * mult * deltaTime, 1.0 - fatigue);
    fatigue += gained;

    //Tail structure - the boom takes the fin and stabilator
    const auto lose = [&heli](const char* part) {
        if (std::find(heli.partsLost.begin(), heli.partsLost.end(), part) != heli.partsLost.end()) return;
        heli.partsLost.push_back(part);
        utilNotify(heli, "partLost", {std::string(part), true});
    };
    if (fatigue >= GSTRESS_STAB_FAIL) lose("stabilator");
    if (fatigue >= GSTRESS_FIN_FAIL)  lose("verticalFin");
    if (fatigue >= GSTRESS_BOOM_FAIL) lose("tailboom");

    //Main rotor
    if (utilRandom() >= gained * GSTRESS_EVENT_SCALE) return;
    std::vector<std::size_t> mains;
    for (std::size_t r = 0; r < heli.simpleRotors.size(); ++r) if (heli.simpleRotors[r].type == MAIN) mains.push_back(r);
    if (mains.empty()) return;

    const std::size_t rotor               = pick(mains);
    std::vector<BladeState>& blades       = heli.simpleRotorRuntime[rotor].bladeState;
    const std::vector<std::size_t> intact = intactBlades(blades);
    if (intact.empty()) return;
    const std::size_t blade = pick(intact);
    BladeState& state       = blades[blade];

    //The worse the fatigue, the worse the event
    const double weights[] = {std::pow(1.0 - fatigue, 2.0), fatigue * (1.0 - fatigue), fatigue * (1.0 - fatigue), std::pow(fatigue, 2.0)};
    static constexpr int events[] = {BLADE_OUT_OF_TRACK, BLADE_TIP_CAP, BLADE_PC_LINK, BLADE_SEPARATED};
    double roll = utilRandom(weights[0] + weights[1] + weights[2] + weights[3]);
    std::size_t e = 0;
    while (e + 1 < std::size(events) && roll >= weights[e]) roll -= weights[e++];
    const int event = events[e];

    const double sign = (state.trackError == 0.0) ? (utilRandom() < 0.5 ? 1.0 : -1.0) : (state.trackError > 0.0 ? 1.0 : -1.0);
    if (event == BLADE_OUT_OF_TRACK) state.trackError += sign * BLADE_TRACK_STEP;
    if (event == BLADE_TIP_CAP)      state.trackError += sign * BLADE_TIP_CAP_TRACK;
    state.failureMode = std::max(state.failureMode, event);
    if (state.failureMode == BLADE_SEPARATED) bladeLost(heli, rotor, blade);
}

}
