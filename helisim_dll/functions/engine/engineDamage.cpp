/* ----------------------------------------------------------------------------
Function: engineDamage

Description:
    Engine damage from the Np, Ng and TGT book limits, and the damage ladder.

Parameters:
    heli      - The helicopter [Heli]
    deltaTime - Frame time [Number]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/damage/damage.h"

#include <algorithm>
#include <limits>

#include "functions/systems/systems.hpp"

namespace bmkhs {

namespace {

//Self-worsening, as systemTorque
double worsen(double damage) {
    if (damage > 0.75) return damage / 400.0;
    if (damage > 0.50) return damage / 500.0;
    return damage / 600.0;
}

//One set of book limits: its tier clocks, the countdown left and the damage it does. Tier clocks as systemTorque.
double limitDamage(const std::vector<std::array<double, 3>>& limits, double value, bool running, double deltaTime,
    std::vector<double>& held, double& left) {
    held.resize(limits.size(), 0.0);
    left       = -1.0;
    bool armed = false;
    for (std::size_t t = 0; t < limits.size(); ++t) {
        const double limit   = limits[t][0];
        const double seconds = limits[t][1];
        const double ceiling = (t + 1 < limits.size()) ? limits[t + 1][0] : std::numeric_limits<double>::infinity();
        if (!running || value <= limit || value > ceiling) {
            held[t] = 0.0;
        } else if (seconds <= 0.0) {
            armed = true;
            left  = 0.0;
        } else {
            held[t] += deltaTime;
            if (held[t] >= seconds) {
                held[t] = seconds;
                armed   = true;
            }
            left = seconds - held[t];
        }
    }

    double accrue = 0.0;
    if (armed) for (const std::array<double, 3>& tier : limits) if (tier[2] > 0.0 && value > tier[0]) accrue += (value - tier[0]) / tier[2];
    return accrue;
}

}

void engineDamage(Heli& heli, double deltaTime) {
    const std::size_t numEngines = heli.engines.size();
    if (numEngines == 0) return;

    //Book limits
    std::vector<bool> running(numEngines);
    std::vector<double> accrues(numEngines);
    for (std::size_t e = 0; e < numEngines; ++e) {
        const Engine& engine   = heli.engines[e];
        EngineRuntime& runtime = heli.engineRuntime[e];
        const bool on = runtime.engState != EngState::off;

        double accrue = limitDamage(engine.npLimits, runtime.engPctNp, on, deltaTime, runtime.engLimitHeld[0], runtime.engLimitTimers[0]);
        accrue += limitDamage(engine.ngLimits, runtime.engPctNg, on, deltaTime, runtime.engLimitHeld[1], runtime.engLimitTimers[1]);
        accrue += limitDamage(heli.isSingleEng ? engine.tgtLimitsSe : engine.tgtLimits, runtime.engTgt, on, deltaTime,
            runtime.engLimitHeld[2], runtime.engLimitTimers[2]);

        //Hot start - above startTgt while starting, no allowance.
        if (runtime.engState == EngState::starting && runtime.engTgt > engine.startTgt) {
            accrue += (runtime.engTgt - engine.startTgt) / SYS_ENG_HOTSTART_DIVISOR;
        }
        running[e] = on;
        accrues[e] = accrue;
    }
    const auto starve = [](const EngineRuntime& runtime) { return SYS_ENG_STARVE_RATE * (runtime.engPctNg / SYS_ENG_STARVE_REF_NG); };

    //useSystems = 1: a hitpoint per engine
    if (heli.useSystems) {
        for (std::size_t e = 0; e < numEngines; ++e) {
            const std::string& role = heli.engines[e].damageRole;
            const int index         = static_cast<int>(heli.engines[e].damageRoleIndex);
            EngineRuntime& runtime  = heli.engineRuntime[e];
            double damage = damageGet(heli, role, index);
            double accrue = accrues[e];
            if (running[e] && damage > 0.25) accrue += worsen(damage);

            //Oil runs down from 0.65, faster from 0.75, gone at 0.85.
            if (running[e] && damage > SYS_ENG_OIL_DROP_DMG) {
                double drain = (damage - SYS_ENG_OIL_DROP_DMG) / SYS_ENG_OIL_DIVISOR;
                if (damage > SYS_ENG_OIL_FAST_DMG) drain += (damage - SYS_ENG_OIL_FAST_DMG) / (SYS_ENG_OIL_DIVISOR * 2);
                runtime.engOilHealth = std::max(runtime.engOilHealth - (drain * deltaTime), 0.0);
            }
            if (damage >= SYS_ENG_OIL_ZERO_DMG) runtime.engOilHealth = 0.0;

            //Oil starvation, scaled by Ng.
            if (running[e] && runtime.engOilHealth <= 0.0) {
                accrue += starve(runtime);
                runtime.lowOilPsiFailure = true;
            }

            if (accrue > 0.0) {
                damage = std::min(damage + (accrue * deltaTime), 1.0);
                damageSet(heli, role, damage, index);
            }
            if (damage >= SYS_ENG_CHIPS_DMG) runtime.engChips = true;
            if (damage >= 1.0) runtime.engFailed = true;
        }
        return;
    }

    //useSystems = 0: every engine shares hitengine
    const std::string& role = heli.engines[0].damageRole;
    double damage = damageGet(heli, role, 0);

    //As a single engine - the worse of them, not the sum.
    double accrue = std::max(*std::max_element(accrues.begin(), accrues.end()), 0.0);
    if (damage > 0.25 && std::find(running.begin(), running.end(), true) != running.end()) accrue += worsen(damage);
    //Oil starvation on any engine turning with no oil.
    for (std::size_t e = 0; e < numEngines; ++e) if (running[e] && heli.engineRuntime[e].engOilHealth <= 0.0) accrue += starve(heli.engineRuntime[e]);
    if (accrue > 0.0) {
        damage = std::min(damage + (accrue * deltaTime), 1.0);
        damageSet(heli, role, damage);
    }

    //Chips or oil pressure, a coin toss.
    const auto fault = [](EngineRuntime& runtime) {
        if (utilRandom() < 0.5) {
            runtime.engChips = true;
        } else {
            runtime.engOilHealth     = 0.0;
            runtime.lowOilPsiFailure = true;
        }
    };
    const auto anyEngine = [numEngines] { return static_cast<int>(std::min(static_cast<std::size_t>(utilRandom(static_cast<double>(numEngines))), numEngines - 1)); };
    const auto anyFailed = [&heli] {
        return std::any_of(heli.engineRuntime.begin(), heli.engineRuntime.end(), [](const EngineRuntime& runtime) { return runtime.engFailed; });
    };

    //0.50 before 0.25, so a hit past both fails a random engine without a fault.
    int& picked = heli.damage.engFailureResult;
    if (damage >= SYS_ENG_SHARED_FAIL_DMG && !anyFailed()) heli.engineRuntime[picked < 0 ? anyEngine() : picked].engFailed = true;
    if (damage >= SYS_ENG_SHARED_CHIPS_DMG && picked < 0 && !anyFailed()) {
        picked = anyEngine();
        fault(heli.engineRuntime[picked]);
    }

    //The same on the engine still operating.
    if (damage >= SYS_ENG_SHARED_CHIPS2_DMG) {
        for (EngineRuntime& runtime : heli.engineRuntime) if (!runtime.engFailed && !runtime.engChips && !runtime.lowOilPsiFailure) fault(runtime);
    }
    if (damage >= 1.0) for (EngineRuntime& runtime : heli.engineRuntime) runtime.engFailed = true;
}

}
