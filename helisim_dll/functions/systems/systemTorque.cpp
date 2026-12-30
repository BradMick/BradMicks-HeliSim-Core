/* ----------------------------------------------------------------------------
Function: systemTorque

Description:
    Damages the drivetrain's parts run past their torque limits, and slips the
    torque of the damaged ones.

    Limits are {torque, seconds, divisor}, low to high: how much a part takes
    and how long before that costs it. A damaged part gets worse on its own
    while it turns. Destroyed, it takes what it names with it.

Parameters:
    heli      - The helicopter [Heli]
    deltaTime - Frame time, s [Number]

Returns:
    Nothing. Publishes each engine's engTqTimer and engClutchSlip
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/damage/damage.h"

#include <algorithm>
#include <array>

#include "functions/systems/systems.hpp"

namespace bmkhs {

namespace {

using Limits = std::vector<std::array<double, 3>>;

//The engine's limits - times the engine count where the part carries them all, except single engine
Limits limitsFrom(const Heli& heli, const SystemTorqued& part, const std::string& key, bool single) {
    const int index      = part.torqueSum ? 0 : std::min(part.index, static_cast<int>(heli.engines.size()) - 1);
    const Engine& engine = heli.engines[index];
    Limits limits;
    if (configSameName(key, "tqLimits")) limits = engine.tqLimits;
    else if (configSameName(key, "tqLimitsSe")) limits = engine.tqLimitsSe;
    if (part.torqueSum && !single) {
        const double count = static_cast<double>(heli.engines.size());
        for (std::array<double, 3>& limit : limits) {
            limit[0] *= count;
            limit[2] *= count;
        }
    }
    return limits;
}

//What the part carries: every engine's torque for one that sums them, else its own engine's
double torqueOn(const Heli& heli, const SystemTorqued& part) {
    if (part.torqueFrom.empty()) return 0.0;
    if (!configSameName(part.torqueFrom, "bmkhs_engPctTq")) return varNumber(heli, part.torqueFrom);
    double torque = 0.0;
    for (std::size_t e = 0; e < heli.engineRuntime.size(); ++e) {
        if (part.torqueSum || static_cast<int>(e) == part.index) torque += heli.engineRuntime[e].engPctTq;
    }
    return torque;
}

//Its role's hitpoint, the worst of those it names, or where Core keeps it
double damageOf(const Heli& heli, const SystemTorqued& part) {
    if (!part.damageVar.empty()) return varNumber(heli, part.damageVar);
    if (part.damages.empty()) return damageGet(heli, part.damageRole, part.index);
    double worst = 0.0;
    for (const std::string& hitPoint : part.damages) {
        const auto hit = heli.sim.hitPointDamage.find(hitPoint);
        if (hit != heli.sim.hitPointDamage.end()) worst = std::max(worst, hit->second);
    }
    return worst;
}

void setDamage(Heli& heli, const SystemTorqued& part, double damage) {
    if (!part.damageVar.empty()) {
        varSet(heli, part.damageVar, damage);
    } else if (part.damages.empty()) {
        damageSet(heli, part.damageRole, damage, part.index);
    } else {
        for (const std::string& hitPoint : part.damages) {
            heli.sim.hitPointDamage[hitPoint] = damage;
            heli.damageWrites.push_back({hitPoint, damage});
        }
    }
}

//What a destroyed part takes with it: a damage role outright, or a latch of the engines it carries
void breakWith(Heli& heli, const SystemTorqued& part) {
    for (const std::string& name : part.breaks) {
        if (name.starts_with("bmkhs_")) {
            for (std::size_t e = 0; e < heli.engineRuntime.size(); ++e) {
                if (!part.torqueSum && static_cast<int>(e) != part.index) continue;
                if (configSameName(name, "bmkhs_engineOverspeed")) heli.engineRuntime[e].engineOverspeed = true;
                else if (configSameName(name, "bmkhs_engFailed")) heli.engineRuntime[e].engFailed = true;
            }
        } else {
            const int members = std::max(damageCount(heli, name), 1);
            for (int m = 0; m < members; ++m) {
                if (damageGet(heli, name, m) < 1.0) damageSet(heli, name, 1.0, m);
            }
        }
    }
}

}

void systemTorque(Heli& heli, double deltaTime) {
    if (heli.systems.sysTorqued.empty() || heli.engines.empty()) return;

    const std::size_t numEngines = heli.engineRuntime.size();
    std::vector<double> tqTimers(numEngines, -1.0);
    std::vector<double> driveDmg(numEngines, 0.0);
    //Nothing accrues with the engines off - an unpowered drivetrain is not overtorqued.
    const bool running = heli.sim.isEngineOn;

    for (SystemTorqued& part : heli.systems.sysTorqued) {
        Limits limits         = limitsFrom(heli, part, part.tqLimitsFrom, false);
        const Limits seLimits = limitsFrom(heli, part, part.tqLimitsSeFrom, true);
        if (!seLimits.empty() && heli.isSingleEng) limits = seLimits;

        const double torque = torqueOn(heli, part);
        double damage       = damageOf(heli, part);
        double accrue       = 0.0;

        //One clock to a tier, running only while the torque is in it. Any that runs out arms the damage.
        if (part.tqTimers.size() < limits.size()) part.tqTimers.resize(limits.size(), 0.0);
        bool armed  = false;
        double band = -1.0;
        for (std::size_t t = 0; t < limits.size(); ++t) {
            const double seconds = limits[t][1];
            const double ceiling = (t + 1 == limits.size()) ? 1e10 : limits[t + 1][0];
            if (running && torque > limits[t][0] && torque <= ceiling) {
                if (seconds <= 0.0) {
                    armed = true;
                    band  = 0.0;
                } else {
                    double held = part.tqTimers[t] + deltaTime;
                    if (held >= seconds) {
                        held  = seconds;
                        armed = true;
                    }
                    part.tqTimers[t] = held;
                    band = seconds - held;
                }
            } else {
                part.tqTimers[t] = 0.0;
            }
        }

        const auto carries = [&part](std::size_t e) { return part.torqueSum || static_cast<int>(e) == part.index; };

        //The countdown each engine shows - the soonest of the parts its torque loads.
        if (band >= 0.0) {
            for (std::size_t e = 0; e < numEngines; ++e) {
                if (carries(e)) tqTimers[e] = (tqTimers[e] >= 0.0) ? std::min(band, tqTimers[e]) : band;
            }
        }

        //By how far past each limit it is, and the tiers stack.
        if (armed) {
            for (const std::array<double, 3>& limit : limits) {
                if (limit[2] > 0.0 && torque > limit[0]) accrue += (torque - limit[0]) / limit[2];
            }
        }

        //Damage feeds itself while turning - the bands replace each other.
        if (running && damage > 0.25) accrue += damage / ((damage > 0.75) ? 400.0 : (damage > 0.50) ? 500.0 : 600.0);

        if (accrue > 0.0) {
            damage = std::min(damage + (accrue * deltaTime), 1.0);
            setDamage(heli, part, damage);
        }

        //The worst damage among the slipping parts each engine loads.
        if (part.jitters) {
            for (std::size_t e = 0; e < numEngines; ++e) {
                if (carries(e)) driveDmg[e] = std::max(driveDmg[e], damage);
            }
        }

        if (damage >= 1.0) breakWith(heli, part);
    }

    //A damaged drive slips like a failing clutch - each engine on its own, the torque it passes dropping and
    //grabbing again, more often the worse the damage.
    for (std::size_t e = 0; e < numEngines; ++e) {
        EngineRuntime& runtime = heli.engineRuntime[e];
        runtime.engTqTimer     = tqTimers[e];

        double slip = 1.0;
        double t    = runtime.engSlipT;
        if (running && driveDmg[e] > 0.25) {
            if (t < 0.0) {
                double wait = runtime.engSlipWait - deltaTime;
                if (wait <= 0.0) {
                    t = 0.0;
                    runtime.engSlipDepth = driveDmg[e] * SYS_SLIP_DEPTH * (0.5 + utilRandom(0.5));
                    wait = mathLinearInterp(InterpPair{{{0.25, SYS_SLIP_WAIT_LOW_DMG}, {1.0, SYS_SLIP_WAIT_HIGH_DMG}}}, driveDmg[e])[1]
                         * (0.8 + utilRandom(0.4));
                }
                runtime.engSlipWait = wait;
            } else {
                t += deltaTime;
            }
            if (t >= 0.0) {
                const double depth = runtime.engSlipDepth;
                const double over  = depth * SYS_SLIP_OVERSHOOT;
                if (t < SYS_SLIP_DROP_SEC) {
                    slip = 1.0 - (depth * (t / SYS_SLIP_DROP_SEC));
                } else if (t < SYS_SLIP_GRAB_SEC) {
                    slip = 1.0 + mathLinearInterp(InterpPair{{{SYS_SLIP_DROP_SEC, -depth}, {SYS_SLIP_GRAB_SEC, over}}}, t)[1];
                } else if (t < SYS_SLIP_END_SEC) {
                    slip = 1.0 + mathLinearInterp(InterpPair{{{SYS_SLIP_GRAB_SEC, over}, {SYS_SLIP_END_SEC, 0.0}}}, t)[1];
                } else {
                    t = -1.0;
                }
            }
        } else {
            t = -1.0;
        }
        runtime.engSlipT      = t;
        runtime.engClutchSlip = slip;
    }
}

}
