/* ----------------------------------------------------------------------------
Function: engineGovernor

Description:
    The ECU and the fuel control. At FLY it trims the orifice below the lever's
    to hold Np, anticipating the collective.

Parameters:
    heli      - The helicopter [Heli]
    index     - Which engine [Number]
    engine    - That engine's config [Engine]
    ng        - Spool speed at the top of the frame [Number]
    nc        - That speed corrected to the inlet's temperature [Number]
    np        - Np at the top of the frame, normalised [Number]
    tgt       - TGT at the top of the frame, deg C [Number]
    lever     - Power lever position, OFF / IDLE / FLY [EngPowerLeverState]
    fat       - Free air temperature, deg C [Number]
    deltaTime - Frame time [Number]

Returns:
    Commanded fuel normalised, this engine's share of rotor demand in Nm, and
    the orifice as the governor has set it [Governor]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/util/util.h"

#include <algorithm>
#include <cmath>

#include "functions/engine/engine.hpp"

namespace bmkhs {

Governor engineGovernor(Heli& heli, int index, const Engine& engine, double ng, double nc, double np, double tgt,
    EngPowerLeverState lever, double fat, double deltaTime) {
    EngineRuntime& runtime = heli.engineRuntime[index];

    const double idleNg = engine.idleNg;

    //Ng's rate of change, filtered - what the Ng limiter anticipates with.
    if (deltaTime > 0) {
        const double raw = (ng - runtime.engNgPrev) / deltaTime;
        runtime.engNgRate += (raw - runtime.engNgRate) * (1.0 - std::exp(-(deltaTime / GT_NG_RATE_TAU)));
    }
    runtime.engNgPrev = ng;
    const double ngRate = runtime.engNgRate;

    //Single engine when one engine's torque is below 51% of another's.
    double tqHigh = 0.0;
    for (const EngineRuntime& other : heli.engineRuntime) tqHigh = std::max(tqHigh, other.engPctTq);
    heli.isSingleEng = std::any_of(heli.engineRuntime.begin(), heli.engineRuntime.end(),
        [tqHigh](const EngineRuntime& other) { return other.engPctTq < (tqHigh * GT_SINGLE_ENG_TQ_RATIO); });

    //Each detent's schedule carries its own torque - idle and fly are loaded points.
    const double fuelIdle = engine.fuelIdle;
    const double fuelFly  = engine.fuelFly;
    const double target   = (lever == EngPowerLeverState::fly)  ? fuelFly
                          : (lever == EngPowerLeverState::idle) ? fuelIdle
                          : 0.0;

    //Idle to fly travels over leverTravelTime; every other move of the lever is instant.
    double fuelSched = runtime.engLeverSched;
    if (lever == EngPowerLeverState::fly && target > fuelSched) {
        fuelSched = std::min(std::max(fuelSched, fuelIdle) + (((fuelFly - fuelIdle) / engine.leverTravelTime) * deltaTime), target);
    } else {
        fuelSched = target;
    }
    runtime.engLeverSched = fuelSched;

    //Lose the ECU and nothing is metering fuel - the engine surges to maximum. Not a shutdown.
    const bool govPowered = utilGateOpen(heli, engine.governorGates);

    //The torque motor trims the orifice below the lever's to hold Np; it never opens it past.
    Pid& pid       = runtime.pid_engine;
    double npRef   = runtime.engNpRef;
    double orifice = fuelSched;
    if (lever == EngPowerLeverState::fly && govPowered) {
        //Taking over, the governor starts from the fuel already flowing and from Np where it is.
        if (npRef < 0.0) {
            pid.integral  = fuelSched / pid.ki;
            pid.prevError = 0.0;
            npRef = np;
        }
        //The Np it holds follows the lever, reaching trim as the lever reaches fly.
        const double npTarget = npRef + ((1.0 - npRef) * mathLinearInterp(InterpPair{{{fuelIdle, 0.0}, {fuelFly, 1.0}}}, fuelSched)[1]);

        //Collective anticipation - from the collective the rotor gets, the pilot's and the holds'
        const double coll     = std::min(std::max(heli.input.collectiveOutput + heli.fmc.fmcAltHoldCollOut, 0.0), 1.0);
        const double integral = pid.integral;
        double govFuel        = pidRun(pid, deltaTime, npTarget, np) + (coll * engine.ffwdGain);

        //TGT and Ng limiters - the fuel allowed rides above demand and is pulled down by whichever
        //is over its limit. Never below the idle floor.
        const double tgtLim  = heli.isSingleEng ? engine.maxTgtSe : engine.maxTgt;
        const double ngLim   = std::min(engine.ngLimitMax, engine.ngLimitBase + (engine.ngLimitSlope * fat));
        const double ngAhead = ng + (ngRate * GT_NG_LEAD);
        const double err     = std::min((tgtLim - tgt) / GT_TGT_LIMIT_BAND, (ngLim - ngAhead) / GT_NG_LIMIT_BAND);
        double lim           = runtime.engLimFuel + (GT_LIMIT_GAIN * err * deltaTime);
        lim = std::min(lim, std::min(fuelSched, std::max(govFuel, 0.0)) * GT_LIMIT_TRACK);
        lim = std::min(std::max(lim, fuelIdle), fuelFly);
        runtime.engLimFuel = lim;
        const double allowed = std::min(fuelSched, lim);

        //Minimum flow - the governor never pulls Ng below idle. Rises as Ng falls under it, as the limiters do.
        double minFuel = runtime.engMinFuel + (GT_LIMIT_GAIN * ((idleNg - ng) / GT_NG_LIMIT_BAND) * deltaTime);
        minFuel = std::min(std::max(minFuel, 0.0), fuelIdle);
        runtime.engMinFuel = minFuel;
        if (govFuel < minFuel) {
            pid.integral = integral;
            govFuel = minFuel;
        }

        //While the lever or a limiter is what limits fuel, the integral does not wind up.
        if (govFuel > allowed) {
            pid.integral = integral;
        } else if (runtime.engClutch) {
            //Load sharing: an engine below the average of those matched with it trims up. One above is
            //never trimmed down - it gives up load through its own Np governing as the other takes it.
            double shareTotal = 0.0;
            int shareCount    = 0;
            for (std::size_t i = 0; i < heli.engines.size(); ++i) {
                const EngineRuntime& other = heli.engineRuntime[i];
                if (other.engPowerLeverState == EngPowerLeverState::fly && other.engClutch) {
                    shareTotal += other.engOutputTq / heli.engines[i].refTq;
                    ++shareCount;
                }
            }
            if (shareCount > 1) {
                const double mismatch = std::max((shareTotal / shareCount) - (runtime.engOutputTq / engine.refTq), 0.0);
                const double clamp    = pid.ki_clamp;
                pid.integral = std::min(std::max(pid.integral + (engine.loadShareGain * mismatch * deltaTime / pid.ki), -clamp), clamp);
            }
        }
        orifice = std::min(allowed, std::max(govFuel, 0.0));
    } else {
        pidReset(pid);
        npRef = -1.0;
        runtime.engLimFuel = fuelFly;
        runtime.engMinFuel = 0.0;
    }
    runtime.engNpRef = npRef;

    //Below idle Ng fuel is metered, which is what makes TGT peak above idle during a start and
    //fall back as the compressor catches up. Above it this is a no-op. On corrected Ng, as the
    //fuel control schedules it, so the start runs the same on any day.
    double fuelCmd = orifice;
    if (nc < idleNg) {
        const double base = engine.startFuelBase;
        fuelCmd = fuelCmd * std::min(base + ((1.0 - base) * nc / idleNg), 1.0);
    }

    //reqEngTorque is indexed by ROTOR, so it is summed. Shared by capacity, and only among
    //engines at FLY - one at idle drives nothing and takes no share of the load.
    double rotorTq = 0.0;
    for (const SimpleRotorRuntime& rotor : heli.simpleRotorRuntime) rotorTq += rotor.reqEngTorque;

    double totalEngineTq = 0.0;
    for (std::size_t i = 0; i < heli.engines.size(); ++i) {
        if (heli.engineRuntime[i].engPowerLeverState == EngPowerLeverState::fly) totalEngineTq += heli.engines[i].refTq;
    }

    const double engineLoadShareTq = (lever == EngPowerLeverState::fly && totalEngineTq > 0.0)
        ? rotorTq * (engine.refTq / totalEngineTq)
        : 0.0;

    return Governor{fuelCmd, engineLoadShareTq, orifice};
}

}
