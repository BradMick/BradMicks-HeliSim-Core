/* ----------------------------------------------------------------------------
Function: engineUpdate

Description:
    Monitors and controls engine states, and runs each engine's frame.

    With systems the cockpit's switches say what each engine does. Without
    them the sim's own engine-on is the signal: the aircraft wakes, each
    engine starts at IDLE and goes to FLY once its Ng has held at idle. On at
    the aircraft's first frame, it was placed running, and starts running
    (engineSeedRunning).

    With systems the sim's engine follows the procedure: engineOnWrite switches
    it, and the main rotor's hitpoint is held at 0.9 while nothing turns, so the
    player cannot spin the rotor up with the throttle (Damage.shiftLocked).
    Running on when someone gets out is the Arma entry's.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/damage/damage.h"

#include <algorithm>

#include "functions/core/core.hpp"
#include "functions/engine/engine.hpp"
#include "functions/systems/systems.hpp"

namespace bmkhs {

void engineUpdate(Heli& heli) {
    Systems& systems = heli.systems;
    const std::size_t numEngines = heli.engines.size();

    //Starts run off bleed air, whatever is supplying it.
    const bool pneuAvail = systems.pneuAvail;

    //The engines as the frame found them. Everything down to the engines' own frame is decided on these.
    std::vector<EngState> engState(numEngines);
    std::vector<EngPowerLeverState> engPwrLvrState(numEngines);
    for (std::size_t e = 0; e < numEngines; ++e) {
        engState[e]       = heli.engineRuntime[e].engState;
        engPwrLvrState[e] = heli.engineRuntime[e].engPowerLeverState;
    }

    //The aircraft's first frame. An engine already on was placed running - a mission's flying start,
    //a sim's hot start - and starts running, not from rest.
    bool placedRunning = false;
    if (heli.engFirstFrame) {
        heli.engFirstFrame = false;
        placedRunning      = heli.sim.isEngineOn;
    }

    //engineOn - the sim's own engine, only where it is not that already
    const auto engineOn = [&heli](bool on) {
        if (heli.sim.isEngineOn != on) heli.engineOnWrite = on;
        heli.sim.isEngineOn = on;
    };
    const auto unlockRotor = [&heli] {
        if (!heli.damage.shiftLocked) return;
        heli.damage.shiftLocked = false;
        //The damage it had, back on it
        damageSet(heli, "mainRotor", heli.damage.rtrLockDmg);
    };
    const auto lever = [&heli](std::size_t e, int position) { controlSet(heli, "eng" + std::to_string(e + 1) + "PwrLvr", position); };

    if (heli.useSystems) {
        if (placedRunning) {
            engineSeedRunning(heli);
            //Read again: everything below decides on them, and they were cold
            for (std::size_t e = 0; e < numEngines; ++e) {
                engState[e]       = heli.engineRuntime[e].engState;
                engPwrLvrState[e] = heli.engineRuntime[e].engPowerLeverState;
            }
        }
        const bool allOff   = std::all_of(engState.begin(), engState.end(), [](EngState state) { return state == EngState::off; });
        const double rtrRpm = heli.state.rtrRpm;
        //The cockpit switches are LEVELS the engine reads, not commands pushed at it. A
        //start switch held at Start (+1) begins the sequence; ignition override (-1) aborts
        //it. The power lever's own value is what the throttle follows.
        const bool brakeOn = varNumber(heli, "bmkhs_rotorBrakeVal") > 0;
        for (std::size_t e = 0; e < numEngines; ++e) {
            EngineRuntime& runtime = heli.engineRuntime[e];
            const EngState st = engState[e];
            const double sw   = varNumber(heli, engineControl(e, "StartSwVal"));
            const double lvr  = varNumber(heli, engineControl(e, "PwrLvrVal"));

            if (sw > 0 && st == EngState::off && !runtime.engFailed) {
                runtime.engState = EngState::starting;
                //A start begun with the brake set latches its caution off until the brake
                //comes off - a locked-rotor start is deliberate the whole way through.
                if (brakeOn) systems.rtrBrkStartLatch = true;
            }
            if (sw < 0 && st == EngState::starting) runtime.engState = EngState::off;

            const EngPowerLeverState want = (lvr >= 1.0) ? EngPowerLeverState::fly
                                          : (lvr > 0.0)  ? EngPowerLeverState::idle
                                          : EngPowerLeverState::off;
            if (want != engPwrLvrState[e]) {
                runtime.engPowerLeverState = want;
                if (want == EngPowerLeverState::off && st == EngState::on) runtime.engState = EngState::off;
            }
        }

        //A running engine is a bleed air source. The aircraft gates its bleed component on
        //this; whether that matters is the airframe's business, not the engine's.
        systems.engBleedAvail = std::any_of(heli.engineRuntime.begin(), heli.engineRuntime.end(),
            [](const EngineRuntime& runtime) { return runtime.engPowerLeverState == EngPowerLeverState::fly; });

        //With a start procedure, the engine runs when the procedure says so. Holding the rotor off until then is
        //what stops the player spinning it up with the throttle.
        if (allOff && rtrRpm < 0.1) {
            engineOn(false);
            const double rtrDmg = damageGet(heli, "mainRotor");
            if (rtrDmg >= 1.0) {
                //Destroyed: it cannot turn, and stays so until it is repaired
                heli.damage.shiftLocked = false;
            } else {
                //Its own damage is kept while the lock has the hitpoint. Off 0.9 with the lock on, it has been hit or repaired
                const double off = rtrDmg - 0.9;
                if (!heli.damage.shiftLocked || off < -SYS_RTR_LOCK_TOL) {
                    heli.damage.rtrLockDmg = rtrDmg;
                } else if (off > SYS_RTR_LOCK_TOL) {
                    heli.damage.rtrLockDmg = std::min(heli.damage.rtrLockDmg + off, 1.0);
                }
                heli.damage.shiftLocked = heli.damage.rtrLockDmg < 1.0;
                damageSet(heli, "mainRotor", heli.damage.shiftLocked ? 0.9 : 1.0);
            }
        } else {
            engineOn(damageGet(heli, "mainRotor") <= 0.9 && (!allOff || rtrRpm >= 0.5));
            unlockRotor();
        }
    } else {
        //No start procedure to wait for, so the sim's own start is the signal - the aircraft
        //wakes up, and the engine state follows rather than holding it off forever.
        //STARTING, not ON - the engine model spools Ng from there and flips itself to ON
        //at running speed. Setting ON directly skips the spool, which surges the rotor and
        //trips the engine-out warning against an Ng still climbing from zero.
        //Everything wakes together: buses, pressure and the engines. Nothing is simulated
        //without systems, so these are set once here rather than solved.
        const bool awake = heli.sim.isEngineOn;
        if (systems.acBusOn != awake) {
            systems.acBusOn    = awake;
            systems.dcBusOn    = awake;
            systems.battBusOn  = awake;
            systems.priHydPsi  = awake ? 3000.0 : 0.0;
            systems.utilHydPsi = awake ? 3000.0 : 0.0;
        }

        if (awake) {
            if (placedRunning) {
                engineSeedRunning(heli);
            } else {
                for (std::size_t e = 0; e < numEngines; ++e) {
                    EngineRuntime& runtime = heli.engineRuntime[e];
                    if (engState[e] == EngState::off && !runtime.engFailed) {
                        runtime.engState           = EngState::starting;
                        runtime.engPowerLeverState = EngPowerLeverState::idle;
                        //Through the control so the lever animates over its normal travel
                        lever(e, 1);
                    }
                }

                //Started at IDLE; to FLY once Ng has held at idle.
                const double missionTime = coreMission().missionTime;
                for (std::size_t e = 0; e < numEngines; ++e) {
                    EngineRuntime& runtime = heli.engineRuntime[e];
                    if (engState[e] == EngState::on && engPwrLvrState[e] == EngPowerLeverState::idle) {
                        double since = runtime.engIdleSince;
                        if (runtime.engPctNg < (GT_IDLE_STABLE_FRAC * heli.engines[e].idleNg)) {
                            since = -1;
                        } else {
                            if (since < 0) since = missionTime;
                            if (missionTime >= since + GT_IDLE_TO_FLY_SEC) {
                                runtime.engPowerLeverState = EngPowerLeverState::fly;
                                lever(e, 2);
                                since = -1;
                            }
                        }
                        runtime.engIdleSince = since;
                    }
                }
            }
        } else {
            //Engine off - the levers to OFF too, or the engine model keeps making power from them
            for (std::size_t e = 0; e < numEngines; ++e) {
                EngineRuntime& runtime = heli.engineRuntime[e];
                if (engState[e] != EngState::off) runtime.engState = EngState::off;
                if (engPwrLvrState[e] != EngPowerLeverState::off) {
                    runtime.engPowerLeverState = EngPowerLeverState::off;
                    lever(e, 0);
                }
            }
        }
        unlockRotor();
    }

    if (!pneuAvail) {
        for (std::size_t e = 0; e < numEngines; ++e) {
            if (engState[e] == EngState::starting) heli.engineRuntime[e].engState = EngState::off;
        }
    }

    engineFuelAvail(heli, heli.state.deltaTime);

    //Config names the assembly, so a new engine type is a folder and a config string.
    for (std::size_t e = 0; e < numEngines; ++e) {
        const Engine& engine = heli.engines[e];
        if (configSameName(engine.engineType, "turboShaftEngine")) turboShaftEngine(heli, static_cast<int>(e), engine);
    }

    engineDamage(heli, heli.state.deltaTime);

    for (EngineRuntime& runtime : heli.engineRuntime) {
        if (runtime.engFailed || runtime.engineOverspeed || !runtime.engFuelAvail) runtime.engState = EngState::off;
    }

    //Oil pressure low - running or failed, the lever out of OFF, below the minimum. Latched until a repair.
    for (std::size_t e = 0; e < numEngines; ++e) {
        const Engine& engine   = heli.engines[e];
        EngineRuntime& runtime = heli.engineRuntime[e];
        const bool isLow = (runtime.engState == EngState::on || runtime.engFailed)
            && runtime.engPowerLeverState != EngPowerLeverState::off
            && !engine.oilPsiLimits.empty() && runtime.engOilPsi < engine.oilPsiLimits[0];
        if (isLow) runtime.engOilPsiLow = true;
    }
}

}
