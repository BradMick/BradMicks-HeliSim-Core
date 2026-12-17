/* ----------------------------------------------------------------------------
Function: engineSeedLoad

Description:
    Settles the engines of an aircraft placed running at the torque its trim
    takes, so none has to catch up with the rotor. Each engine's gas generator,
    TGT and torque are the engine model's own for that torque
    (turboShaftEngineSteadyState), and its governor is already asking for the
    fuel that holds it: the collective's share, then the integral's up to its
    limit, then Np as far under its reference as the rest takes. The power
    turbines and the drivetrain start at that Np.

Parameters:
    heli    - The helicopter [Heli]
    torque  - The running engines' share of their 100% torque [Number]
    rotorTq - Each rotor's demand at the engine shaft, Nm [Array]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>
#include <limits>

namespace bmkhs {

void engineSeedLoad(Heli& heli, double torque, const std::vector<double>& rotorTq) {
    //The transmission's filtered demand, already settled
    for (std::size_t r = 0; r < rotorTq.size(); ++r) heli.simpleRotorRuntime[r].reqEngTorque = rotorTq[r];

    //The collective as the governor reads it
    const double coll = std::clamp(heli.input.collectiveOutput + heli.fmc.fmcAltHoldCollOut, 0.0, 1.0);

    double np = std::numeric_limits<double>::infinity();
    for (std::size_t e = 0; e < heli.engines.size(); ++e) {
        const Engine& engine   = heli.engines[e];
        EngineRuntime& runtime = heli.engineRuntime[e];
        if (runtime.engFailed || !configSameName(engine.engineType, "turboShaftEngine")) continue;

        const SteadyState steady = turboShaftEngineSteadyState(heli, engine, torque);
        runtime.engPctNg = steady.ng;
        //Ng is steady, so the Ng limiter sees no rate to anticipate
        runtime.engNgPrev   = steady.ng;
        runtime.engNgRate   = 0.0;
        runtime.engTgt      = steady.tgt;
        runtime.engOutputTq = steady.torque * engine.refTq;
        runtime.engPctTq    = steady.torque;

        //The governor worked backwards from its fuel
        Pid& pid = runtime.pid_engine;
        const double left     = steady.fuel - (coll * engine.ffwdGain);
        const double integral = (pid.ki > 0.0) ? std::clamp(left / pid.ki, -pid.ki_clamp, pid.ki_clamp) : 0.0;
        const double error    = (pid.kp > 0.0) ? (left - (pid.ki * integral)) / pid.kp : 0.0;
        pid.integral  = integral;
        pid.prevError = error;
        //It has had control all along, its reference at trim
        runtime.engNpRef = 1.0;
        //One shaft: every engine at the lowest of their speeds, so every freewheel grips
        np = std::min(np, 1.0 - error);
    }
    if (np == std::numeric_limits<double>::infinity()) return;

    for (std::size_t e = 0; e < heli.engines.size(); ++e) {
        EngineRuntime& runtime = heli.engineRuntime[e];
        if (runtime.engFailed) continue;
        runtime.engNp    = np;
        runtime.engPctNp = np * heli.engines[e].npFly;
    }
    heli.xmsnOutputRpm = np * heli.engines[0].npFly * heli.engDesignRpm;
    heli.state.rtrRpm  = heli.xmsnOutputRpm / heli.engDesignRpm;
}

}
