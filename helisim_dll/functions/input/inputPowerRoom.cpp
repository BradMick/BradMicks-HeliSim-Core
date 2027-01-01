/* ----------------------------------------------------------------------------
Function: inputPowerRoom

Description:
    How near the engines driving the rotor are to the limit that stops the
    pilot's hands and feet: the proportional collective and auto pedal both
    work inside it. Once a frame, before either.

    A limit that may be exceeded for PROPCOLL_WINDOW_MIN or more does not stop
    them until that time is used; the first that allows less does.

Parameters:
    heli      - The helicopter [Heli]
    deltaTime - Frame time, s [Number]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/input/input.h"

#include "functions/core/core.h"

#include <algorithm>
#include <cmath>

#include "functions/core/core.hpp"

namespace bmkhs {

//Torque the rotors and the drivetrain's own drag ask of the engines, Nm at their shaft
static double tqDemand(const Heli& heli) {
    double tq = 0.0;
    for (const RotorRuntime& rotor : heli.rotorRuntime) tq += rotor.reqEngTorque;
    for (const Engine& engine : heli.engines) tq += engine.refTq * heli.drivetrainDrag;
    return tq;
}

void inputPowerRoom(Heli& heli, double deltaTime) {
    Input& input = heli.input;
    const auto drives = [](const EngineRuntime& engine) {
        return engine.engState == EngState::on && engine.engPowerLeverState == EngPowerLeverState::fly;
    };

    //What the rotors and the drivetrain ask now over what they asked PROPCOLL_TQ_LAG ago: where the gauge is going
    const double demand = tqDemand(heli);
    if (input.propCollTqLagged <= 0.0) input.propCollTqLagged = demand;
    input.propCollTqLagged += (demand - input.propCollTqLagged) * (1.0 - std::exp(-deltaTime / PROPCOLL_TQ_LAG));
    const double ahead       = (input.propCollTqLagged > 0.0) ? demand / input.propCollTqLagged : 1.0;

    //The least room to the limit that stops the lever, on any engine driving the rotor, in bands of it: 1 and over is clear of it, 0 is on it
    double room = 1.0;
    bool easing = false;
    const auto limited = [&](const std::vector<std::array<double, 3>>& tiers, double value, double band, std::vector<PropCollWindow>& clock, double heading = 1.0) {
        if (tiers.empty()) return;
        const std::size_t last = tiers.size() - 1;
        if (clock.size() < tiers.size()) clock.resize(tiers.size());

        //The time used in each tier, and the first tier that stops the lever
        std::size_t stop = tiers.size();
        for (std::size_t t = 0; t < tiers.size(); ++t) {
            const double limit     = tiers[t][0];
            const double seconds   = tiers[t][1];
            const double ceiling   = (t == last) ? 1e10 : tiers[t + 1][0];
            PropCollWindow& window = clock[t];
            if (value > limit) {
                if (value <= ceiling) window.used = std::min(window.used + deltaTime, seconds);
                window.spent = window.spent || window.used >= (seconds - PROPCOLL_WINDOW_LEAD);
            } else {
                window.used  = std::max(window.used - deltaTime, 0.0);
                window.spent = window.spent && window.used > 0.0;
            }
            if (stop > last && (window.spent || seconds < PROPCOLL_WINDOW_MIN)) stop = t;
        }
        stop = std::min(stop, last);

        double line          = tiers[stop][0];
        const double allowed = tiers[stop][1];
        const bool runOut    = allowed >= PROPCOLL_WINDOW_MIN && clock[stop].spent;
        if (runOut || (stop > 0 && allowed <= 0.0)) line *= 1.0 - PROPCOLL_WINDOW_UNDER;
        const double left = (1.0 - ((value * heading) / line)) / band;
        if (left < room) {
            room   = left;
            easing = runOut;
        }
    };
    if (input.propCollWindows.size() < heli.engines.size()) input.propCollWindows.resize(heli.engines.size());
    for (std::size_t i = 0; i < heli.engines.size() && i < heli.engineRuntime.size(); ++i) {
        const Engine& engine         = heli.engines[i];
        const EngineRuntime& runtime = heli.engineRuntime[i];
        if (!drives(runtime)) continue;
        auto& windows = input.propCollWindows[i];
        limited(heli.isSingleEng ? engine.tqLimitsSe  : engine.tqLimits,  runtime.engPctTq, PROPCOLL_TQ_BAND,  windows[0], ahead);
        limited(heli.isSingleEng ? engine.tgtLimitsSe : engine.tgtLimits, runtime.engTgt,   PROPCOLL_TGT_BAND, windows[1]);
        limited(engine.ngLimits, runtime.engPctNg, PROPCOLL_NG_BAND, windows[2]);
    }
    input.propCollRoom   = room;
    input.propCollEasing = easing;
}

}
