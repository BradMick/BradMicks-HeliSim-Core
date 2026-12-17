/* ----------------------------------------------------------------------------
Function: turboShaftEngineSteadyState

Description:
    Where turboShaftEngine settles at a torque, in the aircraft's air and at
    governed Np. The Ng that makes the torque is found by halving between idle
    and the Ng limiter; a torque outside that gets the nearer end. At each Ng
    the gas is as hot as it takes for the compressor turbine to match the
    compressor, which is what steady means.

Parameters:
    heli   - The helicopter [Heli]
    engine - That engine's config [Engine]
    torque - The torque to make, as a fraction of its 100% torque [Number]

Returns:
    Ng, TGT, fuel, and the torque it makes [SteadyState]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>
#include <cmath>

#include "functions/core/core.hpp"
#include "functions/engine/engine.hpp"

namespace bmkhs {

SteadyState turboShaftEngineSteadyState(const Heli& heli, const Engine& engine, double torque) {
    const double fat  = heli.environment.fat;
    //kPa, as turboShaftEngine takes it
    const double p2   = heli.environment.pressure * 0.1;
    const double velY = heli.state.velModelSpace.y;
    const double xh   = (GT_GAMMA_HOT - 1) / GT_GAMMA_HOT;

    const auto steadyAt = [&](double ng) {
        const Compressor compressor = gasTurbineCompressor(engine, ng, fat, p2, velY);
        const double heatFlow = std::max(compressor.mDot, 0.001) * GT_CP_HOT;
        const double t4  = compressor.compPower
                         / (heatFlow * engine.turbineEfficiency * (1 - std::pow(compressor.ctExpansion, -xh)));
        const double t45 = t4 - (compressor.compPower / heatFlow);
        const PowerTurbine powerTurbine = turboShaftPowerTurbine(engine, t45, compressor.p3 / compressor.ctExpansion, p2,
            compressor.mDot, true, 1.0, 1.0, 0.0);
        return SteadyState{ng, t45 - DEG_C_TO_KELVIN,
            (t4 - compressor.t3) * heatFlow / (engine.fuelLhv * engine.combustorEfficiency * engine.maxFuelFlow),
            powerTurbine.shaftTq / engine.refTq};
    };

    double low  = engine.idleNg;
    double high = std::max(std::min(engine.ngLimitMax, engine.ngLimitBase + (engine.ngLimitSlope * fat)), low);
    for (int i = 0; i < GT_SEED_BISECTIONS; ++i) {
        const double mid = 0.5 * (low + high);
        if (steadyAt(mid).torque > torque) high = mid; else low = mid;
    }
    return steadyAt(0.5 * (low + high));
}

}
