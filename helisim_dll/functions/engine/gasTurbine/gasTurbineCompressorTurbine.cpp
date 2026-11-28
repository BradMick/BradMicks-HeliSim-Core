/* ----------------------------------------------------------------------------
Function: gasTurbineCompressorTurbine

Description:
    Compressor turbine, stations 4 -> 4.5. Its power against the compressor's steps
    Ng, and TGT is read at its exit.

Parameters:
    engine       - That engine's config [Engine]
    ng           - Spool speed at the top of the frame [Number]
    tgt          - TGT at the top of the frame, deg C [Number]
    t4           - Combustor exit temperature, K [Number]
    p3           - Compressor exit pressure, kPa [Number]
    mDot         - Airflow, kg/s [Number]
    compPower    - Compressor power, kW [Number]
    ctExpansion  - This turbine's expansion ratio [Number]
    starterTq    - Starter torque on the spool [Number]
    residualHeat - Heat left from the last run; 1.0 is a purged hot section [Number]
    fat          - Free air temperature, deg C [Number]
    velY         - Forward speed, m/s [Number]
    running      - Burning, as opposed to cranked [Boolean]
    spooling     - Spooling down, unfired and uncranked [Boolean]
    deltaTime    - Frame time [Number]

Returns:
    Stepped Ng, stepped TGT deg C, T4.5 K, P4.5 kPa [CompressorTurbine]
---------------------------------------------------------------------------- */
#include "functions/engine/engine.h"

#include <algorithm>
#include <cmath>

#include "functions/core/core.hpp"
#include "functions/engine/engine.hpp"

namespace bmkhs {

CompressorTurbine gasTurbineCompressorTurbine(const Engine& engine, double ng, double tgt, double t4, double p3,
    double mDot, double compPower, double ctExpansion, double starterTq, double residualHeat, double fat,
    double velY, bool running, bool spooling, double deltaTime) {
    const double m       = std::max(mDot, 0.001);
    const double xh      = (GT_GAMMA_HOT - 1) / GT_GAMMA_HOT;
    const double ctPower = m * GT_CP_HOT * engine.turbineEfficiency * t4 * (1 - std::pow(ctExpansion, -xh));
    const double t45     = t4 - (ctPower / (m * GT_CP_HOT));

    //Spooling down, the unfired compressor's drag is what stops it; the floor finishes the stop.
    const double drag  = spooling ? (engine.compDrag * ng * ng) + engine.compDragFloor : 0.0;
    //Power over speed: the turbines' surplus as a torque, in the same units as the starter and the drag.
    //Unchanged at Ng 1.0; below it the same surplus turns the spool harder, as torque does.
    const double ngDot = ((((ctPower - compPower) / engine.spoolUnitKw) / std::max(ng, GT_NG_TORQUE_FLOOR))
                       + starterTq - drag) / engine.spoolInertia;
    //No higher than the engine's own mechanical maximum - the fly-weight trip shuts it down there.
    const double ngNew = std::clamp(ng + (ngDot * deltaTime), 0.0, engine.maxNg);

    //Fades as Ng comes up, because the spool rising IS the hot section purging.
    const double currentHeat = 1.0 + ((residualHeat - 1.0) * std::max(1.0 - (ngNew / engine.idleNg), 0.0));
    const double tgtHot      = running ? fat + (currentHeat * (t45 - DEG_C_TO_KELVIN - fat)) : fat;

    //The gauge lags the gas. Ng is the windmill, still air the floor once stopped, then ram.
    const double coolRate = GT_TGT_COOL_RATE * (ngNew + GT_TGT_STILL_AIR + (std::max(velY, 0.0) * GT_TGT_RAM_AIR));
    const double rate     = (tgtHot > tgt) ? GT_TGT_HEAT_RATE : coolRate;
    const double tgtNew   = tgt + ((tgtHot - tgt) * rate * deltaTime);

    return CompressorTurbine{ngNew, tgtNew, t45, p3 / ctExpansion};
}

}
