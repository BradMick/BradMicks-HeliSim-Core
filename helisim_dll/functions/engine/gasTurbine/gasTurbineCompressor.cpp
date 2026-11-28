/* ----------------------------------------------------------------------------
Function: gasTurbineCompressor

Description:
    Compressor, stations 2 -> 3. Everything follows corrected Ng through the map.

Parameters:
    engine - That engine's config [Engine]
    ng     - Spool speed at the top of the frame [Number]
    fat    - Ambient temperature, deg C [Number]
    pAmb   - Ambient pressure, kPa [Number]
    velFwd - Airspeed into the inlet, m/s [Number]

Returns:
    Corrected Ng, pressure ratio, airflow kg/s, T3 K, P3 kPa, compressor power kW,
    the compressor turbine's expansion ratio, inlet velocity m/s, inlet
    temperature over standard [Compressor]
---------------------------------------------------------------------------- */
#include "functions/engine/engine.h"
#include "functions/math/math.h"

#include <algorithm>

#include "functions/core/core.hpp"
#include "functions/engine/engine.hpp"

namespace bmkhs {

Compressor gasTurbineCompressor(const Engine& engine, double ng, double fat, double pAmb, double velFwd) {
    //Ram - forward speed raises the inlet's total temperature and pressure; the inlet keeps ramRecovery
    //of the pressure rise, so standing still it sees ambient.
    const double tAmb  = fat + DEG_C_TO_KELVIN;
    const double mach2 = std::pow(std::max(velFwd, 0.0), 2.0) / (GT_GAMMA_COLD * GT_R_AIR * 1000 * tAmb);
    const double ram   = 1 + (((GT_GAMMA_COLD - 1) / 2) * mach2);
    const double t2    = tAmb * ram;
    const double p2    = pAmb + (engine.ramRecovery * ((pAmb * std::pow(ram, GT_GAMMA_COLD / (GT_GAMMA_COLD - 1))) - pAmb));

    const double theta = t2 / GT_STD_TEMP_K;
    const double nc    = ng / std::sqrt(theta);

    const std::array<double, 5> map = mathLinearInterp(engine.compressorMap, nc / engine.maxNg);
    const double prFrac   = map[1];
    const double flowFrac = map[2];
    const double eff      = map[3];
    const double ctFrac   = map[4];

    const double designPr = engine.pressureRatio;
    const double pr       = designPr * prFrac;
    const double airflow  = mathLinearInterp(engine.airflowTable, fat)[1];
    const double mDot     = engine.massFlow * flowFrac * airflow * (p2 / GT_STD_PRESSURE_KPA) / std::sqrt(theta);

    const double xc        = (GT_GAMMA_COLD - 1) / GT_GAMMA_COLD;
    const double t3        = t2 * (1 + ((std::pow(pr, xc) - 1) / eff));
    const double compPower = mDot * GT_CP_COLD * (t3 - t2);

    //Logged only, until ram air reads it.
    const double inletArea = std::numbers::pi * std::pow(engine.inletDiameter / 2, 2.0);
    const double inletVel  = mDot / inletArea / (p2 / (GT_R_AIR * t2));

    return Compressor{nc, pr, mDot, t3, p2 * pr, compPower, std::pow(designPr, ctFrac), inletVel, theta};
}

}
