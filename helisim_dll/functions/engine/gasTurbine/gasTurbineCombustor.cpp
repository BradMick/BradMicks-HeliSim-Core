/* ----------------------------------------------------------------------------
Function: gasTurbineCombustor

Description:
    Combustor, stations 3 -> 4. Fuel heat raises the compressed air to T4.

Parameters:
    engine  - That engine's config [Engine]
    t3      - Compressor exit temperature, K [Number]
    mDot    - Airflow, kg/s [Number]
    fuelCmd - Commanded fuel, normalised [Number]
    running - Burning, as opposed to cranked [Boolean]

Returns:
    T4, K [Number]
---------------------------------------------------------------------------- */
#include "functions/engine/engine.h"

#include <algorithm>

#include "functions/engine/engine.hpp"

namespace bmkhs {

double gasTurbineCombustor(const Engine& engine, double t3, double mDot, double fuelCmd, bool running) {
    if (!running) return t3;

    const double fuelKgs = fuelCmd * engine.maxFuelFlow;
    return t3 + (fuelKgs * engine.fuelLhv * engine.combustorEfficiency / (std::max(mDot, 0.001) * GT_CP_HOT));
}

}
