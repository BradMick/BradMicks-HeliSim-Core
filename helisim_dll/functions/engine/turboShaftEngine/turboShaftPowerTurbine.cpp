/* ----------------------------------------------------------------------------
Function: turboShaftPowerTurbine

Description:
    The free turbine, stations 4.5 -> 5. The gas expands to ambient across it, and
    that torque accelerates its own speed. Np is state, not the rotor's.

    The freewheel grips on speed alone: the turbine drives the rotor and is never
    driven by it, so a shutdown and an autorotation decouple through the same
    branch.

Parameters:
    engine    - That engine's config [Engine]
    t45       - Gas temperature at its inlet, K [Number]
    p45       - Gas pressure at its inlet, kPa [Number]
    p2        - Ambient pressure, kPa [Number]
    mDot      - Airflow, kg/s [Number]
    running   - Burning, as opposed to cranked [Boolean]
    np        - Np at the top of the frame, normalised [Number]
    nrFrac    - Rotor speed as a fraction of governed Np [Number]
    deltaTime - Frame time [Number]

Returns:
    Shaft torque in Nm, the stepped Np, whether the freewheel is engaged,
    exhaust temperature K [PowerTurbine]
---------------------------------------------------------------------------- */
#include "functions/engine/engine.h"

#include <algorithm>
#include <cmath>

#include "functions/core/core.hpp"
#include "functions/engine/engine.hpp"

namespace bmkhs {

PowerTurbine turboShaftPowerTurbine(const Engine& engine, double t45, double p45, double p2, double mDot,
    bool /*running*/, double np, double nrFrac, double deltaTime) {
    const double refTq = engine.refTq;

    double t5      = t45;
    double ptPower = 0.0;
    if (p45 > p2) {
        const double xh = (GT_GAMMA_HOT - 1) / GT_GAMMA_HOT;
        t5      = t45 * (1 - (engine.ptEfficiency * (1 - std::pow(p2 / p45, xh))));
        ptPower = std::max(mDot, 0.0) * GT_CP_HOT * (t45 - t5);
    }

    //Torque is power over shaft speed - at design Np, the torque gauge's own reference; slower, more.
    double shaftTq = ((ptPower / engine.powerKw) / std::max(np, 1.0 / GT_PT_STALL_TQ)) * refTq;
    shaftTq = std::min(shaftTq, GT_PT_STALL_TQ * refTq);

    //Windmilling only - gas flowing over the turbine drives it, so the floor applies just when
    //there is none behind it. It finishes the stop, since np^2 alone only asymptotes.
    const double npDrag = (engine.ptDrag * np * np) + ((shaftTq <= 0.0) ? engine.ptDragFloor : 0.0);
    const double npDot  = ((shaftTq / refTq) - npDrag) / engine.ptInertia;
    const double npFree = std::max(np + (npDot * deltaTime), 0.0);

    //A sprag clutch: engaged while the turbine, free, would keep up with the rotor; released the
    //moment the rotor overruns it - running or not.
    const bool clutch = npFree >= nrFrac;
    //Engaged, the pair are one shaft and the transmission integrates them together.
    return PowerTurbine{shaftTq, clutch ? nrFrac : npFree, clutch, t5};
}

}
