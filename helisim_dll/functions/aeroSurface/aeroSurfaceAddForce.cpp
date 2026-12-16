/* ----------------------------------------------------------------------------
Function: aeroSurfaceAddForce

Description:
    Lift and drag on each element at its point. Every surface is one element
    (aeroSurfaceGroup).

Parameters:
    heli             - The helicopter [Heli]
    label            - The surface's name in the flight log's forces [String]
    elements         - The elements [Array of AeroElement]
    coefTable        - Rows {AoA deg, CL, CD} [Array]
    downwash         - Air added to what each element meets, model space, m/s.
                       Default none [Vec3]
    dynPressureRatio - Scales each element's dynamic pressure. Default 1 [Number]

Returns:
    Nothing. Adds each element's lift and drag at its point.
---------------------------------------------------------------------------- */
#include "functions/aeroSurface/aeroSurface.h"

#include "functions/core/core.h"
#include "functions/util/util.h"

#include <algorithm>

#include "functions/core/core.hpp"

namespace bmkhs {

void aeroSurfaceAddForce(Heli& heli, const std::string& label, std::span<const AeroElement> elements,
    std::span<const std::array<double, 3>> coefTable, const Vec3& downwash, double dynPressureRatio) {
    const double rho          = heli.environment.rho * dynPressureRatio;
    const Vec3 velModelSpace  = heli.state.velModelSpace;
    const Vec3 angularVel     = heli.state.angVelModelSpace;
    const Vec3 heliCom        = heli.sim.centerOfMass;

    for (const AeroElement& element : elements) {
        const Vec3& e         = element.point;
        const double area     = element.area;
        const Vec3& chordLine = element.chordLine;
        const Vec3& up        = element.up;

        //Air the element meets: the motion reversed plus w x r (the rates are left-handed), plus the downwash
        Vec3 relativeWind = ((velModelSpace * -1.0) + vectorCrossProduct(angularVel, e - heliCom)) + downwash;

        //Spanwise air left out
        const double relWindY = vectorDotProduct(chordLine, relativeWind);
        const double relWindZ = vectorDotProduct(up, relativeWind);
        relativeWind          = (chordLine * relWindY) + (up * relWindZ);

        const Vec3 relativeWindNormalized = vectorNormalized(relativeWind);
        double AoA = vectorDotProduct(chordLine, relativeWindNormalized * -1.0);
        AoA = std::clamp(AoA, -1.0, 1.0);
        AoA = acosDeg(AoA);

        const double yAxisDotRelativeWind = vectorDotProduct(up, relativeWindNormalized);
        if (yAxisDotRelativeWind < 0.0) AoA = AoA * -1.0;

        //Lift and drag coefficients - one table read, the row is {AoA, CL, CD}
        const std::array<double, 3> coefs = mathLinearInterp(coefTable, AoA);
        const double CL   = coefs[1];
        const double CD   = coefs[2];
        const double v    = std::min(vectorMagnitude(relativeWind), VEL_VNE);
        const double lift = CL * 0.5 * rho * area * (v * v);
        const double drag = CD * 0.5 * rho * area * (v * v);

        Vec3 liftVector = vectorCrossProduct(relativeWindNormalized, up);
        liftVector      = vectorCrossProduct(liftVector, relativeWindNormalized);
        liftVector      = vectorNormalized(liftVector);
        liftVector      = liftVector * lift;

        //Drag acts along the relative wind
        const Vec3 dragVector = relativeWindNormalized * drag;

        if (coreSettings().flightLog) heli.dbgForces.push_back({label, liftVector + dragVector, e - heliCom});

        utilAddForce(heli, liftVector, e);
        utilAddForce(heli, dragVector, e);
    }
}

}
