/* ----------------------------------------------------------------------------
Function: fuselageTop

Description:
    The lift and drag of the fuselage's top panels, each a small wing of the
    fuselage's airfoil in the air moving fore, aft and vertically past it -
    the aircraft's pitch rate with it.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing. Adds each panel's lift and drag at its centre.
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/util/util.h"

#include <algorithm>

#include "functions/core/core.hpp"

namespace bmkhs {

void fuselageTop(Heli& heli) {
    const FuselagePanelSet* panelSet = fuselagePanelSet(heli, "fuselageTop");
    if (!panelSet) return;

    const Vec3 heliCom = heli.sim.centerOfMass;
    const double rho   = heli.environment.rho;

    const Vec3 facing = (panelSet->facing == "down") ? Vec3{0.0, 0.0, -1.0} : Vec3{0.0, 0.0, 1.0};
    const AirfoilTable& airfoilTable = airfoilGet(heli, heli.fuselageAirfoil, "fuselage top");

    for (const std::array<Vec3, 4>& verts : panelSet->panels) {
        const Vec3& a = verts[0];
        const Vec3& b = verts[1];
        const Vec3& c = verts[2];
        const Vec3& d = verts[3];

        const Vec3 f = d - ((d - c) * 0.5);
        const Vec3 g = a - ((a - b) * 0.5);
        const Vec3 e = g + ((f - g) * 0.5);

        //Normal from the quad itself, pointed the way it faces.
        Vec3 up = vectorNormalized(vectorCrossProduct(c - a, d - b));
        if (vectorDotProduct(up, facing) < 0.0) up = up * -1.0;
        const Vec3 chordLine = vectorNormalized(Vec3{0.0, 1.0, 0.0} - (up * up.y));

        const Vec3 velModelSpace    = heli.state.velModelSpace * -1.0;
        const Vec3 angVelModelSpace = heli.state.angVelModelSpace * -1.0;
        const Vec3 deltaPos         = e - heliCom;
        const double relWindY       = velModelSpace.y;
        const double relWindZ       = velModelSpace.z;
        const double locRelWindZ    = angVelModelSpace.x * -deltaPos.y;
        const Vec3 relWind{0.0, relWindY, relWindZ + locRelWindZ};

        const Vec3 relWindNormalized = vectorNormalized(relWind);
        const double aoa = atan2Deg(vectorDotProduct(relWindNormalized, up), vectorDotProduct(relWindNormalized, chordLine));

        //Lift and drag coefficients - one table read, the row is {AoA, CL, CD}
        const double area = mathGetArea(a, b, c, d);
        const std::array<double, 3> coefs = mathLinearInterp(airfoilTable, aoa);
        const double CL   = coefs[1];
        const double CD   = coefs[2];
        const double v    = std::min(vectorMagnitude(relWind), VEL_VNE);
        const double lift = CL * 0.5 * rho * area * (v * v);

        //Drag
        const double relWindN = vectorDotProduct(velModelSpace, up);
        const double drag     = CD * 0.5 * rho * area * (relWindN * relWindN);

        Vec3 liftVector = vectorCrossProduct(relWindNormalized, up);
        liftVector      = vectorCrossProduct(liftVector, relWindNormalized);
        liftVector      = vectorNormalized(liftVector);
        liftVector      = liftVector * lift;

        Vec3 dragVector = vectorNormalized(relWind) * -1.0;
        dragVector      = dragVector * drag;

        utilAddForce(heli, liftVector, e);
        utilAddForce(heli, dragVector, e);
    }
}

}
