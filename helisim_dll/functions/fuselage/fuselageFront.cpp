/* ----------------------------------------------------------------------------
Function: fuselageFront

Description:
    The drag of the fuselage's front panels, each along its own normal, from
    the set's drag coefficient by pressure altitude. Applied at the centre of
    mass, so it makes no moment.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing. Adds each panel's drag.
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/util/util.h"

#include <algorithm>

#include "functions/core/core.hpp"

namespace bmkhs {

void fuselageFront(Heli& heli) {
    const FuselagePanelSet* panelSet = fuselagePanelSet(heli, "fuselageFront");
    if (!panelSet) return;

    const Vec3 heliCom = heli.sim.centerOfMass;
    const double rho   = heli.environment.rho;

    const Vec3 facing = (panelSet->facing == "backward") ? Vec3{0.0, -1.0, 0.0} : Vec3{0.0, 1.0, 0.0};

    for (const std::array<Vec3, 4>& verts : panelSet->panels) {
        const Vec3& a = verts[0];
        const Vec3& b = verts[1];
        const Vec3& c = verts[2];
        const Vec3& d = verts[3];

        //Normal from the quad itself, pointed the way it faces.
        Vec3 vecFwd = vectorNormalized(vectorCrossProduct(c - a, d - b));
        if (vectorDotProduct(vecFwd, facing) < 0.0) vecFwd = vecFwd * -1.0;

        const double velFwd = vectorDotProduct(heli.state.velModelSpace, vecFwd);
        const double v      = std::min(std::max(velFwd, -VEL_VNE), VEL_VNE);
        const double pa     = heli.environment.barAlt;
        const double CD     = mathLinearInterp(panelSet->dragCoefTable, pa)[1];
        const double area   = mathGetArea(a, b, c, d);
        const double drag   = CD * 0.5 * rho * area * (v * v);

        Vec3 dragVector = vecFwd * ((velFwd < 0.0) ? 1.0 : -1.0);
        dragVector      = dragVector * drag;

        //Applied AT the CoM, so the arm is zero and this makes no moment
        utilAddForce(heli, dragVector, heliCom);
    }
}

}
