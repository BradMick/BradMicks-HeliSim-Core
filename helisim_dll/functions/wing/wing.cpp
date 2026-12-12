/* ----------------------------------------------------------------------------
Function: wing

Description:
    One lifting surface's forces: each panel cut into elements along its
    span, each element's lift and drag from the surface's airfoil in the air
    moving past it - the aircraft's rotation with it.

    A surface named "stabilator" is the scheduled one: its incidence follows
    heliSimStabTable by collective and airspeed, travelling to it over time,
    while it is undamaged and the DC bus is up.

    The stabilator's animation is the sim's; its position is published.

Parameters:
    heli      - The helicopter [Heli]
    wingIndex - Which surface [Number]
    wing      - That surface's config [Wing]

Returns:
    Nothing. Adds each element's lift and drag at its aerodynamic centre.
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/damage/damage.h"
#include "functions/util/util.h"

#include <algorithm>
#include <array>

#include "functions/core/core.hpp"
#include "functions/systems/systems.hpp"

namespace bmkhs {

void wing(Heli& heli, int /*wingIndex*/, const Wing& wing) {
    //Fields are the config's own property names - see helisim_wings.hpp.
    const double numElements  = wing.numElements;
    const double chordLinePos = wing.chordLinePos;
    const AirfoilTable& airfoilTable = wing.airfoilTable;
    const bool isStab = configSameName(wing.name, "stabilator");

    static constexpr const char* facings[] = {"right", "left", "forward", "backward", "up", "down"};
    static constexpr Vec3 facingVectors[] = {{1.0, 0.0, 0.0}, {-1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, -1.0, 0.0}, {0.0, 0.0, 1.0}, {0.0, 0.0, -1.0}};
    const auto faces = std::find(std::begin(facings), std::end(facings), wing.facing);
    //A surface facing none of the six makes no force
    if (faces == std::end(facings)) return;
    const Vec3 facing = facingVectors[faces - std::begin(facings)];

    const double deltaTime = heli.state.deltaTime;
    const double rho       = heli.environment.rho;
    const Vec3 heliCom     = heli.sim.centerOfMass;

    //Wing coords
    //  + A-------------+-------------B
    //    |             |             |
    //    F-------------E-------------G
    //    |             |             |
    //  - D-------------+-------------C

    double stabTheta = 0.0;
    if (isStab) {
        const double stabDamage = damageGet(heli, "stabilator");
        const bool dcBusOn      = heli.systems.dcBusOn;
        double theta            = heli.stabilatorPosition;

        const std::array<double, 15> intStabTable = mathLinearInterp(heli.heliSimStabTable, heli.collectiveOutput);
        const std::array<std::array<double, 2>, 14> stabOutputTable{{
             {15.43, intStabTable[1]}   //30kts
            ,{20.58, intStabTable[2]}   //40kts
            ,{25.72, intStabTable[3]}   //50kts
            ,{29.58, intStabTable[4]}   //57.5kts
            ,{41.16, intStabTable[5]}   //80kts
            ,{42.44, intStabTable[6]}   //82.5kts
            ,{51.44, intStabTable[7]}   //100kts
            ,{59.16, intStabTable[8]}   //115kts
            ,{61.73, intStabTable[9]}   //120kts
            ,{72.02, intStabTable[10]}  //140kts
            ,{77.17, intStabTable[11]}  //150kts
            ,{82.31, intStabTable[12]}  //160kts
            ,{84.88, intStabTable[13]}  //165kts
            ,{92.60, intStabTable[14]}  //180kts
        }};

        if (stabDamage < SYS_STAB_DMG_THRESH && dcBusOn) {
            const double desiredTheta = mathLinearInterp(stabOutputTable, heli.state.vel2D)[1];
            theta = theta + ((desiredTheta - theta) * ((1.0 / 1.5) * deltaTime));
            heli.stabilatorPosition = theta;
        }

        stabTheta = theta;
    }

    for (const std::array<Vec3, 4>& panel : wing.panels) {
        const Vec3 A_wingRootLeadingEdge  = panel[0];
        const Vec3 B_wingTipLeadingEdge   = panel[1];
        Vec3 C_wingTipTrailingEdge        = panel[2];
        Vec3 D_wingRootTrailingEdge       = panel[3];

        if (isStab) {
            const Vec3 vectorRight{1.0, 0.0, 0.0};
            // Trailing edges rotate about the leading edge
            Vec3 stabRoot          = A_wingRootLeadingEdge - D_wingRootTrailingEdge;
            stabRoot               = mathVectorRotateAroundAxis(stabRoot, vectorRight, stabTheta);
            D_wingRootTrailingEdge = A_wingRootLeadingEdge - stabRoot;

            Vec3 stabTip           = B_wingTipLeadingEdge - C_wingTipTrailingEdge;
            stabTip                = mathVectorRotateAroundAxis(stabTip, vectorRight, stabTheta);
            C_wingTipTrailingEdge  = B_wingTipLeadingEdge - stabTip;
        }

        for (int j = 0; j <= numElements - 1; ++j) {
            const Vec3 a = A_wingRootLeadingEdge  + ((B_wingTipLeadingEdge  - A_wingRootLeadingEdge)  * (j / numElements));
            const Vec3 b = A_wingRootLeadingEdge  + ((B_wingTipLeadingEdge  - A_wingRootLeadingEdge)  * ((j + 1) / numElements));
            const Vec3 c = D_wingRootTrailingEdge + ((C_wingTipTrailingEdge - D_wingRootTrailingEdge) * ((j + 1) / numElements));
            const Vec3 d = D_wingRootTrailingEdge + ((C_wingTipTrailingEdge - D_wingRootTrailingEdge) * (j / numElements));

            const Vec3 f = d + ((a - d) * (1.0 - chordLinePos));
            const Vec3 g = c + ((b - c) * (1.0 - chordLinePos));
            const Vec3 e = f + ((g - f) * 0.5);

            Vec3 chordLine = (a + ((b - a) * 0.5)) - (d + ((c - d) * 0.5));
            chordLine      = vectorNormalized(chordLine);

            Vec3 relativeWind = heli.state.velModelSpace * -1.0;

            const Vec3 fromAeroCenterToCOM = e - heliCom;
            const Vec3 angularVel          = heli.state.angVelModelSpace;

            Vec3 localRelWind = vectorCrossProduct(angularVel, fromAeroCenterToCOM);
            localRelWind      = localRelWind * -1.0;
            relativeWind      = relativeWind + localRelWind;

            Vec3 up = vectorCrossProduct(vectorNormalized(g - f), chordLine);
            up      = vectorNormalized(up);
            if (vectorDotProduct(up, facing) < 0.0) up = up * -1.0;

            const double relWindY = vectorDotProduct(chordLine, relativeWind);
            const double relWindZ = vectorDotProduct(up, relativeWind);
            relativeWind          = (chordLine * relWindY) + (up * relWindZ);

            const Vec3 relativeWindNormalized = vectorNormalized(relativeWind);
            double AoA = vectorDotProduct(chordLine, relativeWindNormalized * -1.0);
            AoA = std::min(std::max(AoA, -1.0), 1.0);
            AoA = acosDeg(AoA);

            const double yAxisDotRelativeWind = vectorDotProduct(up, relativeWindNormalized);
            if (yAxisDotRelativeWind < 0.0) AoA = AoA * -1.0;

            //Lift and drag coefficients - one table read, the row is {AoA, CL, CD}
            const double area = mathGetArea(a, b, c, d);
            const std::array<double, 3> coefs = mathLinearInterp(airfoilTable, AoA);
            const double CL   = coefs[1];
            const double CD   = coefs[2];
            const double v    = vectorMagnitude(relativeWind);
            const double lift = CL * 0.5 * rho * area * (v * v);
            const double drag = CD * 0.5 * rho * area * (v * v);

            Vec3 liftVector = vectorCrossProduct(relativeWindNormalized, up);
            liftVector      = vectorCrossProduct(liftVector, relativeWindNormalized);
            liftVector      = vectorNormalized(liftVector);
            liftVector      = liftVector * lift;

            Vec3 dragVector = vectorNormalized(relativeWind) * -1.0;
            dragVector      = dragVector * drag;

            utilAddForce(heli, liftVector, e);
            utilAddForce(heli, dragVector, e);
        }
    }
}

}
