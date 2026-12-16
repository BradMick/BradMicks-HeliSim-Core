/* ----------------------------------------------------------------------------
Function: wing

Description:
    One lifting surface's forces: its elements' lift and drag from the
    surface's airfoil, with the rotor's downwash where it declares one.

    A surface named "stabilator" is the scheduled one: its incidence follows
    heliSimStabTable by collective and airspeed, travelling to it over time,
    while it is undamaged and the DC bus is up. It moves, so it is cut and
    grouped every frame.

    The stabilator's animation is the sim's; its position is kept for it,
    stabilatorPosition.

Parameters:
    heli      - The helicopter [Heli]
    wingIndex - Which surface [Number]
    wing      - That surface's config [Wing]

Returns:
    Nothing. Adds each element's lift and drag at its point.
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/damage/damage.h"

#include <array>
#include <string>

#include "functions/core/core.hpp"
#include "functions/systems/systems.hpp"

namespace bmkhs {

void wing(Heli& heli, int wingIndex, const Wing& wing) {
    //Fields are the config's own property names - see helisim_wings.hpp.
    const std::vector<AeroElement>* elements = &wing.elements;
    const bool isStab = configSameName(wing.name, "stabilator");

    const double deltaTime = heli.state.deltaTime;

    std::vector<AeroElement> stabElements;
    if (isStab) {
        const double stabDamage = damageGet(heli, "stabilator");
        const bool dcBusOn      = heli.systems.dcBusOn;

        double theta = heli.stabilatorPosition;

        const std::array<double, 15> intStabTable = mathLinearInterp(heli.heliSimStabTable, heli.input.collectiveOutput);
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

        std::vector<std::array<Vec3, 4>> panels;
        panels.reserve(wing.panels.size());
        for (const std::array<Vec3, 4>& panel : wing.panels) {
            const Vec3 A_wingRootLeadingEdge = panel[0];
            const Vec3 B_wingTipLeadingEdge  = panel[1];
            Vec3 C_wingTipTrailingEdge       = panel[2];
            Vec3 D_wingRootTrailingEdge      = panel[3];

            const Vec3 vectorRight{1.0, 0.0, 0.0};

            // Trailing edges rotate about the leading edge
            Vec3 stabRoot          = A_wingRootLeadingEdge - D_wingRootTrailingEdge;
            stabRoot               = mathVectorRotateAroundAxis(stabRoot, vectorRight, theta);
            D_wingRootTrailingEdge = A_wingRootLeadingEdge - stabRoot;

            Vec3 stabTip           = B_wingTipLeadingEdge - C_wingTipTrailingEdge;
            stabTip                = mathVectorRotateAroundAxis(stabTip, vectorRight, theta);
            C_wingTipTrailingEdge  = B_wingTipLeadingEdge - stabTip;

            panels.push_back({A_wingRootLeadingEdge, B_wingTipLeadingEdge, C_wingTipTrailingEdge, D_wingRootTrailingEdge});
        }

        //It moves, so it is cut and grouped every frame
        stabElements = aeroSurface(panels, wing.facing, wing.numElements, wing.chordLinePos);
        if (!stabElements.empty()) stabElements = {aeroSurfaceGroup(stabElements)};
        elements     = &stabElements;
    }

    //Rotor downwash at the surface, by airspeed - straight down. None where the surface declares no table
    Vec3 downwash{0.0, 0.0, 0.0};
    if (!wing.downwashTable.empty()) {
        downwash = Vec3{0.0, 0.0, -(mathLinearInterp(wing.downwashTable, heli.state.vel2D)[1])};
    }

    aeroSurfaceAddForce(heli, "wing " + std::to_string(wingIndex), *elements, wing.airfoilTable, downwash, wing.dynPressureRatio);
}

}
