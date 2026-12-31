/* ----------------------------------------------------------------------------
Function: wing

Description:
    One lifting surface's forces: its elements' lift and drag from the
    surface's airfoil, with the rotor's wake where it declares its tables.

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

        if (stabDamage < SYS_STAB_DMG_THRESH && dcBusOn) {
            const double desiredTheta = mathLinearInterp2D(wing.heliSimStabTable, heli.input.collectiveOutput, heli.state.vel2D);
            //A trim solve's run flies it where the schedule has it, not on its way there
            theta = heli.trim.trimSolving ? desiredTheta : theta + ((desiredTheta - theta) * ((1.0 / 1.5) * deltaTime));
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

    //The main rotor's wake at the surface. None where it declares no tables
    const Vec3 wake = rotorWakeSolver(heli, wing.rotorWakeDown, wing.rotorWakeAft);

    aeroSurfaceAddForce(heli, "wing " + std::to_string(wingIndex), *elements, wing.airfoilTable, wake, wing.dynPressureRatio);
}

}
