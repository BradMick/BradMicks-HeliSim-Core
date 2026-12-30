/* ----------------------------------------------------------------------------
Function: rotorBlade

Description:
    One blade, worked at its 75% radius point: pitch, local velocity, induced
    velocity, lift and drag, and from them the thrust and torque, applied there.
    The maths is fn_exampleRotor's, vetted against the author's spreadsheet.

    The blade is hinged, so its lift does not lift the hub by its arm: the
    aircraft gets the pull at the hinge, and the lift's moment goes to the
    coning and flapping (rotorConeDynamics, rotorFlapDynamics).

    The forces are handed to utilAddForce plain, in newtons. The frame time
    the SQF multiplies each by is put on by rigidBodyUpdate and coreForces.

Parameters:
    heli         - The helicopter [Heli]
    rotorIndex   - Which rotor [Number]
    rotor        - That rotor [Rotor]
    airfoil      - Its section [Airfoil]
    blade        - The blade [RotorBlade]
    uVec         - Up along the mast [Vec3]
    omega        - rad/s [Number]
    feather      - Blade pitch from the controls, deg [RotorFeather]

Returns:
    Its thrust, its torque and what a degree more collective adds [BladeLoad]. Sets its flap moment
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/util/util.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <string>

#include "functions/core/core.hpp"
#include "functions/rotor/rotor.hpp"

namespace bmkhs {

BladeLoad rotorBlade(Heli& heli, int rotorIndex, const Rotor& rotor, const Airfoil& airfoil, const RotorBlade& blade,
    const Vec3& uVec, double omega, const RotorFeather& feather) {
    const double airDensity = heli.environment.rho;
    const double radius_75  = rotor.bladeRadius * 0.75;
    const Vec3 bladePos     = blade.hingePos + (blade.dir * (radius_75 - blade.hinge));

    //Blade pitch at 75% radius. A blade is highest a quarter turn after its lift, so the cyclic goes in a quarter turn before:
    //forward stick lowers the nose of the disc from the sides, left stick its left from the nose and tail
    const double theta      = rotor.bladeRootAngle + feather.coll + (rotor.bladeTwist * 0.75)
                            - (feather.pitch * sinDeg(blade.psi))
                            + (feather.roll  * cosDeg(blade.psi));

    //The disc's velocity through the air, along the mast and across it, the same for every blade
    const Vec3 heliCom      = heli.sim.centerOfMass;
    const Vec3 velModel     = heli.state.velModelSpace;
    const double V_climb    = vectorDotProduct(velModel, uVec);
    const double V_fwd      = vectorMagnitude(velModel - (uVec * V_climb));
    //This blade's share of the forward speed, m/s: more air over it advancing, less retreating
    const double u          = vectorDotProduct(velModel, blade.travelDir);
    //The blade point's own, m/s, + up: its flapping, the forward speed meeting it at its flap angle, and the aircraft's turning.
    //The rates are left-handed
    const Vec3 turnVel      = vectorCrossProduct(heli.state.angVelModelSpace, bladePos - heliCom);
    const double bladeVel   = (blade.flapRate * (radius_75 - blade.hinge)) + (vectorDotProduct(velModel, blade.up) - V_climb)
                            - vectorDotProduct(turnVel, blade.up);

    const double V_tip      = omega * rotor.bladeRadius;
    const double v_75       = std::max((omega * radius_75) + u, 1.0);
    const double mach       = v_75 / std::sqrt(HEAT_RATIO_AIR * GAS_CONSTANT_DRY_AIR * (heli.environment.fat + DEG_C_TO_KELVIN));
    const double area       = rotor.bladeRadius * rotor.bladeChord;
    const double sweptArea  = (std::numbers::pi * (rotor.bladeRadius * rotor.bladeRadius)) / rotor.numBlades;

    //Blade lift for a lift coefficient of 1, N, and the same over 2 rho A of the blade's share of the disc
    const double liftPerCl  = 0.5 * airDensity * (((V_tip * V_tip) / 3.0) + (V_tip * u) + (u * u)) * area;
    const double k          = liftPerCl / (2 * airDensity * sweptArea);

    const auto [vi, coefs]  = rotorInducedFlowSolver(heli, rotorIndex, blade.index, theta, V_climb, V_fwd, bladeVel, v_75, k, airfoil, mach, blade.ground);

    //All the air the blade meets: the disc's climb, the induced flow and its own motion
    const double airAngle    = atan2Deg(V_climb + vi + bladeVel, v_75);

    const double inflowAngle = atan2Deg(V_climb + vi, v_75);
    const double lift        = liftPerCl * coefs.lift * blade.liftScale;
    const double drag        = liftPerCl * coefs.drag;

    //Thrust along the blade's normal, N, and torque about the mast, Nm - both act at the 75% radius point
    const double thrust       = (lift * cosDeg(inflowAngle)) - (drag * sinDeg(inflowAngle));
    //The lift leaned by all that air, and the drag (Padfield, Helicopter Flight Dynamics, eqs 3.25 and 3.111), then its own momentum. The pack's
    //correction is on both: what the air puts into a blade's flapping, its momentum gives back
    const double torque       = ((((lift * sinDeg(airAngle)) + (drag * cosDeg(airAngle))) * radius_75) + blade.momentum) * blade.torqueScale;

    //The aircraft gets the pull at the hinge, along the flapped blade's normal, and the torque's drag at 75% radius
    const Vec3 thrustVector  = blade.up * (thrust + blade.hingePull);
    const Vec3 dragVector    = blade.travelDir * -(torque / radius_75);
    utilAddForce(heli, thrustVector, blade.hingePos);
    utilAddForce(heli, dragVector, bladePos);

    heli.rotorState.rotorFlapMoment[rotorIndex][blade.index] = thrust * (radius_75 - blade.hinge);

    //Two rows per blade under its name, as the simple rotor has them
    if (coreSettings().keepsForces()) {
        const std::string name = std::string((rotorIndex == 1) ? "tail" : "main") + std::to_string(rotorIndex)
            + " blade " + std::to_string(blade.index);
        heli.dbgForces.push_back({name, thrustVector, blade.hingePos - heliCom});
        heli.dbgForces.push_back({name, dragVector, bladePos - heliCom});
    }

    //The solver's own equation and the thrust's, each by the blade's pitch. The proportional collective flies by it
    const double liftSlope  = coefs.liftSlope;
    const double dragSlope  = coefs.dragSlope;
    const double through    = V_climb + vi;
    const double wake       = std::max(std::sqrt((V_fwd * V_fwd) + (through * through)), 1.0);
    const double air        = through + bladeVel;
    const double airPerMps  = deg(v_75 / ((v_75 * v_75) + (air * air)));
    const double flowPer    = blade.ground * k * liftSlope / (wake + (vi * through / wake) + (k * liftSlope * blade.ground * airPerMps));
    const double aoaPer     = 1.0 - (airPerMps * flowPer);
    const double perDeg     = liftPerCl * ((((liftSlope * cosDeg(inflowAngle)) - (dragSlope * sinDeg(inflowAngle))) * aoaPer)
                            - (((coefs.lift * sinDeg(inflowAngle)) + (coefs.drag * cosDeg(inflowAngle))) * flowPer * v_75 / ((v_75 * v_75) + (through * through))));

    return {thrust, torque, blade.linked ? perDeg * blade.liftScale : 0.0};
}

}
