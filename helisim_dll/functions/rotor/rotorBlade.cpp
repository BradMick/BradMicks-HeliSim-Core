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
    airfoilTable - {AoA deg, CL, CD} rows [AirfoilTable]
    blade        - The blade [RotorBlade]
    uVec         - Up along the mast [Vec3]
    omega        - rad/s [Number]
    feather      - Blade pitch from the controls, deg [RotorFeather]

Returns:
    Its thrust and torque [BladeLoad]. Sets its flap moment
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/util/util.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <string>

#include "functions/rotor/rotor.hpp"

namespace bmkhs {

BladeLoad rotorBlade(Heli& heli, int rotorIndex, const Rotor& rotor, const AirfoilTable& airfoilTable, const RotorBlade& blade,
    const Vec3& uVec, double omega, const RotorFeather& feather) {
    const double airDensity = heli.environment.rho;
    const double radius_75  = rotor.bladeLength * 0.75;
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

    const double V_tip      = omega * rotor.bladeLength;
    const double v_75       = std::max((omega * radius_75) + u, 1.0);
    const double area       = rotor.bladeLength * rotor.bladeChord;
    const double sweptArea  = (std::numbers::pi * (rotor.bladeLength * rotor.bladeLength)) / rotor.numBlades;

    //Blade lift for a lift coefficient of 1, N, and the same over 2 rho A of the blade's share of the disc
    const double liftPerCl  = 0.5 * airDensity * (((V_tip * V_tip) / 3.0) + (V_tip * u) + (u * u)) * area;
    const double k          = liftPerCl / (2 * airDensity * sweptArea);

    const double vi         = rotorInducedFlowSolver(heli, rotorIndex, blade.index, theta, V_climb, V_fwd, bladeVel, v_75, k, airfoilTable, blade.ground);

    const double aoa        = theta - atan2Deg(V_climb + vi + bladeVel, v_75);
    const auto section      = mathLinearInterp(airfoilTable, aoa);
    const double liftCoef   = section[1];
    const double dragCoef   = section[2];

    const double inflowAngle = atan2Deg(V_climb + vi, v_75);
    const double lift        = liftPerCl * liftCoef;
    const double drag        = liftPerCl * dragCoef;

    //Thrust along the blade's normal, N, and torque about the mast, Nm - both act at the 75% radius point
    const double thrust       = (lift * cosDeg(inflowAngle)) - (drag * sinDeg(inflowAngle));
    //Air up through the main rotor drives the engines' torque less as the collective comes up, as on the simple rotor
    const double upflowScale  = (rotorIndex == 1) ? 1.0 : 1.0 - heli.input.collectiveOutput;
    const double torqueInflow = atan2Deg(std::max(V_climb, 0.0) + (std::min(V_climb, 0.0) * upflowScale) + vi, v_75);
    const double torque       = ((lift * sinDeg(torqueInflow)) + (drag * cosDeg(torqueInflow))) * radius_75 * blade.torqueScale;

    //The aircraft gets the pull at the hinge, along the flapped blade's normal, and the torque's drag at 75% radius. The lift leans
    //with the blade's own motion too: at the hinge, and not in the engines' torque
    const double lean        = lift * (sinDeg(atan2Deg(V_climb + vi + bladeVel, v_75)) - sinDeg(inflowAngle));
    const Vec3 thrustVector  = (blade.up * (thrust + blade.hingePull)) - (blade.travelDir * lean);
    const Vec3 dragVector    = blade.travelDir * -(torque / radius_75);
    utilAddForce(heli, thrustVector, blade.hingePos);
    utilAddForce(heli, dragVector, bladePos);

    heli.rotorState.rotorFlapMoment[rotorIndex][blade.index] = thrust * (radius_75 - blade.hinge);

    //Two rows per blade under its name, as the simple rotor has them
    if (coreSettings().flightLog) {
        const std::string name = std::string((rotorIndex == 1) ? "tail" : "main") + std::to_string(rotorIndex)
            + " blade " + std::to_string(blade.index);
        heli.dbgForces.push_back({name, thrustVector, blade.hingePos - heliCom});
        heli.dbgForces.push_back({name, dragVector, bladePos - heliCom});
    }

    return {thrust, torque};
}

}
