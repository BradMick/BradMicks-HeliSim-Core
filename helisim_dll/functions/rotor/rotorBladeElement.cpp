/* ----------------------------------------------------------------------------
Function: rotorBladeElement

Description:
    One blade element, worked where its lift acts: its pitch, the air it meets,
    its induced velocity, lift and drag, and from them its thrust and torque.
    The maths is fn_exampleRotor's, vetted against the author's spreadsheet.

Parameters:
    heli, rotor, airfoil
    blade       - The blade it is of [RotorBlade]
    element     - The element: its radius, chord, twist and span [BladeElement]
    air         - The air the disc meets [BladeAir]
    omega       - rad/s [Number]
    theta       - Blade pitch at the mast, deg [Number]
    inducedFlow - Its induced flow, last frame's, m/s. Set to this one's [Number]

Returns:
    Its thrust, torque, moment about the blade's hinge and what a degree more collective adds [BladeLoad]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>
#include <cmath>
#include <numbers>

#include "functions/rotor/rotor.hpp"

namespace bmkhs {

BladeLoad rotorBladeElement(const Heli& heli, const Rotor& rotor, const Airfoil& airfoil, const RotorBlade& blade,
    const BladeElement& element, const BladeAir& air, double omega, double theta, double& inducedFlow) {
    const double airDensity = heli.environment.rho;
    const double arm        = element.radius - blade.hinge;
    const double V_climb    = air.climb;
    const double V_tip      = air.tipSpeed;
    const double u          = air.along;

    const double pitch      = theta + element.twist;
    //The air's speed along its travel, m/s. Inboard on the retreating side it comes from behind
    const double v          = (omega * element.radius) + u;
    const double mach       = std::abs(v) / air.sound;
    //Its own, m/s, + up
    const double bladeVel   = blade.riseAtHinge + (blade.risePerM * arm);

    const double area       = rotor.bladeRadius * element.chord;
    const double sweptArea  = ((std::numbers::pi * (rotor.bladeRadius * rotor.bladeRadius)) / rotor.numBlades) * element.spanSquared;

    //Its lift for a lift coefficient of 1, N, and the same over 2 rho A of its share of the disc
    const double liftPerCl  = 0.5 * airDensity * ((((V_tip * V_tip) / 3.0) * element.spanCubed) + ((V_tip * u) * element.spanSquared)
                            + ((u * u) * element.span)) * area;
    const double k          = liftPerCl / (2 * airDensity * sweptArea);

    //How far its stall lags its angle, deg, at last frame's induced flow. None with the air from behind
    double lag = 0.0;
    if (v > 0.0) {
        const double through = V_climb + (blade.ground * inducedFlow) + bladeVel;
        const double rate    = blade.pitchRate - ((((blade.riseRate + (blade.risePerMRate * arm)) * v) - (through * blade.alongRate)) / ((v * v) + (through * through)));
        lag = rotorDynamicStallSolver(pitch - atan2Deg(through, v) - airfoil.zeroLift, rate, element.chord, v, mach);
    }
    //The air across it over all of it in its plane: the rest runs out along the blade
    const double cosYaw     = std::max(std::abs(v) / std::max(std::hypot(v, blade.outward), 1.0e-6), YAWED_COS_MIN);
    const auto [vi, coefs]  = rotorInducedFlowSolver(inducedFlow, pitch, V_climb, air.forward, bladeVel, v, k, airfoil, mach, blade.ground, lag, cosYaw);

    //All the air it meets: the disc's climb, the induced flow and its own motion
    const double airAngle    = atan2Deg(V_climb + vi + bladeVel, v);

    const double inflowAngle = atan2Deg(V_climb + vi, v);
    const double lift        = liftPerCl * coefs.lift * blade.liftScale;
    const double drag        = liftPerCl * coefs.drag;

    BladeLoad load;
    //Thrust along the blade's normal, N, and torque about the mast, Nm
    load.thrust     = (lift * cosDeg(inflowAngle)) - (drag * sinDeg(inflowAngle));
    //The lift leaned by all that air, and the drag (Padfield, Helicopter Flight Dynamics, eqs 3.25 and 3.111)
    load.torque     = ((lift * sinDeg(airAngle)) + (drag * cosDeg(airAngle))) * element.radius;
    load.flapMoment = load.thrust * arm;

    //The solver's own equation and the thrust's, each by the blade's pitch. The proportional collective flies by it
    if (blade.linked) {
        const double liftSlope = coefs.liftSlope;
        const double dragSlope = coefs.dragSlope;
        const double upSlope   = (v < 0.0) ? -liftSlope : liftSlope;
        const double through   = V_climb + vi;
        const double wake      = std::max(std::sqrt((air.forward * air.forward) + (through * through)), 1.0);
        const double met       = through + bladeVel;
        const double airPerMps = deg(v / ((v * v) + (met * met)));
        const double flowPer   = blade.ground * k * upSlope / (wake + (vi * through / wake) + (k * upSlope * blade.ground * airPerMps));
        const double aoaPer    = 1.0 - (airPerMps * flowPer);
        const double perDeg    = liftPerCl * ((((liftSlope * cosDeg(inflowAngle)) - (dragSlope * sinDeg(inflowAngle))) * aoaPer)
                               - (((coefs.lift * sinDeg(inflowAngle)) + (coefs.drag * cosDeg(inflowAngle))) * flowPer * v / ((v * v) + (through * through))));
        load.thrustPerDeg      = perDeg * blade.liftScale;
    }
    return load;
}

}
