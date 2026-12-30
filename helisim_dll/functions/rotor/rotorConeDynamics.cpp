/* ----------------------------------------------------------------------------
Function: rotorConeDynamics

Description:
    The main rotor's coning: how far its blades rise together about their
    hinges. Their average lift lifts them, their weight pulls them down and
    their spin pulls them straight. Stopped, or too slow to be carried, they
    rest on the droop stop; they come off it and stiffen as the rotor speeds up.

    One step a frame, taken at the end of the frame, so a long one cannot
    overshoot. A rising blade loses lift, which is what settles it.

Parameters:
    heli       - The helicopter [Heli]
    rotorIndex - Which rotor [Number]
    rotor      - That rotor [Rotor]
    omega      - rad/s [Number]
    hinge      - The flap hinge's distance from the mast, m [Number]

Returns:
    The cone and its rate [RotorCone]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>

#include "functions/core/core.hpp"
#include "functions/rotor/rotor.hpp"

namespace bmkhs {

RotorCone rotorConeDynamics(Heli& heli, int rotorIndex, const Rotor& rotor, double omega, double hinge) {
    if (rotor.type == TAIL) return {};
    const double deltaTime   = std::max(heli.state.deltaTime, 0.001);

    const double length      = rotor.bladeRadius - hinge;
    const double massMoment  = rotor.bladeMass * length / 2.0;
    const double inertia     = rotor.bladeMass * (length * length) / 3.0;
    const double stiffness   = (inertia + (hinge * massMoment)) * (omega * omega);
    //What a rising blade's lift loses, Nm per rad/s: lift slope 0.1 per deg, at 75% radius
    const double arm         = (rotor.bladeRadius * 0.75) - hinge;
    const double tipVel      = omega * rotor.bladeRadius;
    const double damping     = 0.5 * heli.environment.rho * ((tipVel * tipVel) / 3.0) * rotor.bladeRadius * rotor.bladeChord
                             * 5.73 / std::max(tipVel * 0.75, 1.0) * (arm * arm);

    const double wasCone     = rad(heli.rotorState.rotorCone[rotorIndex]);
    const double wasRate     = heli.rotorState.rotorConeRate[rotorIndex];

    //The blades' lift moments last frame, with what their coning had taken off put back
    double liftMoment = 0.0;
    for (const double moment : heli.rotorState.rotorFlapMoment[rotorIndex]) liftMoment += moment;
    liftMoment = (liftMoment / rotor.numBlades) + (damping * wasRate);

    const double stop = -rad(rotor.droopAngle);
    const double hold = (damping / deltaTime) + stiffness;
    double cone       = (hold > 1.0) ? (((damping / deltaTime) * wasCone) + liftMoment - (massMoment * GRAVITY)) / hold : stop;
    cone              = std::max(cone, stop);
    const double rate = (cone - wasCone) / deltaTime;

    heli.rotorState.rotorCone[rotorIndex]     = deg(cone);
    heli.rotorState.rotorConeRate[rotorIndex] = rate;

    return {deg(cone), rate};
}

}
