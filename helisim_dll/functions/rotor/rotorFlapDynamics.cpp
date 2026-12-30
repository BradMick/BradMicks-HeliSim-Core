/* ----------------------------------------------------------------------------
Function: rotorFlapDynamics

Description:
    The main rotor disc's two tilts, solved from the blades' lift about their
    hinges. A blade that gets more lift rises, and is highest a quarter turn
    later. What settles it is its own flapping: rising, it loses lift.

    The spinning blades resist being carried round, so the disc lags the mast
    as the aircraft pitches and rolls. That lag is the rotor's damping.

    A blade's flap angle is cone + cos psi x flapCos + sin psi x flapSin, psi
    its azimuth from the tail along the rotation. One step a frame, taken at the
    end of the frame, so a long one cannot overshoot.

Parameters:
    heli       - The helicopter [Heli]
    rotorIndex - Which rotor [Number]
    rotor      - That rotor [Rotor]
    omega      - rad/s [Number]
    hinge      - The flap hinge's distance from the mast, m [Number]
    onStop     - The blades are on their droop stop [Boolean]
    rVec, fVec - The hub's right and forward, model space [Vec3]

Returns:
    The disc's tilt [RotorFlapping]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>

#include "functions/rotor/rotor.hpp"

namespace bmkhs {

RotorFlapping rotorFlapDynamics(Heli& heli, int rotorIndex, const Rotor& rotor, double omega, double hinge, bool onStop,
    const Vec3& rVec, const Vec3& fVec) {
    if (rotor.type == TAIL) return {};
    const double deltaTime = std::max(heli.state.deltaTime, 0.001);
    std::array<double, 4>& flap = heli.rotorState.rotorFlap[rotorIndex];

    //On the stop, or not turning: the blades cannot flap
    if (onStop || omega < 1.0) {
        flap = {};
        return {};
    }

    const double length     = rotor.bladeRadius - hinge;
    const double massMoment = rotor.bladeMass * length / 2.0;
    const double inertia    = rotor.bladeMass * (length * length) / 3.0;
    //The hinge's distance from the mast makes the disc stiff to tilt, Nm per rad
    const double stiffness  = hinge * massMoment * (omega * omega);
    //What a rising blade's lift loses, Nm per rad/s: lift slope 0.1 per deg, at 75% radius
    const double arm        = (rotor.bladeRadius * 0.75) - hinge;
    const double tipVel     = omega * rotor.bladeRadius;
    const double damping    = 0.5 * heli.environment.rho * ((tipVel * tipVel) / 3.0) * rotor.bladeRadius * rotor.bladeChord
                            * 5.73 / (tipVel * 0.75) * (arm * arm);

    const auto [wasCos, wasSin, wasCosRate, wasSinRate] = flap;

    //The blades' lift moments last frame, fore and aft and side to side, with what their flapping had taken off put back
    double momentCos = 0.0;
    double momentSin = 0.0;
    const std::vector<double>& moments  = heli.rotorState.rotorFlapMoment[rotorIndex];
    const std::vector<double>& azimuths = heli.rotorState.rotorBladeAzimuth[rotorIndex];
    for (std::size_t i = 0; i < moments.size(); ++i) {
        momentCos += moments[i] * cosDeg(azimuths[i]);
        momentSin += moments[i] * sinDeg(azimuths[i]);
    }
    momentCos = (momentCos * 2.0 / rotor.numBlades) + (damping * (wasCosRate + (omega * wasSin)));
    momentSin = (momentSin * 2.0 / rotor.numBlades) + (damping * (wasSinRate - (omega * wasCos)));

    //The spinning blades carried round by the aircraft's turning, 1/s2. The rates are left-handed
    const Vec3& angVel   = heli.state.angVelModelSpace;
    const double turnCos = 2.0 * omega * vectorDotProduct(angVel, fVec) * ((rotor.dir == CW) ? 1.0 : -1.0);
    const double turnSin = 2.0 * omega * vectorDotProduct(angVel, rVec);
    momentCos += (inertia + (hinge * massMoment)) * turnCos;
    momentSin += (inertia + (hinge * massMoment)) * turnSin;

    //damping x cosRate + spin x sinRate + stiffness x cos + damping x omega x sin = momentCos, and
    //damping x sinRate - spin x cosRate + stiffness x sin - damping x omega x cos = momentSin, at the end of the frame
    const double spin    = 2.0 * inertia * omega;
    const double a       = damping + (stiffness * deltaTime);
    const double b       = spin + (damping * omega * deltaTime);
    const double restCos = momentCos - (stiffness * wasCos) - (damping * omega * wasSin);
    const double restSin = momentSin - (stiffness * wasSin) + (damping * omega * wasCos);
    const double det     = (a * a) + (b * b);
    const double cosRate = ((a * restCos) - (b * restSin)) / det;
    const double sinRate = ((a * restSin) + (b * restCos)) / det;
    const double flapCos = wasCos + (cosRate * deltaTime);
    const double flapSin = wasSin + (sinRate * deltaTime);

    //The pull at the hinge is the lift less what moves the blade itself
    const double hingeMass = massMoment + (hinge * rotor.bladeMass);
    const double pullCos   = (hingeMass * turnCos) - (massMoment * ((2.0 * omega * sinRate) - (omega * omega * flapCos)));
    const double pullSin   = (hingeMass * turnSin) + (massMoment * ((2.0 * omega * cosRate) + (omega * omega * flapSin)));

    flap = {flapCos, flapSin, cosRate, sinRate};
    return {deg(flapCos), deg(flapSin), cosRate, sinRate, pullCos, pullSin};
}

}
