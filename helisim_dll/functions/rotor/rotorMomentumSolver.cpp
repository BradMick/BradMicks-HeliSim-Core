/* ----------------------------------------------------------------------------
Function: rotorMomentumSolver

Description:
    What a blade's own momentum adds to its torque about the mast. A blade that
    moves away from flat turns nearer the mast and pushes the rotor round; one
    that moves back to flat holds it back:
        N = -2 B flapRate (omega * flapAngle + the aircraft's turning along the blade)
    The first part is Bramwell's Helicopter Dynamics, section 1.3, p. 8. The
    second is from the same equations with the hub turning. He leaves it out as
    small; it is not when the aircraft rolls or pitches fast.

    The mean of it round the disc, the same for every blade: a tilted disc held
    steady gives no torque, and no force across the mast.

Parameters:
    heli       - The helicopter [Heli]
    rotor      - The rotor [Rotor]
    omega      - rad/s [Number]
    hinge      - The flap hinge's distance from the mast, m [Number]
    cone       - Its coning [RotorCone]
    flap       - Its disc's tilt [RotorFlapping]
    rVec, fVec - The hub's right and forward, model space [Vec3]

Returns:
    Each blade's, Nm, + against the rotation [Number]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include "functions/rotor/rotor.hpp"

namespace bmkhs {

double rotorMomentumSolver(const Heli& heli, const Rotor& rotor, double omega, double hinge, const RotorCone& cone,
    const RotorFlapping& flap, const Vec3& rVec, const Vec3& fVec) {
    if (rotor.type == TAIL) return 0.0;

    const double length    = rotor.bladeLength - hinge;
    const double inertia   = rotor.bladeMass * length * ((length / 3.0) + (hinge / 2.0));
    const double tiltCos   = rad(flap.flapCos);
    const double tiltSin   = rad(flap.flapSin);
    //The aircraft's turning about the hub's right and forward, rad/s. The rates are left-handed
    const Vec3& angVel     = heli.state.angVelModelSpace;
    const double turnRight = -vectorDotProduct(angVel, rVec);
    const double turnFwd   = vectorDotProduct(angVel, fVec) * ((rotor.dir == CW) ? 1.0 : -1.0);

    const double flapping  = omega * ((2.0 * rad(cone.angle) * cone.rate) + (tiltCos * flap.cosRate) + (tiltSin * flap.sinRate));
    const double turning   = (turnRight * ((omega * tiltCos) - flap.sinRate)) + (turnFwd * ((omega * tiltSin) + flap.cosRate));
    return inertia * (turning - flapping);
}

}
