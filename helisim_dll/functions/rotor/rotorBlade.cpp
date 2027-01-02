/* ----------------------------------------------------------------------------
Function: rotorBlade

Description:
    One blade, the container of its elements: where it is and how it moves, what
    its elements make together, then its torque and the forces on the aircraft.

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

#include <cmath>

#include "functions/core/core.hpp"
#include "functions/rotor/rotor.hpp"

namespace bmkhs {

BladeLoad rotorBlade(Heli& heli, int rotorIndex, const Rotor& rotor, const Airfoil& airfoil, const RotorBlade& flapped,
    const Vec3& uVec, double omega, const RotorFeather& feather) {
    RotorBlade blade        = flapped;

    //Blade pitch at the mast, each element's twist to come. A blade is highest a quarter turn after its lift, so the cyclic goes in a quarter
    //turn before: forward stick lowers the nose of the disc from the sides, left stick its left from the nose and tail
    const double theta      = rotor.bladeRootAngle + feather.coll
                            - (feather.pitch * sinDeg(blade.psi))
                            + (feather.roll  * cosDeg(blade.psi));

    //The disc's velocity through the air, along the mast and across it, the same for every blade
    const Vec3 velModel     = heli.state.velModelSpace;
    BladeAir air;
    air.climb    = vectorDotProduct(velModel, uVec);
    air.forward  = vectorMagnitude(velModel - (uVec * air.climb));
    //This blade's share of the forward speed, m/s: more air over it advancing, less retreating
    air.along    = vectorDotProduct(velModel, blade.travelDir);
    air.tipSpeed = omega * rotor.bladeRadius;
    air.sound    = std::sqrt(HEAT_RATIO_AIR * GAS_CONSTANT_DRY_AIR * (heli.environment.fat + DEG_C_TO_KELVIN));

    //The blade's own, m/s, + up: its flapping, the forward speed meeting it at its flap angle, and the aircraft's turning.
    //The rates are left-handed
    const Vec3& angVel      = heli.state.angVelModelSpace;
    blade.riseAtHinge       = (vectorDotProduct(velModel, blade.up) - air.climb)
                            - vectorDotProduct(vectorCrossProduct(angVel, blade.hingePos - heli.sim.centerOfMass), blade.up);
    blade.risePerM          = blade.flapRate - vectorDotProduct(vectorCrossProduct(angVel, blade.dir), blade.up);

    //How fast all of it changes as the blade goes round, for the dynamic stall
    const double out        = vectorDotProduct(velModel, blade.dir);
    blade.outward           = out;
    blade.pitchRate         = -omega * rad((feather.pitch * cosDeg(blade.psi)) + (feather.roll * sinDeg(blade.psi)));
    blade.alongRate         = -omega * out;
    blade.riseRate          = -((omega * air.along * blade.flapAngle) + (out * blade.flapRate));
    blade.risePerMRate      = blade.flapAccel - (omega * vectorDotProduct(vectorCrossProduct(angVel, blade.travelDir), blade.up));

    BladeLoad load = rotorBladeElementGroup(heli, rotorIndex, rotor, airfoil, blade, air, omega, theta);
    //The air's torque, then the blade's own momentum. The pack's correction is on both: what the air puts into a blade's flapping, its
    //momentum gives back
    load.torque    = (load.torque + blade.momentum) * blade.torqueScale;
    heli.rotorState.rotorFlapMoment[rotorIndex][blade.index] = load.flapMoment;

    rotorBladeAddForce(heli, rotorIndex, rotor, blade, load);
    return load;
}

}
