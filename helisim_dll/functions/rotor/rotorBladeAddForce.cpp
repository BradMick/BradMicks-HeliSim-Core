/* ----------------------------------------------------------------------------
Function: rotorBladeAddForce

Description:
    One blade's forces on the aircraft. The blade is hinged, so its lift does not
    lift the hub by its arm: the aircraft gets the pull at the hinge, along the
    flapped blade's normal, and the lift's moment goes to the coning and flapping
    (rotorConeDynamics, rotorFlapDynamics). Its torque's drag acts at 75% radius.
    A fin in a tail rotor's air takes some of its push (rotorFinBlockageSolver).

    They are handed to utilAddForce plain, in newtons. The frame time the SQF
    multiplies each by is put on by rigidBodyUpdate and coreForces.

Parameters:
    heli, rotorIndex, rotor
    blade - The blade [RotorBlade]
    load  - Its thrust and its torque about the mast [BladeLoad]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/util/util.h"

#include <string>

#include "functions/core/core.hpp"
#include "functions/rotor/rotor.hpp"

namespace bmkhs {

void rotorBladeAddForce(Heli& heli, int rotorIndex, const Rotor& rotor, const RotorBlade& blade, const BladeLoad& load) {
    const double radius_75  = rotor.bladeRadius * 0.75;
    const Vec3 bladePos     = blade.hingePos + (blade.dir * (radius_75 - blade.hinge));

    const Vec3 thrustVector = blade.up * ((load.thrust * blade.finBlockage) + blade.hingePull);
    const Vec3 dragVector   = blade.travelDir * -(load.torque / radius_75);
    utilAddForce(heli, thrustVector, blade.hingePos);
    utilAddForce(heli, dragVector, bladePos);

    //Two rows per blade under its name, as the simple rotor has them
    if (coreSettings().keepsForces()) {
        const Vec3 heliCom     = heli.sim.centerOfMass;
        const std::string name = std::string((rotorIndex == 1) ? "tail" : "main") + std::to_string(rotorIndex)
            + " blade " + std::to_string(blade.index);
        heli.dbgForces.push_back({name, thrustVector, blade.hingePos - heliCom});
        heli.dbgForces.push_back({name, dragVector, bladePos - heliCom});
    }
}

}
