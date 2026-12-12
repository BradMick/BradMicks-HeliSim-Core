/* ----------------------------------------------------------------------------
Function: utilAddForce

Description:
    Force at the center of mass, its moment as a torque unless applyTorque is
    false - force and point in model space.

    While Core's rigid body moves the aircraft the forces are gathered for
    rigidBodyUpdate. Otherwise they are kept for the caller, where the SQF
    calls Arma's addForce and addTorque, and coreForces hands them out.

    The force is plain, N. The SQF's is an impulse, the frame time already on
    it; here rigidBodyUpdate and coreForces put the frame time on.

Parameters:
    heli        - The helicopter [Heli]
    force       - The force, model space, N [Vec3]
    point       - Where it acts, model space, m [Vec3]
    applyTorque - Its moment too. Default true [Boolean]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/util/util.h"

#include "functions/core/core.h"

namespace bmkhs {

void utilAddForce(Heli& heli, const Vec3& force, const Vec3& point, bool applyTorque) {
    const Vec3 com = heli.sim.centerOfMass;

    //Core's rigid body moves and turns the aircraft itself from the frame's forces - rigidBodyUpdate
    if (heli.rigidBody.rigidBodyActive) {
        heli.rigidBody.rigidBodyForce = heli.rigidBody.rigidBodyForce + force;
        if (applyTorque) {
            heli.rigidBody.rigidBodyMoment = heli.rigidBody.rigidBodyMoment + vectorCrossProduct(point - com, force);
        }
        return;
    }

    heli.force = heli.force + force;
    if (applyTorque) {
        heli.moment = heli.moment + vectorCrossProduct(point - com, force);
    }
}

}
