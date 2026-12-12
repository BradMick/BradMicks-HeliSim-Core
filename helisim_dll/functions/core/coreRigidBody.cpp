/* ----------------------------------------------------------------------------
Function: coreRigidBody

Description:
    What Core's rigid body wrote to the aircraft this frame, for the caller to
    place it by - the SQF's setVelocityTransformation and setAngularVelocity.
    In Core's world axes; a game's own axes are the entry's (frameFromCore).

    On a frame it wrote nothing the sim's physics moves the aircraft, and the
    frame's forces are coreForces'.

Parameters:
    heli            - The caller's number for the aircraft [Number]
    posASL          - Filled with its getPosASL point, m [3 Numbers]
    velocity        - Filled with its velocity, m/s [3 Numbers]
    vectorDir       - Filled with its forward axis [3 Numbers]
    vectorUp        - Filled with its up axis [3 Numbers]
    angularVelocity - Filled with its angular velocity, rad/s, in Arma's own
                      sense [3 Numbers]

Returns:
    true when it wrote this frame; false, with nothing filled, when not [Bool]
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/core/core.h"

bool coreRigidBody(int heli, double posASL[3], double velocity[3], double vectorDir[3], double vectorUp[3],
    double angularVelocity[3]) {
    const bmkhs::RigidBody& rigidBody = bmkhs::coreHeli(heli).rigidBody;
    if (!rigidBody.rigidBodyWritten) return false;

    const auto fill = [](double out[3], const bmkhs::Vec3& v) {
        out[0] = v.x;
        out[1] = v.y;
        out[2] = v.z;
    };
    fill(posASL, rigidBody.writtenPosASL);
    fill(velocity, rigidBody.rigidBodyVel);
    fill(vectorDir, rigidBody.rigidBodyDir);
    fill(vectorUp, rigidBody.rigidBodyUp);
    fill(angularVelocity, rigidBody.writtenAngularVelocity);
    return true;
}
