/* ----------------------------------------------------------------------------
Function: trimSeedVelocity

Description:
    Gives an aircraft placed running in the air the velocity it starts with, and
    has this frame's flight see it. The accelerations start from it, so the
    change is not read as a g load. The entry writes Sim.velocity to the sim's
    aircraft.

Parameters:
    heli     - The helicopter [Heli]
    velocity - World space, over the ground, m/s [Vec3]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/trim/trim.h"

#include "functions/core/core.h"
#include "functions/core/core.hpp"

namespace bmkhs {

void trimSeedVelocity(Heli& heli, const Vec3& velocity) {
    Sim& sim               = heli.sim;
    sim.velocity           = velocity;
    sim.velocityModelSpace = Vec3{vectorDotProduct(velocity, vectorCrossProduct(sim.vectorDir, sim.vectorUp)),
        vectorDotProduct(velocity, sim.vectorDir), vectorDotProduct(velocity, sim.vectorUp)};
    heli.rigidBody.rigidBodyVel = velocity;
    stateVelocities(heli);

    //The accelerations, at rest from this velocity (stateAccelerations)
    State& state                  = heli.state;
    state.velWorldSpaceNoWind_prev = state.velWorldSpaceNoWind;
    state.bodyAccel                = Vec3{vectorCrossProduct(sim.vectorDir, sim.vectorUp).z, sim.vectorDir.z, sim.vectorUp.z} * GRAVITY;
    state.velX_prev = state.velModelSpaceNoWind.x;
    state.velY_prev = state.velModelSpaceNoWind.y;
    state.velZ_prev = state.velModelSpaceNoWind.z;
    state.accelX    = 0.0;
    state.accelY    = 0.0;
    state.accelZ    = 0.0;
}

}