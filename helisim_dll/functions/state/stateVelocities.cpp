/* ----------------------------------------------------------------------------
Function: stateVelocities

Description:
    The aircraft's velocities: over the ground and through the air, in model
    and world space, and its rate of turn and its change. All m/s, unrounded -
    a display converts. While Core's rigid body moves the aircraft, its own
    velocity and rates are the ones read.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/util/util.h"

#include <algorithm>

#include "functions/core/core.hpp"

namespace bmkhs {

void stateVelocities(Heli& heli) {
    State& state = heli.state;

    //Wind. Its speed and direction for display are environment's; only the world-space vector is used
    //here, turned into model space for the airspeed.
    const Vec3 velWindWorldSpace = heli.environment.velWindWorldSpace;
    const double hdg = heli.sim.direction;

    const Vec3 velWindModelSpace{
        (velWindWorldSpace.x * cosDeg(hdg)) - (velWindWorldSpace.y * sinDeg(hdg)),
        (velWindWorldSpace.x * sinDeg(hdg)) + (velWindWorldSpace.y * cosDeg(hdg)),
        0.0
    };
    //The gust on that wind, turned the same way. Only the airframe's own velocity carries it: the world
    //velocity, the climb rate and the display copies stay on the steady wind.
    const Vec3 velGustWorldSpace = heli.environment.velGustWorldSpace;
    const Vec3 velGustModelSpace{
        (velGustWorldSpace.x * cosDeg(hdg)) - (velGustWorldSpace.y * sinDeg(hdg)),
        (velGustWorldSpace.x * sinDeg(hdg)) + (velGustWorldSpace.y * cosDeg(hdg)),
        velGustWorldSpace.z
    };

    //Held on its wheels the aircraft is not moving - the sim reports the fall the hold takes back out each frame
    const bool held = heli.suspension.suspHeldPose.has_value();
    const Vec3 still{};
    //Core's own velocity and rates while its rigid body moves the aircraft - the sim's step has been at Core's since
    const bool rigidBody      = heli.rigidBody.rigidBodyActive;
    const Vec3 velWorldEngine = rigidBody ? heli.rigidBody.rigidBodyVel : heli.sim.velocity;
    //vectorWorldToModel - along the aircraft's right, forward and up axes
    const Vec3 right          = vectorCrossProduct(heli.sim.vectorDir, heli.sim.vectorUp);
    const Vec3 velModelEngine = rigidBody
        ? Vec3{vectorDotProduct(velWorldEngine, right), vectorDotProduct(velWorldEngine, heli.sim.vectorDir), vectorDotProduct(velWorldEngine, heli.sim.vectorUp)}
        : heli.sim.velocityModelSpace;
    //Velocity model space
    const Vec3 velModelSpaceNoWind = held ? still : velModelEngine;
    const Vec3 velModelSpace       = (velModelSpaceNoWind - velWindModelSpace) - velGustModelSpace;
    //Ground speed
    const double gndSpeed = vectorMagnitude(Vec3{velModelSpaceNoWind.x, velModelSpaceNoWind.y, 0.0});
    //3D velocity of the aircraft
    const double vel3D = vectorMagnitude(velModelSpace);
    //2D velocity of the aircraft - the pitot reads 0 to 180 kt
    const double vel2D = std::clamp(velModelSpace.y, 0.0, 180.0 * KNOTS_TO_MPS);
    //Velocity world space
    const Vec3 velWorldSpaceNoWind = held ? still : velWorldEngine;
    const Vec3 velWorldSpace       = velWorldSpaceNoWind - velWindWorldSpace;
    //Climb velocity
    const double velClimb = velWorldSpace.z;
    //Angular velocity in model space
    const Vec3 angVelModelSpace = rigidBody ? heli.rigidBody.rigidBodyAngVel
                                : held      ? still
                                :             heli.sim.angularVelocityModelSpace;
    //Smoothed copies for display - the aircraft flies on the values above
    const double deltaTime = state.deltaTime;
    const Vec3 velModelSpaceNoWindFiltered = utilSmooth(state.velModelSpaceNoWindFiltered, velModelSpaceNoWind, deltaTime, VEL_SMOOTH_TIME);
    const Vec3 velWorldSpaceNoWindFiltered = utilSmooth(state.velWorldSpaceNoWindFiltered, velWorldSpaceNoWind, deltaTime, VEL_SMOOTH_TIME);
    //Angular acceleration in model space - the rate's change over the frame
    const Vec3 angAccModelSpace = (deltaTime > 0.0) ? (angVelModelSpace - state.angVelModelSpace) * (1.0 / deltaTime) : Vec3{0.0, 0.0, 0.0};

    state.gndSpeed            = gndSpeed;
    state.vel2D               = vel2D;
    state.vel3D               = vel3D;
    state.velWindModelSpace   = velWindModelSpace;
    state.velModelSpace       = velModelSpace;
    state.velModelSpaceNoWind = velModelSpaceNoWind;
    state.velWorldSpace       = velWorldSpace;
    state.velWorldSpaceNoWind = velWorldSpaceNoWind;
    state.velClimb            = velClimb;
    state.angVelModelSpace    = angVelModelSpace;
    state.angAccModelSpace    = angAccModelSpace;
    state.velModelSpaceNoWindFiltered = velModelSpaceNoWindFiltered;
    state.velWorldSpaceNoWindFiltered = velWorldSpaceNoWindFiltered;
    state.velWorldSpaceFiltered       = velWorldSpaceNoWindFiltered - velWindWorldSpace;
}

}
