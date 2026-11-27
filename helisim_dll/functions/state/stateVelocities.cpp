/* ----------------------------------------------------------------------------
Function: stateVelocities

Description:
    The aircraft's velocities: over the ground and through the air, in model
    and world space, and its rate of turn. All m/s, unrounded - a display
    converts.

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
    //Velocity model space
    const Vec3 velModelSpaceNoWind = held ? still : heli.sim.velocityModelSpace;
    const Vec3 velModelSpace       = (velModelSpaceNoWind - velWindModelSpace) - velGustModelSpace;
    //Ground speed
    const double gndSpeed = vectorMagnitude(Vec3{velModelSpaceNoWind.x, velModelSpaceNoWind.y, 0.0});
    //3D velocity of the aircraft
    const double vel3D = vectorMagnitude(velModelSpace);
    //2D velocity of the aircraft - the pitot reads 0 to 180 kt
    const double vel2D = std::clamp(velModelSpace.y, 0.0, 180.0 * KNOTS_TO_MPS);
    //Velocity world space
    const Vec3 velWorldSpaceNoWind = held ? still : heli.sim.velocity;
    const Vec3 velWorldSpace       = velWorldSpaceNoWind - velWindWorldSpace;
    //Climb velocity
    const double velClimb = velWorldSpace.z;
    //Angular velocity in model space
    const Vec3 angVelModelSpace = held ? still : heli.sim.angularVelocityModelSpace;
    //Smoothed copies for display - the aircraft flies on the values above
    const double deltaTime = state.deltaTime;
    const Vec3 velModelSpaceNoWindFiltered = utilSmooth(state.velModelSpaceNoWindFiltered, velModelSpaceNoWind, deltaTime, VEL_SMOOTH_TIME);
    const Vec3 velWorldSpaceNoWindFiltered = utilSmooth(state.velWorldSpaceNoWindFiltered, velWorldSpaceNoWind, deltaTime, VEL_SMOOTH_TIME);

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
    state.velModelSpaceNoWindFiltered = velModelSpaceNoWindFiltered;
    state.velWorldSpaceNoWindFiltered = velWorldSpaceNoWindFiltered;
    state.velWorldSpaceFiltered       = velWorldSpaceNoWindFiltered - velWindWorldSpace;
}

}
