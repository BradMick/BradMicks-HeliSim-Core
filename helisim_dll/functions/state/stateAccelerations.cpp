/* ----------------------------------------------------------------------------
Function: stateAccelerations

Description:
    The aircraft's accelerations, from how its velocities changed over the
    frame: in world space, along each model axis, what the slip ball feels,
    and the load factor at the centre of mass.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/util/util.h"

#include "functions/core/core.hpp"

namespace bmkhs {

void stateAccelerations(Heli& heli) {
    State& state = heli.state;

    const double deltaTime = state.deltaTime;
    if (deltaTime < 0.0001) return;

    const Vec3 worldVel   = state.velWorldSpaceNoWind;
    const Vec3 worldAccel = (worldVel - state.velWorldSpaceNoWind_prev) * (1.0 / deltaTime);

    state.worldAccel = worldAccel;
    state.velWorldSpaceNoWind_prev = worldVel;

    //X Axis Acceleration
    const double velX = state.velModelSpaceNoWind.x;
    state.accelX    = utilSmooth(state.accelX, (velX - state.velX_prev) / deltaTime, deltaTime, ACCEL_SMOOTH_TIME);
    state.velX_prev = velX;

    //Y Axis Acceleration
    const double velY = state.velModelSpaceNoWind.y;
    state.accelY    = utilSmooth(state.accelY, (velY - state.velY_prev) / deltaTime, deltaTime, ACCEL_SMOOTH_TIME);
    state.velY_prev = velY;

    //Z Axis Acceleration
    const double velZ = state.velModelSpaceNoWind.z;
    state.accelZ    = utilSmooth(state.accelZ, (velZ - state.velZ_prev) / deltaTime, deltaTime, ACCEL_SMOOTH_TIME);
    state.velZ_prev = velZ;

    //The specific force along the aircraft's own axes, then smoothed. Smoothed in the world's and read in these, gravity
    //leaked into the ball as the aircraft rolled
    const Vec3 aWorld = worldAccel + Vec3{0.0, 0.0, GRAVITY};
    const Vec3 dirB   = heli.sim.vectorDir;
    const Vec3 upB    = heli.sim.vectorUp;
    const Vec3 rightB = vectorCrossProduct(dirB, upB);

    const Vec3 bodyAccel = utilSmooth(state.bodyAccel, Vec3{
        vectorDotProduct(aWorld, rightB),
        vectorDotProduct(aWorld, dirB),
        vectorDotProduct(aWorld, upB)
    }, deltaTime, ACCEL_SMOOTH_TIME);
    state.bodyAccel = bodyAccel;
    //Load factor at the CoM, g
    state.loadFactor = bodyAccel * (1.0 / GRAVITY);
}

}
