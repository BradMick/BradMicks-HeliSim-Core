/* ----------------------------------------------------------------------------
Function: rigidBodyUpdate

Description:
    Core's rigid body - the six degrees of freedom of the airframe, integrated
    by Core (Padfield, Helicopter Flight Dynamics, Eqs. 3.1-3.6 and 3A.42).

    In flight, with useCoreRigidBody, every force of the frame is gathered by
    utilAddForce instead of being handed to the sim. Here:
      velocity  - the force equations: the forces over the mass, plus gravity
      rates     - the moment equations: the moments through the whole inertia
                  tensor, with the gyroscopic coupling between the axes
      attitude  - turned by the rates
      position  - moved on by the velocity; the model center, which the gear
                  animation does not move
    and the four are written to the aircraft - kept for coreRigidBody to hand
    out, as the DLL calls no sim.

    On Core's wheels it has the aircraft on the ground too: the struts and
    grip are forces of the frame like any other. The sim's physics has it
    while it is held on its wheels, on the ground without wheels, and for
    RIGID_BODY_CONTACT_TIME after touching anything but the ground under its
    own wheels: collisions are the sim's.

    Limits keep it sane: each body rate inside RIGID_BODY_RATE_MAX_PITCH /
    _ROLL / _YAW, the speed inside RIGID_BODY_SPEED_MAX, and a frame whose
    result is not a number is thrown away and the aircraft handed to the sim.

    Called once a frame, after every force of the frame. The forces are plain,
    so the frame time goes on here, where the SQF's are impulses already.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>
#include <cstdio>

#include "functions/core/core.hpp"

namespace bmkhs {

void rigidBodyUpdate(Heli& heli) {
    RigidBody& rigidBody = heli.rigidBody;
    const Sim& sim = heli.sim;
    const double missionTime = coreMission().missionTime;

    //EpeContactStart - when it last touched something. A touch with what Core's wheels stand on is not one, and only the
    //sim knows what that is: the entry leaves it out (Arma's fn_rigidBodyContact)
    if (sim.epeContactStart) rigidBody.rigidBodyContactTime = missionTime;

    //Nothing written until this frame writes it
    rigidBody.rigidBodyWritten = false;

    //The sim's while held on its wheels, on the ground without wheels, and for RIGID_BODY_CONTACT_TIME after a contact
    const bool active = heli.useCoreRigidBody
                     && !heli.suspension.suspHeldPose.has_value()
                     && (heli.suspension.numWheels > 0 || !stateOnGround(heli))
                     && (missionTime - rigidBody.rigidBodyContactTime) > RIGID_BODY_CONTACT_TIME;
    if (!active) {
        rigidBody.rigidBodyActive = false;
        return;
    }

    //Taken over this frame, from the aircraft as the sim has it - this frame's forces went to the sim
    if (!rigidBody.rigidBodyActive) {
        rigidBody.rigidBodyActive = true;
        rigidBody.rigidBodyForce  = Vec3{};
        rigidBody.rigidBodyMoment = Vec3{};
        rigidBody.rigidBodyPos    = sim.posWorld;
        rigidBody.rigidBodyVel    = sim.velocity;
        rigidBody.rigidBodyDir    = sim.vectorDir;
        rigidBody.rigidBodyUp     = sim.vectorUp;
        rigidBody.rigidBodyAngVel = sim.angularVelocityModelSpace;
        return;
    }

    const double deltaTime     = heli.state.deltaTime;

    //Put somewhere else since Core's last frame - by Zeus, a script - further than its own travel accounts for: it goes on
    //from where it was put, at the speed it had, or stopped if that was under RIGID_BODY_MOVED_SPEED. In a frame's later
    //steps the sim's aircraft is where Core has it.
    const double frame  = deltaTime * heli.state.frameSteps;
    const double away   = vectorMagnitude(sim.posWorld - rigidBody.rigidBodyPos);
    const double turned = acosDeg(std::clamp(vectorDotProduct(sim.vectorDir, rigidBody.rigidBodyDir), -1.0, 1.0));
    const double had    = vectorMagnitude(rigidBody.rigidBodyVel);
    const double spin   = deg(vectorMagnitude(rigidBody.rigidBodyAngVel));
    if (away > RIGID_BODY_MOVED_DIST + 2.0 * had * frame || turned > RIGID_BODY_MOVED_DEG + 2.0 * spin * frame) {
        if (missionTime - rigidBody.rigidBodyMovedLogged >= 1.0) {
            char line[200];
            std::snprintf(line, sizeof(line), "[BMKHS] MOVED: something else put the aircraft %.1f m and %.0f deg from where Core had it, at %.1f m/s", away, turned, had);
            diagLog(heli, line);
        }
        rigidBody.rigidBodyMovedLogged = missionTime;
        rigidBody.rigidBodyPos = sim.posWorld;
        rigidBody.rigidBodyDir = sim.vectorDir;
        rigidBody.rigidBodyUp  = sim.vectorUp;
        if (had < RIGID_BODY_MOVED_SPEED) {
            rigidBody.rigidBodyVel    = Vec3{};
            rigidBody.rigidBodyAngVel = Vec3{};
        }
    }

    //The frame's own. The idle gate skips the mass, so an aircraft nobody has boarded has the sim's.
    const double mass          = (heli.mass.gwt > 0.0) ? heli.mass.gwt : sim.mass;
    const Vec3 forceImpulse    = rigidBody.rigidBodyForce * deltaTime;
    const Vec3 momentImpulse   = rigidBody.rigidBodyMoment * deltaTime;
    rigidBody.rigidBodyForce   = Vec3{};
    rigidBody.rigidBodyMoment  = Vec3{};

    Vec3 dir         = rigidBody.rigidBodyDir;
    Vec3 up          = rigidBody.rigidBodyUp;
    const Vec3 right = vectorCrossProduct(dir, up);

    //Force equations (3.1-3.3), in earth axes: the forces over the mass, and gravity
    const Vec3 forceWorld = ((right * forceImpulse.x) + (dir * forceImpulse.y)) + (up * forceImpulse.z);
    Vec3 vel = (rigidBody.rigidBodyVel + (forceWorld * (1.0 / mass))) + Vec3{0.0, 0.0, -GRAVITY * deltaTime};
    //Limit: past RIGID_BODY_SPEED_MAX the velocity is scaled back to it, its direction kept
    const double speed = vectorMagnitude(vel);
    if (speed > RIGID_BODY_SPEED_MAX) vel = vel * (RIGID_BODY_SPEED_MAX / speed);

    //Moment equations (3.4-3.6), model space, right-handed: tensor x rate change = moment - rate x (tensor x rate).
    //Arma's rates are left-handed, so they are turned about going in and coming out.
    const Matrix3& tensor  = rigidBody.inertiaTensor;
    const Matrix3& inverse = rigidBody.inertiaTensorInverse;
    Vec3 rate              = rigidBody.rigidBodyAngVel * -1.0;
    const Vec3 angMom      = tensor * rate;
    const Vec3 turning     = momentImpulse - (vectorCrossProduct(rate, angMom) * deltaTime);
    rate                   = rate + (inverse * turning);
    //Limits: each rate is held inside its maximum - {pitch, roll, yaw}
    rate = Vec3{
        std::min(std::max(rate.x, -rad(RIGID_BODY_RATE_MAX_PITCH)), rad(RIGID_BODY_RATE_MAX_PITCH)),
        std::min(std::max(rate.y, -rad(RIGID_BODY_RATE_MAX_ROLL)),  rad(RIGID_BODY_RATE_MAX_ROLL)),
        std::min(std::max(rate.z, -rad(RIGID_BODY_RATE_MAX_YAW)),   rad(RIGID_BODY_RATE_MAX_YAW))
    };
    const Vec3 angVel = rate * -1.0;

    //Attitude (3A.42, as a turn of the body axes): turned by the rates over the frame, world space
    const Vec3 rateWorld = ((right * rate.x) + (dir * rate.y)) + (up * rate.z);
    const Vec3 turn      = rateWorld * deltaTime;
    dir                  = vectorNormalized(dir + vectorCrossProduct(turn, dir));
    up                   = up + vectorCrossProduct(turn, up);
    up                   = vectorNormalized(up - (dir * vectorDotProduct(up, dir)));

    //Position: moved on by the velocity
    const Vec3 pos = rigidBody.rigidBodyPos + (vel * deltaTime);

    //Not a number anywhere: the frame is thrown away and the sim has the aircraft, as after a contact
    if (mathIsInf(vectorDotProduct(vel, vel) + vectorDotProduct(rate, rate) + vectorDotProduct(dir, dir)
                  + vectorDotProduct(up, up) + vectorDotProduct(pos, pos))) {
        rigidBody.rigidBodyActive      = false;
        rigidBody.rigidBodyContactTime = missionTime;
        diagLog(heli, "[BMKHS] RIGID BODY: a value was not a number - frame discarded, the aircraft handed to the sim");
        return;
    }

    rigidBody.rigidBodyPos    = pos;
    rigidBody.rigidBodyVel    = vel;
    rigidBody.rigidBodyDir    = dir;
    rigidBody.rigidBodyUp     = up;
    rigidBody.rigidBodyAngVel = angVel;

    //Arma places the aircraft by its getPosASL point, which rides on the gear animation: Core's model center is
    //written as that point, its offset carried in model space and turned with the new attitude.
    //vectorWorldToModel - along the aircraft's right, forward and up axes.
    const Vec3 offsetWorld = sim.posASL - sim.posWorld;
    const Vec3 simRight    = vectorCrossProduct(sim.vectorDir, sim.vectorUp);
    const Vec3 offset{vectorDotProduct(offsetWorld, simRight), vectorDotProduct(offsetWorld, sim.vectorDir), vectorDotProduct(offsetWorld, sim.vectorUp)};
    const Vec3 posASL      = pos + (((vectorCrossProduct(dir, up) * offset.x) + (dir * offset.y)) + (up * offset.z));

    //Written to the aircraft: position, velocity and attitude in one write, and the rates - in world space, Arma's sense
    rigidBody.rigidBodyWritten       = true;
    rigidBody.writtenPosASL          = posASL;
    rigidBody.writtenAngularVelocity = rateWorld * -1.0;
}

}
