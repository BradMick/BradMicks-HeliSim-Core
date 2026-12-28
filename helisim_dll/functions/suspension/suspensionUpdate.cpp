/* ----------------------------------------------------------------------------
Function: suspensionUpdate

Description:
    Runs the wheels each frame. Forces only; the pose is held only while the
    aircraft is not free to move - loading in, under time acceleration, idle with
    nobody aboard, or asleep on all wheels with the brake on and the collective
    down. While Core's rigid body has the aircraft, the wheels work from its
    velocity and rates.

    A hold is suspWritten or suspStop, for the entry to write to the aircraft.
    rigidBodyUpdate, which runs next, lets go of a held aircraft.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/damage/damage.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "functions/core/core.hpp"
#include "functions/suspension/suspension.hpp"

namespace bmkhs {

void suspensionUpdate(Heli& heli) {
    Suspension& suspension = heli.suspension;
    const Sim& sim         = heli.sim;
    const double missionTime = coreMission().missionTime;

    suspension.suspWritten = false;
    suspension.suspStop    = false;

    std::vector<Wheel>& wheels = suspension.wheels;
    if (wheels.empty()) return;

    //Each castoring wheel's pin, ahead of every exit, so a parked aircraft's is current: locked and near centre
    for (std::size_t i = 0; i < wheels.size(); ++i) {
        suspension.wheelCastorPinned[i] = wheels[i].castors && !wheels[i].lockControl.empty()
            && varTrue(heli, "bmkhs_" + wheels[i].lockControl + "On")
            && std::abs(suspension.wheelCastorAngle[i]) <= suspension.castorPinAngle;
    }

    //0.0 until the frame clock has run once; the strut and grip divide by it
    const double deltaTime = heli.state.deltaTime;
    if (deltaTime <= 0.0) return;

    suspensionPlaced(heli);

    std::vector<double>& compressed = suspension.wheelCompression;
    const bool isHeld    = suspension.suspHeldPose.has_value();
    const bool timeAccel = sim.timeAccelerated;
    //The main conditions of the idle gate: nobody aboard and nothing turning
    const bool idle = !sim.crewHasPlayer
        && std::all_of(heli.engineRuntime.begin(), heli.engineRuntime.end(), [](const EngineRuntime& e) { return e.engState == EngState::off; })
        && heli.state.rtrRpm <= 0.01;
    //The frame's own. The idle gate skips the mass, so an aircraft nobody has boarded has the sim's.
    const double mass   = (heli.mass.gwt > 0.0) ? heli.mass.gwt : sim.mass;
    const bool brake    = !suspension.brakeControl.empty() && varTrue(heli, "bmkhs_" + suspension.brakeControl + "On");
    const bool collDown = heli.input.collectiveOutput <= SUSP_SLEEP_COLLECTIVE;
    //Less the frame of free fall a held aircraft gets
    const bool moved = vectorMagnitude(sim.velocity + Vec3{0.0, 0.0, GRAVITY * deltaTime}) > SUSP_WAKE_SPEED
        || std::abs(mass - suspension.suspSleepMass) > SUSP_WAKE_MASS_FRAC * mass;

    //Loading: waiting out the long frames of a mission starting up
    double& steady = suspension.suspLoadSteady;
    if (steady >= 0.0) {
        steady = (deltaTime < SUSP_LOAD_LONG_FRAME) ? steady + deltaTime : 0.0;
        if (steady >= SUSP_LOAD_STEADY_TIME || missionTime > suspension.suspLoadUntil) steady = -1.0;
    }

    //Put somewhere else - by Zeus or a script - further than a frame's fall accounts for: let go, to settle where it is
    const bool carried = isHeld
        && (vectorMagnitude(sim.posWorld - suspension.suspHeldPose->posWorld) > SUSP_MOVED_DIST + GRAVITY * deltaTime * deltaTime
            || vectorDotProduct(sim.vectorDir, suspension.suspHeldPose->vectorDir) < cosDeg(SUSP_MOVED_DEG));
    if (isHeld && !carried && (timeAccel || idle || steady >= 0.0 || (brake && collDown && !moved))) {
        //The velocities the sim's physics gave it since the last hold - what is pushing on a held aircraft
        if (coreSettings().flightLog && missionTime - suspension.suspHeldLogged >= 1.0) {
            suspension.suspHeldLogged = missionTime;
            const auto truth = [](bool value) { return value ? "true" : "false"; };
            char line[400];
            std::snprintf(line, sizeof(line), "SUSP,HELD,%.2f,coll=%.3f,brake=%s,idle=%s,steady=%.2f,accel=%s,moved=%s,vel=%.3f|%.3f|%.3f,"
                "angVel=%.2f|%.2f|%.2f,dt=%.3f,armaEng=%s,rtrDmg=%.2f", missionTime, heli.input.collectiveOutput, truth(brake), truth(idle),
                steady, truth(timeAccel), truth(moved), sim.velocity.x, sim.velocity.y, sim.velocity.z, deg(sim.angularVelocityModelSpace.x),
                deg(sim.angularVelocityModelSpace.y), deg(sim.angularVelocityModelSpace.z), deltaTime, truth(sim.isEngineOn), damageGet(heli, "mainRotor"));
            diagLog(heli, line);
        }
        suspension.suspWritten = true;
        return;
    }
    //Waking: no compression to difference against, so the wheels take their first-contact rate
    if (isHeld) {
        std::fill(compressed.begin(), compressed.end(), -1.0);
        suspension.suspHeldPose.reset();
        suspension.suspRestTime = 0.0;
    }

    //Core's velocity and rates while its rigid body has the aircraft
    const bool rigidBody   = heli.rigidBody.rigidBodyActive;
    const Vec3 velWorld    = rigidBody ? heli.rigidBody.rigidBodyVel : sim.velocity;
    const Vec3 angVelModel = rigidBody ? heli.rigidBody.rigidBodyAngVel : sim.angularVelocityModelSpace;

    const auto down    = [](double c) { return c >= 0.0; };
    const bool settled = std::all_of(compressed.begin(), compressed.end(), down) && (idle || (brake && collDown));
    const bool atRest  = settled && vectorMagnitude(velWorld) < SUSP_REST_SPEED && vectorMagnitude(angVelModel) < SUSP_REST_RATE;
    suspension.suspRestTime = atRest ? suspension.suspRestTime + deltaTime : 0.0;

    if (suspension.suspRestTime >= SUSP_REST_TIME || (timeAccel && std::any_of(compressed.begin(), compressed.end(), down))) {
        suspension.suspStop      = true;
        suspension.suspHeldPose  = SuspHeldPose{sim.posWorld, sim.vectorDir, sim.vectorUp};
        suspension.suspSleepMass = mass;
        return;
    }

    //Static load on each wheel: carries the mass with no moment about the centre of mass, about the
    //wheels' centroid, floored so a wheel the CG has left still carries something
    const Vec3 cg           = sim.centerOfMass;
    const WheelLoadFit& fit = suspension.wheelLoadFit;
    const double momX       = mass * (cg.x - fit.midX);
    const double momY       = mass * (cg.y - fit.midY);
    const double slopeX     = (fit.ixx * momX) + (fit.ixy * momY);
    const double slopeY     = (fit.ixy * momX) + (fit.iyy * momY);
    std::vector<double> loads;
    double sum = 0.0;
    for (const Wheel& wheel : wheels) {
        loads.push_back(std::max((mass / static_cast<double>(wheels.size())) + (slopeX * (wheel.position.x - fit.midX))
            + (slopeY * (wheel.position.y - fit.midY)), SUSP_MIN_LOAD_FRAC * mass));
        sum += loads.back();
    }
    for (double& load : loads) load = load * mass / sum;

    //How much of the roll each wheel holds, from its distance to the side of the center of mass:
    //0 on the centerline, 1 at the widest wheel
    double widest = 0.001;
    for (const Wheel& wheel : wheels) widest = std::max(widest, std::abs(wheel.position.x - cg.x));

    //World to model and back, on the aircraft's axes. Positive yaw is clockwise from above; Arma's rates are the
    //inverse of the right hand rule
    const Vec3 right = vectorCrossProduct(sim.vectorDir, sim.vectorUp);
    const auto toWorld = [&](const Vec3& v) { return ((right * v.x) + (sim.vectorDir * v.y)) + (sim.vectorUp * v.z); };
    const Vec3 velModel{vectorDotProduct(velWorld, right), vectorDotProduct(velWorld, sim.vectorDir), vectorDotProduct(velWorld, sim.vectorUp)};
    const Vec3 angVelWorld = toWorld(angVelModel);
    const double yawRate   = angVelModel.z;

    const double muLon = brake ? suspension.muBrake : suspension.muRoll;
    //The yaw torque that stops the turn this frame, on the declared yaw inertia (Core's rigid body), shared by
    //the wheels on the ground: each tire's twist holds its share, up to what its patch can
    const auto onCount     = std::count_if(compressed.begin(), compressed.end(), down);
    const double twistStop = (onCount > 0) ? heli.rigidBody.inertiaTensor.m[2][2] * yawRate / deltaTime / static_cast<double>(onCount) : 0.0;

    std::vector<WheelResult> results;
    for (std::size_t i = 0; i < wheels.size(); ++i) {
        const Wheel& wheel  = wheels[i];
        const Vec3 pos      = wheel.position;
        double angle        = 0.0;
        double muSide       = suspension.muSide;
        const double muRoll = wheel.braked ? muLon : suspension.muRoll;
        double twistHold    = twistStop;

        //Velocity at the wheel: across and along the aircraft, and down
        const double velX    = velModel.x + (yawRate * pos.y);
        const double velY    = velModel.y - (yawRate * pos.x);
        const double descent = -(velWorld - vectorCrossProduct(angVelWorld, toWorld(pos - cg))).z;

        if (wheel.castors) {
            angle = suspensionCastor(heli, i, compressed[i] >= 0.0, velX, velY, yawRate, deltaTime);
            const bool pinned = suspension.wheelCastorPinned[i];
            muSide = pinned ? suspension.muCastorLocked : suspension.muCastorFree;
            //Swivelling, it turns on its swivel, not on the ground
            if (!pinned) twistHold = 0.0;
        }
        const double share = std::abs(pos.x - cg.x) / widest;
        results.push_back(suspensionWheel(heli, i, loads[i], share * share, muSide, muRoll, angle, velX, velY, descent, deltaTime, twistHold));
    }

    //One line a frame while a wheel is on the ground, with the flight log
    if (coreSettings().flightLog && std::any_of(results.begin(), results.end(), [](const WheelResult& r) { return r.compression >= 0.0; })) {
        char part[160];
        std::snprintf(part, sizeof(part), "SUSP,%.2f,%.3f,%s", missionTime, deltaTime, brake ? "true" : "false");
        std::string line = part;
        for (const WheelResult& r : results) {
            std::snprintf(part, sizeof(part), ",%.3f,%.0f,%.3f,%.3f,%.1f", r.compression, r.normal, r.velSide, r.velRoll, r.angle);
            line += part;
        }
        diagLog(heli, line);
    }
}

}
