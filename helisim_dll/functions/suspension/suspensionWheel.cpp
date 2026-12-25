/* ----------------------------------------------------------------------------
Function: suspensionWheel

Description:
    One wheel: a spring and damper on its compression, and friction from the load
    that puts on the ground - across, along and in twist. Forces only - rotor lift
    unloads the spring. They go through utilAddForce, to Core's rigid body while it
    has the aircraft, and are plain: the SQF's are impulses, the frame time on them.

    The ground under it is the sim's ray, Sim.wheelGround.

Parameters:
    heli      - The helicopter [Heli]
    index     - Wheel index [Number]
    load      - Static load on this wheel, kg [Number]
    rollShare - How much of the roll this wheel holds, 0 on the centerline to 1 at the widest [Number]
    muSide    - Friction coefficient across the wheel [Number]
    muRoll    - Friction coefficient along the wheel [Number]
    angle     - Wheel heading from the aircraft's long axis, deg clockwise [Number]
    velX      - Contact point velocity across the aircraft, model frame, m/s [Number]
    velY      - Contact point velocity along the aircraft, model frame, m/s [Number]
    descent   - Contact point velocity down, m/s [Number]
    deltaTime - Frame time, s [Number]
    twistHold - This wheel's share of the yaw torque that stops the aircraft's turn this frame, N m, + clockwise
                from above; 0 for a swivelling castor [Number]

Returns:
    What it did [WheelResult]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>
#include <cmath>

#include "functions/core/core.hpp"
#include "functions/suspension/suspension.hpp"

namespace bmkhs {

WheelResult suspensionWheel(Heli& heli, std::size_t index, double load, double rollShare, double muSide, double muRoll,
    double angle, double velX, double velY, double descent, double deltaTime, double twistHold) {
    Suspension& suspension = heli.suspension;
    const Sim& sim         = heli.sim;
    Wheel& wheel           = suspension.wheels[index];
    const Vec3 pos         = wheel.position;
    const double sag       = wheel.sag;

    //The wheel's lowest point, world. Core's rigid body: where Core has the model center.
    const Vec3 low    = pos - Vec3{0.0, 0.0, wheel.radius};
    const Vec3 right  = vectorCrossProduct(sim.vectorDir, sim.vectorUp);
    const Vec3 center = heli.rigidBody.rigidBodyActive ? heli.rigidBody.rigidBodyPos : sim.posWorld;
    const Vec3 bottom = center + (((right * low.x) + (sim.vectorDir * low.y)) + (sim.vectorUp * low.z));

    //Zero at full extension, sag where the model draws it, -1 off the ground
    double compression = -1.0;
    if (index < sim.wheelGround.size() && sim.wheelGround[index].hit) {
        compression = sag - (bottom.z - sim.wheelGround[index].height);
        //The ray stops at full extension: past it is rounding
        if (compression < 0.0) compression = -1.0;
    }

    //The gear animation: the stroke as a fraction of sag. Only when it has visibly moved: it goes to every machine.
    if (!wheel.compressionSource.empty()) {
        const double stroke = std::max(compression, 0.0) / sag;
        if (std::abs(stroke - wheel.strokeAnimated) > SUSP_STROKE_ANIM_STEP) wheel.strokeAnimated = stroke;
    }

    if (compression < 0.0) {
        suspension.wheelCompression[index] = -1.0;
        suspension.wheelGripBend[index]    = {0.0, 0.0};
        return {-1.0, 0.0, 0.0, 0.0, angle};
    }

    //First contact has nothing to difference, so the rate is the wheel's own descent, capped at what
    //this frame's compression accounts for
    const double prev = suspension.wheelCompression[index];
    double rate       = (prev >= 0.0) ? (compression - prev) / deltaTime
                                      : std::min(std::max(descent, -(compression / deltaTime)), compression / deltaTime);
    rate              = std::min(std::max(rate, -SUSP_MAX_RATE), SUSP_MAX_RATE);
    suspension.wheelCompression[index] = compression;

    //A gas strut, per unit of the wheel's load: soft near full extension, stiffening as it compresses.
    //A low frame rate eases it about the static load from both sides, so its slope there falls with
    //the frame time; the shortfall below static fades out toward full extension, so a touching wheel
    //does not kick. A wheel that holds roll is not eased: the aircraft then tips over on its gear.
    const double omegaSq = SUSP_SPRING_EXP * GRAVITY / sag;
    double spring        = GRAVITY * std::pow(compression / sag, SUSP_SPRING_EXP);
    double ease          = std::min(SUSP_SPRING_DT_LIMIT / (omegaSq * deltaTime * deltaTime), 1.0);
    ease                 = ease + ((1.0 - ease) * rollShare);
    if (spring > GRAVITY) {
        spring = GRAVITY + ((spring - GRAVITY) * ease);
    } else {
        spring = spring + ((GRAVITY - spring) * (1.0 - ease) * (compression / sag));
    }
    const double zeta    = (rate > 0.0) ? SUSP_ZETA_COMPRESS : SUSP_ZETA_REBOUND;
    const double damping = std::min(2.0 * zeta * std::sqrt(omegaSq),
        (SUSP_DAMP_DT_LIMIT + ((SUSP_ROLL_DAMP_DT_LIMIT - SUSP_DAMP_DT_LIMIT) * rollShare)) / deltaTime);
    const double normal  = std::min(std::max(load * (spring + (damping * rate)), 0.0), load * GRAVITY * SUSP_MAX_LOAD);

    //Straight up, at the wheel: world up along the aircraft's axes
    utilAddForce(heli, Vec3{right.z, sim.vectorDir.z, sim.vectorUp.z} * normal, pos);

    //Along and across the way the wheel is pointing
    const double sin     = sinDeg(angle);
    const double cos     = cosDeg(angle);
    const double velRoll = (velX * sin) + (velY * cos);
    const double velSide = (velX * cos) - (velY * sin);

    //Grip: the tire bends like a stiff spring until it reaches the friction limit, then slips
    const double gripStiff = std::min(SUSP_GRIP_OMEGA * SUSP_GRIP_OMEGA, SUSP_WHEEL_GRIP_STIFFNESS_DT_LIMIT / (deltaTime * deltaTime));
    const double gripDamp  = std::min(2.0 * SUSP_GRIP_ZETA * SUSP_GRIP_OMEGA, SUSP_WHEEL_GRIP_DAMPING_DT_LIMIT / deltaTime);
    const auto grip = [&](double& bend, double vel, double mu) {
        const double limit = mu * normal;
        const double reach = limit / (load * gripStiff);
        bend = std::min(std::max(bend + (vel * deltaTime), -reach), reach);
        return std::min(std::max(-load * ((gripStiff * bend) + (gripDamp * vel)), -limit), limit);
    };
    const double forceSide = grip(suspension.wheelGripBend[index][0], velSide, muSide);
    const double forceRoll = grip(suspension.wheelGripBend[index][1], velRoll, muRoll);

    //Applied near the height of the centre of mass, so grip does not tip the aircraft over its feet
    const double cgZ = sim.centerOfMass.z;
    const Vec3 gripPos{pos.x, pos.y, cgZ + (SUSP_ROLL_INFLUENCE * (pos.z - cgZ))};
    utilAddForce(heli, Vec3{(forceRoll * sin) + (forceSide * cos), (forceRoll * cos) - (forceSide * sin), 0.0}, gripPos);

    //Twist, as a physics engine's torsional friction: the torque that stops the turn, up to what the patch holds.
    //A couple across the patch, its front and back each pushed against the way it moves as the aircraft turns.
    const double patch      = SUSP_TWIST_RADIUS * wheel.radius;
    const double twistLimit = (2.0 / 3.0) * muSide * normal * patch;
    const double twist      = std::min(std::max(twistHold, -twistLimit), twistLimit);
    if (twist != 0.0) {
        const double push = twist / (2.0 * patch);
        utilAddForce(heli, Vec3{-push, 0.0, 0.0}, gripPos + Vec3{0.0, patch, 0.0});
        utilAddForce(heli, Vec3{push, 0.0, 0.0}, gripPos - Vec3{0.0, patch, 0.0});
    }

    return {compression, normal, velSide, velRoll, angle};
}

}
