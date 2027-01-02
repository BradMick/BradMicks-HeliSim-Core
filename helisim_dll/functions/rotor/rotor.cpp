/* ----------------------------------------------------------------------------
Function: rotor

Description:
    One blade element rotor: its coning and its disc's tilt, then each blade
    where that puts it. What the engines are asked for and the rotor's inertia
    go in the simple rotor's places, which the drivetrain reads for either.

    The blades' azimuth is the rotor's own turning. The SQF reads it off the
    model's rotor animation, which the DLL does not see.

Parameters:
    heli       - The helicopter [Heli]
    rotorIndex - Which rotor [Number]
    rotor      - That rotor [Rotor]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/util/util.h"

#include <algorithm>
#include <cmath>
#include <numbers>

#include "functions/rotor/rotor.hpp"

namespace bmkhs {

void rotor(Heli& heli, int rotorIndex, const Rotor& rotor) {
    RotorRuntime& runtime = heli.rotorRuntime[rotorIndex];
    const double deltaTime      = heli.state.deltaTime;
    const Airfoil& airfoil      = airfoilGet(heli, rotor.airfoil, "rotor " + std::to_string(rotorIndex + 1));

    RotorFeather feather = rotorControl(heli, rotor);

    const double p  = rotor.rotation[0];
    const double r  = rotor.rotation[1];
    const double y  = rotor.rotation[2];
    const Vec3 fVec = mathVectorRotate({0.0, 1.0, 0.0}, p, r, y);
    const Vec3 rVec = mathVectorRotate({1.0, 0.0, 0.0}, p, r, y);
    const Vec3 uVec = mathVectorRotate({0.0, 0.0, 1.0}, p, r, y);

    const Vec3 pos     = rotor.pivot + (uVec * rotor.mastLength);
    const double rpm   = (rotor.gearRatio > 0.0) ? heli.xmsnOutputRpm / rotor.gearRatio : 0.0;
    const double omega = (rpm == 0.0) ? 0.0 : (2.0 * std::numbers::pi) * (rpm / 60.0);
    runtime.rpm        = rpm;
    runtime.rtrAzimuth = std::fmod(runtime.rtrAzimuth + (((rotor.dir == CW) ? 1.0 : -1.0) * rpm * 6.0 * deltaTime), 360.0);

    const RotorDamage damage = rotorDamageSolver(heli, rotorIndex, rotor, omega, pos, rVec, uVec, runtime.rtrAzimuth);
    if (damage.destroyed) {
        //Nothing left to turn, lift or ask for torque
        heli.rotorState.rotorReactionTorque[rotorIndex] = 0.0;
        runtime.reqEngTorque        = 0.0;
        runtime.reqEngTorqueInstant = 0.0;
        runtime.rtrThrust           = 0.0;
        runtime.thrustPerDeg        = 0.0;
        runtime.rtrMoi              = 0.0;
        runtime.rpm                 = 0.0;
        return;
    }

    //Coning, then the disc's tilt
    const double hinge       = rotor.hingeOffsetRatio * rotor.bladeRadius;
    const RotorCone cone     = rotorConeDynamics(heli, rotorIndex, rotor, omega, hinge);
    const RotorFlapping flap = rotorFlapDynamics(heli, rotorIndex, rotor, omega, hinge, cone.angle <= -rotor.droopAngle, rVec, fVec);

    feather.coll -= cone.angle * rotor.delta3;
    //The advancing side is the left on a clockwise rotor, so roll goes in the other way
    const double dirSign = (rotor.dir == CW) ? -1.0 : 1.0;
    feather.roll *= dirSign;
    //For the pack to draw the blades by - fn_rotorBladeAngles
    heli.rotorState.rotorFeather[rotorIndex] = {rotor.bladeRootAngle + feather.coll + (rotor.bladeTwist * 0.75), feather.pitch, feather.roll};

    //The disc's speed in its own plane, m/s
    const Vec3& velModel     = heli.state.velModelSpace;
    const double V_fwd       = vectorMagnitude(velModel - (uVec * vectorDotProduct(velModel, uVec)));
    const double leaves      = rotorGroundEffectSolver(heli, rotorIndex, rotor, pos, V_fwd);
    //What of the ideal induced flow the blades meet: the ground takes some away, the losses add
    const double ground      = leaves * rotorInducedLossSolver(heli, rotorIndex, leaves, V_fwd);
    //The pack's correction to the torque the engines supply. The air driving the rotor, there is none
    const double torqueScale = (!rotor.torqueCorrection.empty() && heli.rotorState.rotorReactionTorque[rotorIndex] > 0.0)
        ? mathLinearInterp(rotor.torqueCorrection, V_fwd)[1] : 1.0;

    const double momentum    = rotorMomentumSolver(heli, rotor, omega, hinge, cone, flap, rVec, fVec);

    const double finBlockage = rotorFinBlockageSolver(rotor, vectorMagnitude(velModel));

    double rotorThrust    = 0.0;
    double thrustPerDeg   = 0.0;
    double reactionTorque = 0.0;
    const double bladeSpacing = 360.0 / rotor.numBlades;
    for (int bladeIndex = 0; bladeIndex < rotor.numBlades; ++bladeIndex) {
        const BladeDamage& left = damage.blades[bladeIndex];
        if (!left.attached) {
            heli.rotorState.rotorFlapMoment[rotorIndex][bladeIndex] = 0.0;
            continue;
        }
        const double psi    = runtime.rtrAzimuth + (bladeSpacing * bladeIndex);
        const Vec3 bladeDir = mathVectorRotateAroundAxis(rVec, uVec, psi);
        const Vec3 chordDir = mathVectorRotateAroundAxis(fVec, uVec, psi) * dirSign;

        RotorBlade blade;
        blade.index = bladeIndex;
        blade.hinge = hinge;
        blade.ground      = ground;
        blade.torqueScale = torqueScale;
        blade.momentum    = momentum;
        blade.liftScale   = left.liftScale;
        blade.finBlockage = finBlockage;
        blade.linked      = left.linked;
        //The blade's azimuth from the tail along the rotation, 90 the advancing side
        blade.psi   = (rotor.dir == CW) ? psi - 90.0 : 90.0 - psi;
        const double cosPsi = cosDeg(blade.psi);
        const double sinPsi = sinDeg(blade.psi);

        //Its flap angle, deg, and how fast it flaps, rad/s: the cone, the disc's tilt where it is, and its going round that tilt
        const double flapAngle = cone.angle + (flap.flapCos * cosPsi) + (flap.flapSin * sinPsi);
        blade.flapRate         = cone.rate + (flap.cosRate * cosPsi) + (flap.sinRate * sinPsi)
                               + (omega * rad((flap.flapSin * cosPsi) - (flap.flapCos * sinPsi)));
        blade.flapAngle        = rad(flapAngle);
        blade.flapAccel        = (omega * ((flap.sinRate * cosPsi) - (flap.cosRate * sinPsi)))
                               - (omega * omega * rad((flap.flapSin * sinPsi) + (flap.flapCos * cosPsi)));
        blade.hingePull        = (flap.pullCos * cosPsi) + (flap.pullSin * sinPsi);

        //Flapped about the hub, up for either way of turning
        const Vec3 tangent = chordDir * dirSign;
        blade.dir          = mathVectorRotateAroundAxis(bladeDir, tangent, flapAngle);
        blade.up           = mathVectorRotateAroundAxis(uVec, tangent, flapAngle);
        blade.travelDir    = chordDir;
        //Out to its hinge along the mast's plane, and from there at its flap angle
        blade.hingePos     = pos + (bladeDir * hinge);

        heli.rotorState.rotorBladeAzimuth[rotorIndex][bladeIndex] = blade.psi;

        if (omega > 1.0) {
            const BladeLoad load = rotorBlade(heli, rotorIndex, rotor, airfoil, blade, uVec, omega,
                left.linked ? feather : RotorFeather{0.0, 0.0, rotor.collMin});
            rotorThrust    += load.thrust;
            thrustPerDeg   += load.thrustPerDeg;
            reactionTorque += load.torque;
        }
    }

    heli.rotorState.rotorReactionTorque[rotorIndex] = reactionTorque;

    //The pack's side force correction - a share, by airspeed, of that torque over the rotor's radius, to the retreating side.
    //It balances the tail rotor's push, which goes with the torque. It acts at the pack's sideForceHeight, so it rolls the aircraft as the
    //center of mass moves up or down from there
    if (!rotor.sideForceCorrection.empty()) {
        const Vec3 sideForce = (rVec * ((rotor.dir == CW) ? 1.0 : -1.0))
                             * (mathLinearInterp(rotor.sideForceCorrection, V_fwd)[1] * (reactionTorque / rotor.bladeRadius));
        const Vec3 com = heli.sim.centerOfMass;
        const Vec3 at  = {com.x, com.y, rotor.sideForceHeight.value_or(com.z)};
        utilAddForce(heli, sideForce, at);
        if (coreSettings().keepsForces()) heli.dbgForces.push_back({"main" + std::to_string(rotorIndex) + " side force", sideForce, vectorCrossProduct(at - com, sideForce)});
    }

    //The blades' torque about the mast, referred to the engine shaft through the gear ratio
    const double reqEngTorque   = (rotor.gearRatio > 0.0) ? reactionTorque / rotor.gearRatio : 0.0;
    runtime.reqEngTorqueInstant = reqEngTorque;
    //Smoothed over 0.1 s before the transmission and the governor have it
    const double tqAlpha        = 1.0 - std::exp(-deltaTime / 0.1);
    runtime.reqEngTorque        = runtime.reqEngTorque + ((reqEngTorque - runtime.reqEngTorque) * tqAlpha);
    runtime.rtrThrust           = rotorThrust;
    runtime.thrustPerDeg        = thrustPerDeg;

    const double Icm = (1.0 / 3.0)  * rotor.bladeMass * (rotor.bladeRadius * rotor.bladeRadius);
    const double Iy  = (1.0 / 12.0) * rotor.bladeMass * (rotor.bladeChord * rotor.bladeChord);
    const auto attached = std::count_if(damage.blades.begin(), damage.blades.end(), [](const BladeDamage& left) { return left.attached; });
    runtime.rtrMoi   = (Iy + Icm) * static_cast<double>(attached);
}

}
