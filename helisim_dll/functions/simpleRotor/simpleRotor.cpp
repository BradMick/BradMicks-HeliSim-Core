/* ----------------------------------------------------------------------------
Function: simpleRotor

Description:
    Simple rotor provides a simple, grounded in reality simulation of a
    helicopters rotor. Translational Lift, Ground Effect and Vortex Ring State
    are all simulated.

    A main rotor's blades flap: the cyclic is their pitch, from the trim, and
    the disc's cone and tilts are solved from their lift, weight and spin.

    The forces are handed to utilAddForce plain, in newtons. The frame time
    the SQF multiplies each by is put on by rigidBodyUpdate and coreForces.

Parameters:
    heli       - The helicopter [Heli]
    rotorIndex - Which rotor [Number]
    rotor      - That rotor's config [SimpleRotor]
    destroyed  - The rotor has come apart [Boolean]

Returns:
    Nothing. Adds the blades' forces, the side force correction and a
    separated blade's imbalance, and publishes the rotor's thrust, torque,
    azimuth and imbalance.
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/util/util.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <string>

#include "functions/core/core.hpp"
#include "functions/rotor/rotor.hpp"
#include "functions/damage/gStress.hpp"

namespace bmkhs {

void simpleRotor(Heli& heli, int rotorIndex, const SimpleRotor& rotor, bool destroyed) {
    SimpleRotorRuntime& runtime = heli.simpleRotorRuntime[rotorIndex];

    //Fields are the config's own property names - see helisim_simpleRotor.hpp.
    const int type            = rotor.type;
    const bool isMain         = type == MAIN;
    const int dir             = rotor.dir;
    const double numBlades    = rotor.numBlades;
    const double gearRatio    = rotor.gearRatio;
    const double bladeRadius  = rotor.bladeRadius;
    const double bladeMass    = rotor.bladeMass;

    //Delta time
    const double deltaTime = heli.state.deltaTime;

    //Control outputs
    const SimpleRotorControls controls = simpleRotorControl(heli, rotorIndex, rotor);
    const double collOutput = controls.collOutput;

    //Cyclic blade pitch, deg - the LCT is longitudinal cyclic, - forward; tandem yaw is lateral cyclic on top of roll's
    double lonCyclic = 0.0;
    double latCyclic = 0.0;
    if (isMain) {
        //The cyclic fades with collective, down to a floor - 1.0 where the pack declares none
        const std::vector<double>& cyclicFade = heli.cyclicFade;
        const double cyclicScale = cyclicFade.empty() ? 1.0
            : mathLinearInterp(InterpPair{{{cyclicFade[1], cyclicFade[0]}, {cyclicFade[2], 1.0}}}, heli.input.collectiveOutput)[1];
        lonCyclic = (controls.pitchOutput * rotor.lonCyclic * cyclicScale) - controls.lctOutput;
        latCyclic = (controls.rollOutput + controls.tandemYawOutput) * rotor.latCyclic * cyclicScale;
    }

    //Rotor orientation
    const double p = rotor.rotation[0];
    const double r = rotor.rotation[1];
    const double y = rotor.rotation[2];
    //Mast frame
    const Vec3 fVec = mathVectorRotate({0.0, 1.0, 0.0}, p, r, y);
    const Vec3 rVec = mathVectorRotate({1.0, 0.0, 0.0}, p, r, y);
    const Vec3 uVec = mathVectorRotate({0.0, 0.0, 1.0}, p, r, y);
    //Calculate positions
    const Vec3 pos     = rotor.pivot + (uVec * rotor.mastLength);
    const Vec3 heliCom = heli.sim.centerOfMass;
    //Ground effect - by the hub's height over what is under the aircraft, gone with the hub one rotor diameter up
    const Sim& sim            = heli.sim;
    const double surfaceASL   = sim.posASL.z - heli.state.radAlt;
    const double hubASL       = sim.posWorld.z + (vectorCrossProduct(sim.vectorDir, sim.vectorUp).z * pos.x)
                              + (sim.vectorDir.z * pos.y) + (sim.vectorUp.z * pos.z);
    const double hubHeight    = std::max(hubASL - surfaceASL, 0.0);
    const double gndEffLimit  = bladeRadius * 2.0;
    const double gndEffScalar = 1.0 + ((rotor.gndEffValue - 1.0) * std::max(1.0 - (hubHeight / gndEffLimit), 0.0));
    runtime.hubHeight         = hubHeight;
    //The flight log's rows - main0, tail1
    const bool logForces      = coreSettings().flightLog;
    const std::string logName = std::string((type == TAIL) ? "tail" : "main") + std::to_string(rotorIndex);
    //Environment
    const double airDensity = heli.environment.rho;

    //Velocity in hub axes - the hub's own: the airframe's turning moves it through the air (the rates are left-handed)
    const Vec3 velModel    = heli.state.velModelSpace;
    const Vec3 angVelModel = heli.state.angVelModelSpace;
    const Vec3 velHub      = velModel - vectorCrossProduct(angVelModel, pos - heliCom);
    double velX  = vectorDotProduct(velHub, rVec);
    double velY  = vectorDotProduct(velHub, fVec);
    double velZ  = vectorDotProduct(velHub, uVec);
    double velXY = std::min(vectorMagnitude({velX, velY, 0.0}), VEL_VNE);
    if (mathIsNan(velX)  || mathIsInf(velX))  velX  = 0.0;
    if (mathIsNan(velY)  || mathIsInf(velY))  velY  = 0.0;
    if (mathIsNan(velXY) || mathIsInf(velXY)) velXY = 0.0;
    if (mathIsNan(velZ)  || mathIsInf(velZ))  velZ  = 0.0;

    //Rpm, and blade geometry/velocity
    double autoTorque = rotor.autoTorque;
    double rpm        = heli.xmsnOutputRpm / gearRatio;
    //A destroyed rotor produces nothing
    if (destroyed) {
        autoTorque = 0.0;
        rpm        = 0.0;
    }
    runtime.rpm = rpm;
    const double omega       = (rpm == 0.0) ? 0.0 : (2.0 * std::numbers::pi) * (rpm / 60.0);
    const double bladeArea   = bladeRadius * rotor.bladeChord;
    const double rotorArea   = std::numbers::pi * (bladeRadius * bladeRadius);
    const double tipVel      = omega * bladeRadius;
    const double bladeRad_75 = bladeRadius * 0.75;
    const double bladeVel_75 = omega * bladeRad_75;

    //Table key - the control through the rotor's optional controlMap, which shapes the response
    //between the table's rows. Autorotation and mixing still see the control itself.
    const double tableKey = rotor.controlMap.empty() ? collOutput : mathLinearInterp(rotor.controlMap, collOutput)[1];

    //Gross weight over the weight the tables were fitted at, and the air they were fitted in - sea level,
    //15 C - over the air it is flown in: a rotor is loaded by its weight over the density it carries it
    //in, so thin air counts as weight. 1.0 where the pack names no fitted weight.
    const double fitGrossMass = heli.fitGrossMass;
    const double weightRatio  = (fitGrossMass > 0.0) ? (heli.mass.gwt / fitGrossMass) * (ISA_STD_DAY_AIR_DENSITY / airDensity) : 1.0;

    //Blade lift coefficient - the table's, the four positions' average. Air down through a lifting rotor's disc
    //costs angle of attack, taken off the collective at the blade pitch range - more of it the more weight is carried.
    double liftKey       = tableKey;
    double gwtLiftScalar = 1.0;
    if (type != TAIL && bladeVel_75 > 1.0) {
        liftKey       = tableKey - (std::sqrt(weightRatio) * deg(std::max(velZ, 0.0) / bladeVel_75) / BLADE_PITCH_RANGE);
        //The blades give less for the collective over the fitted weight and more under it - in with airspeed, so the hover stands
        gwtLiftScalar = 1.0 - (((weightRatio > 1.0) ? ROTOR_WEIGHT_LIFT_LOSS : ROTOR_WEIGHT_LIFT_GAIN) * (weightRatio - 1.0) * std::min(velXY / VEL_ETL, 1.0));
    }
    const double liftCoef     = mathLinearInterp2D(rotor.liftCoefTable, liftKey, velXY) * gwtLiftScalar;
    //Axial speed along the thrust actually produced - a tail rotor's reverses with pedal
    const double axialVel     = velZ * ((liftCoef < 0) ? -1.0 : 1.0);

    //Total torque of the four blade positions
    const double viScalarDenom = mathLinearInterp(InterpPair{{{-19.30, VEL_VRS * 0.1}, {-7.62, VEL_VRS}}}, axialVel)[1];
    double rotorTorque         = 0.0;
    const double torqueSign    = (dir == CW) ? -1.0 : 1.0;

    //Induced velocity factor - the hub's. A lifting rotor's climb inflow is in the lift key above, so
    //only descent and VRS act here; a tail rotor takes both.
    const double viAxial  = (type == TAIL) ? axialVel : std::min(axialVel, 0.0);
    const double viScalar = (axialVel < -VEL_VRS && velXY < VEL_ETL) ? 0.0 : 1 - (viAxial / viScalarDenom);
    //A main rotor's damping grows with the lift the upflow gives it, so a descent holds the nose as level flight does
    const double dampScalar = (type == TAIL) ? 1.0 : std::max(viScalar, 1.0);

    //Because the model is 4 fixed points, we have to scale based on the number of blades
    const double bladeScalar = numBlades / 4;

    //Failed blades - each spread over the two positions it is passing. Psi runs clockwise from above.
    std::array<double, 4> liftMults{1.0, 1.0, 1.0, 1.0};
    std::array<double, 4> pcShares{0.0, 0.0, 0.0, 0.0};
    std::array<double, 4> cycMults{1.0, 1.0, 1.0, 1.0};
    std::array<double, 4> dragMults{1.0, 1.0, 1.0, 1.0};
    int separated = 0;
    const std::vector<BladeState>& blades = runtime.bladeState;
    const double azimuth = std::fmod(runtime.rtrAzimuth + (((dir == CW) ? 1.0 : -1.0) * rpm * 6.0 * deltaTime), 360.0);
    runtime.rtrAzimuth = azimuth;
    const bool anyFailed = std::any_of(blades.begin(), blades.end(), [](const BladeState& blade) { return blade.failureMode != BLADE_OK; });
    if (anyFailed) {
        const double share = 4.0 / numBlades;
        for (std::size_t b = 0; b < blades.size(); ++b) {
            const int mode     = blades[b].failureMode;
            const double track = blades[b].trackError;
            if (mode == BLADE_OK) continue;
            if (mode == BLADE_SEPARATED) separated = separated + 1;
            const double bladeAz = azimuth + (b * 360.0 / numBlades);
            const double m = (mode == BLADE_OUT_OF_TRACK) ? 1.0 + track
                           : (mode == BLADE_TIP_CAP)      ? (1.0 + track) * BLADE_TIP_CAP_LIFT
                           : 0.0;
            for (int i = 0; i < 4; ++i) {
                const double diff = std::abs(std::fmod(std::fmod(bladeAz - (i * 90.0), 360.0) + 540.0, 360.0) - 180.0);
                const double w    = std::max(1.0 - (diff / 90.0), 0.0) * share;
                if (w == 0.0) continue;
                liftMults[i] = liftMults[i] + (w * (m - 1.0));
                if (mode == BLADE_PC_LINK)   pcShares[i]  = pcShares[i] + w;
                if (mode >= BLADE_PC_LINK)   cycMults[i]  = cycMults[i] - w;
                if (mode == BLADE_SEPARATED) dragMults[i] = dragMults[i] - w;
            }
        }
        for (int i = 0; i < 4; ++i) {
            liftMults[i] = std::max(liftMults[i], 0.0);
            cycMults[i]  = std::max(cycMults[i], 0.0);
            dragMults[i] = std::max(dragMults[i], 0.0);
        }
    }
    //A snapped PC link flies at zero collective
    const bool noPcShare    = pcShares == std::array<double, 4>{0.0, 0.0, 0.0, 0.0};
    const double pcLiftCoef = noPcShare ? 0.0 : mathLinearInterp2D(rotor.liftCoefTable, 0.0 - (tableKey - liftKey), velXY);
    //Dynamic pressure on a blade, at 75% radius, times its area
    const double bladeDynPressure = 0.5 * airDensity * bladeArea * (bladeVel_75 * bladeVel_75);

    const double dragCoef = mathLinearInterp2D(rotor.dragCoefTable, tableKey, velXY);

    //Tandem fore/aft stick - lift moved from one rotor to the other, the same on every blade
    const double tandemLiftCoef = controls.tandemPitchOutput * rotor.tandemPitchLiftCoef;

    //Blade positions, i * 90 deg about the mast: 0 right, 1 aft, 2 left, 3 front, each travelling along its forward axis.
    //The air at its 75% point is the hub's and what the airframe's turning adds there, which damps
    struct Frame { Vec3 locR; Vec3 locF; Vec3 trav; Vec3 point; Vec3 air; double gyro; Vec3 turn; };
    std::array<Frame, 4> frames;
    for (int i = 0; i < 4; ++i) {
        const Vec3 locR  = mathVectorRotateAroundAxis(rVec, uVec, i * 90.0);
        const Vec3 locF  = mathVectorRotateAroundAxis(fVec, uVec, i * 90.0);
        const Vec3 point = pos + (locR * bladeRad_75);
        const Vec3 turn  = vectorCrossProduct(angVelModel, point - pos);
        const Vec3 trav  = locF * torqueSign;
        //The blade's spin carried round by the airframe's turning, 1/s2 (NASA TM-78575 eq 1)
        const double gyro = isMain ? 2.0 * omega * vectorDotProduct(angVelModel, vectorCrossProduct(trav, uVec)) * dampScalar : 0.0;
        frames[i] = {locR, locF, trav, point, velHub - turn, gyro, turn};
    }
    //Azimuth from the tail along the rotation; cyclic pitch goes in a quarter turn ahead of where the blade rises
    const std::array<double, 4> psi = (dir == CW) ? std::array<double, 4>{270.0, 0.0, 90.0, 180.0} : std::array<double, 4>{90.0, 0.0, 270.0, 180.0};
    std::array<double, 4> cosPsi{};
    std::array<double, 4> sinPsi{};
    std::array<double, 4> cyclic{0.0, 0.0, 0.0, 0.0};
    for (int i = 0; i < 4; ++i) {
        cosPsi[i] = cosDeg(psi[i]);
        sinPsi[i] = sinDeg(psi[i]);
        if (isMain) {
            const int ahead = ((dir == CW) ? i + 1 : i + 3) % 4;
            cyclic[i] = (latCyclic * cosDeg(ahead * 90.0)) + (lonCyclic * sinDeg(ahead * 90.0));
        }
    }

    //Downwash - momentum theory on the thrust, heavier at the back of the disc (Padfield eq 3.143-3.145)
    double vi    = 0.0;
    double kWake = 0.0;
    Vec3 downstream{0.0, 0.0, 0.0};
    if (isMain && tipVel > 1.0) {
        const double thrust = std::abs(4.0 * liftCoef * bladeDynPressure * bladeScalar * viScalar);
        if (thrust > 0.0) {
            const double vh2 = thrust / (2.0 * airDensity * rotorArea);
            vi               = std::sqrt(vh2);
            for (int n = 1; n <= 30; ++n) {
                const double vt = std::sqrt((velXY * velXY) + ((velZ + vi) * (velZ + vi)));
                vi              = (0.5 * vi) + (0.5 * (vh2 / std::max(vt, 0.5)));
            }
        }
        const Vec3 velInPlane = velHub - (uVec * velZ);
        const double inPlane  = vectorMagnitude(velInPlane);
        if (inPlane > 0.01) downstream = velInPlane * (-1.0 / inPlane);
        const double chi      = atan2Deg(velXY, vi + velZ);
        const double tanHalf  = std::tan(rad(chi / 2.0));
        kWake                 = (chi < 90.0) ? tanHalf : 1.0 / tanHalf;
    }

    //Blade on its hinge - uniform outboard of it
    const double hinge   = isMain ? rotor.hingeOffsetRatio * bladeRadius : 0.0;
    const double flapS   = bladeMass * (bladeRadius - hinge) / 2.0;
    const double flapI   = bladeMass * ((bladeRadius - hinge) * (bladeRadius - hinge)) / 3.0;
    const double flapK   = flapI * omega * omega;
    const double flapLb2 = (flapI > 0.0) ? 1.0 + (hinge * flapS / flapI) : 1.0;

    //The disc lags the mast: it moves from last frame's. Settled, with no rate, on its first frame and in a trim solve
    using Flap = std::array<double, 3>;
    const Flap flapWas  = runtime.flapAngles;
    const bool flapLags = runtime.flapSettled && deltaTime > 0.0 && !heli.trim.trimSolving;
    const auto flapRates = [&](const Flap& f) {
        Flap rate{0.0, 0.0, 0.0};
        if (flapLags) for (int k = 0; k < 3; ++k) rate[k] = rad(f[k] - flapWas[k]) / deltaTime;
        return rate;
    };

    //Each blade's lift for a disc flap state {coning, back, side} deg and its rate, rad/s, the table's average held
    struct Station { double beta; Vec3 n; double dPhi; double qShare; double lift; };
    const auto bladeLifts = [&](const Flap& flap, const Flap& rate) {
        std::array<Station, 4> stations;
        std::array<double, 4> phi{};
        std::array<double, 4> uT{};
        double phiMean = 0.0;
        double uT2Mean = 0.0;
        for (int i = 0; i < 4; ++i) {
            const Frame& frame   = frames[i];
            const double c       = cosPsi[i];
            const double s       = sinPsi[i];
            const double beta    = flap[0] + (flap[1] * c) + (flap[2] * s);
            const double betaDot = (omega * rad((flap[2] * c) - (flap[1] * s))) + rate[0] + (rate[1] * c) + (rate[2] * s);
            const Vec3 n         = mathVectorRotateAroundAxis(uVec, frame.locF, beta);
            uT[i]                = bladeVel_75 + (isMain ? vectorDotProduct(frame.air, frame.trav) : 0.0);
            const double viHere  = vi * (1.0 + (0.75 * kWake * vectorDotProduct(frame.locR, downstream)));
            //Only the turning's air along the lift grows with the lift the upflow gives
            const double uP      = vectorDotProduct(frame.air, n) - (vectorDotProduct(frame.turn, n) * (dampScalar - 1.0)) + viHere
                                 + ((bladeRad_75 - hinge) * betaDot);
            phi[i]               = atan2Deg(uP, uT[i]);
            phiMean              = phiMean + (phi[i] / 4.0);
            uT2Mean              = uT2Mean + ((uT[i] * uT[i]) / 4.0);
            stations[i].beta     = beta;
            stations[i].n        = n;
        }
        double shift = 0.0;
        for (int i = 0; i < 4; ++i) {
            //What the upflow adds to the lift is the same on all four. The rest goes by each blade's airspeed
            const double cl     = (liftCoef * liftMults[i]) + (pcLiftCoef * pcShares[i]);
            const double clMean = cl * std::min(viScalar, 1.0);
            const double clRise = cl * std::max(viScalar - 1.0, 0.0);
            const double qShare = (uT2Mean > 0.0) ? (uT[i] * uT[i]) / uT2Mean : 1.0;
            const double dAlpha = (cyclic[i] * cycMults[i]) - (phi[i] - phiMean);
            stations[i].lift    = (((clMean + (BLADE_LIFT_SLOPE * dAlpha)) * qShare) + clRise) * bladeDynPressure;
            stations[i].qShare  = qShare;
            stations[i].dPhi    = phi[i] - phiMean;
            shift               = shift + ((((clMean + clRise) * bladeDynPressure) - stations[i].lift) / 4.0);
        }
        for (int i = 0; i < 4; ++i) {
            stations[i].lift = ((stations[i].lift + shift) * gndEffScalar) + (tandemLiftCoef * bladeDynPressure * cycMults[i]);
        }
        return stations;
    };

    //Flap - the disc's coning and two tilts where each blade's lift moment about its hinge meets its spin pull and the
    //airframe's turning, solved every frame from last frame's
    Flap flap{0.0, 0.0, 0.0};
    Flap rate{0.0, 0.0, 0.0};
    if (isMain && omega > 1.0 && flapI > 0.0) {
        flap = flapWas;
        const auto flapResidual = [&](const Flap& f) {
            const Flap fr = flapRates(f);
            const std::array<Station, 4> stations = bladeLifts(f, fr);
            double m0  = 0.0;
            double m1c = 0.0;
            double m1s = 0.0;
            for (int i = 0; i < 4; ++i) {
                const double m = (stations[i].lift * (bladeRad_75 - hinge)) + ((flapI + (hinge * flapS)) * frames[i].gyro);
                m0  = m0  + (m / 4.0);
                m1c = m1c + ((m * cosPsi[i]) / 2.0);
                m1s = m1s + ((m * sinPsi[i]) / 2.0);
            }
            return Flap{(flapK * flapLb2 * rad(f[0])) + (flapS * GRAVITY) - m0,
                        (flapK * (flapLb2 - 1.0) * rad(f[1])) + (2.0 * flapI * omega * fr[2]) - m1c,
                        (flapK * (flapLb2 - 1.0) * rad(f[2])) - (2.0 * flapI * omega * fr[1]) - m1s};
        };
        //Cramer's rule on J dx = -r0, J's columns the three unknowns
        const auto det = [](const Flap& a, const Flap& b, const Flap& c) {
            return (a[0] * ((b[1] * c[2]) - (b[2] * c[1]))) - (b[0] * ((a[1] * c[2]) - (a[2] * c[1]))) + (c[0] * ((a[1] * b[2]) - (a[2] * b[1])));
        };
        for (int it = 1; it <= 6; ++it) {
            const Flap r0 = flapResidual(flap);
            std::array<Flap, 3> j{};
            for (int k = 0; k < 3; ++k) {
                Flap fp = flap;
                fp[k]   = fp[k] + 0.001;
                const Flap rp = flapResidual(fp);
                for (int m = 0; m < 3; ++m) j[k][m] = (rp[m] - r0[m]) / 0.001;
            }
            const double d = det(j[0], j[1], j[2]);
            if (std::abs(d) < 1e-9) break;
            const Flap rhs{-r0[0], -r0[1], -r0[2]};
            const Flap dx{det(rhs, j[1], j[2]) / d, det(j[0], rhs, j[2]) / d, det(j[0], j[1], rhs) / d};
            double most = 0.0;
            for (int k = 0; k < 3; ++k) {
                const double move = std::min(std::max(dx[k], -5.0), 5.0);
                flap[k] = flap[k] + move;
                most    = std::max(most, std::abs(move));
            }
            if (most < 0.0001) break;
        }
        if (mathIsInf(flap[0]) || mathIsInf(flap[1]) || mathIsInf(flap[2])) flap = {0.0, 0.0, 0.0};
        rate = flapRates(flap);
        //A trim solve leaves the disc as it found it
        if (!heli.trim.trimSolving) {
            runtime.flapAngles  = flap;
            runtime.flapSettled = true;
        }
    }
    const std::array<Station, 4> stations = bladeLifts(flap, rate);

    double rotorThrust = 0.0;
    double reacTorque  = 0.0;
    for (int i = 0; i < 4; ++i) {
        const Frame& frame     = frames[i];
        const Station& station = stations[i];
        //Build the thrust position, flapped about its hinge
        const Vec3 bladeDir       = mathVectorRotateAroundAxis(frame.locR, frame.locF, station.beta);
        const Vec3 bladeThrustPos = pos + (frame.locR * hinge) + (bladeDir * (bladeRad_75 - hinge));

        //Total rotor torque - drag brakes the rotor, upflow in a descent drives it
        const double bladeDrag = dragCoef * bladeDynPressure * dragMults[i] * bladeScalar;
        rotorTorque = rotorTorque + (bladeDrag * bladeRad_75);
        reacTorque  = reacTorque  + (bladeDrag * bladeRad_75 * rotor.reacTqScalar);
        if (isMain) {
            const double upflow = std::max(-velZ, 0.0);
            rotorTorque         = rotorTorque - (autoTorque * upflow * (1.0 - collOutput) * bladeScalar);
        }

        //Lift across the blade's own airflow
        const Vec3 liftDir         = (station.n * cosDeg(station.dPhi)) - (frame.trav * sinDeg(station.dPhi));
        const Vec3 bladeLiftVector = liftDir * (station.lift * bladeScalar);
        rotorThrust                = rotorThrust + (station.lift * bladeScalar);
        //Build the drag vector - in the mast's plane, at the blade's 75% point about the mast: the rotor's torque
        //reaches the airframe about the mast, whatever the disc's tilt
        const Vec3 bladeDragVector = frame.locF * (-bladeDrag * station.qShare * torqueSign * rotor.reacTqScalar);

        //Thrust acts at the thrust position, drag at the drag position
        utilAddForce(heli, bladeLiftVector, bladeThrustPos);
        utilAddForce(heli, bladeDragVector, frame.point);

        //Only the blade's pull at its hinge reaches the hub: the share of its lift that turns the blade itself does not.
        //A couple about the blade's flap axis, no net force
        Vec3 hubCouple{0.0, 0.0, 0.0};
        if (isMain) {
            const double moving = (((2.0 * omega * rate[2]) - (omega * omega * rad(flap[1]))) * cosPsi[i])
                                - (((2.0 * omega * rate[1]) + (omega * omega * rad(flap[2]))) * sinPsi[i]);
            const double pull   = station.lift - (flapS * moving) + ((flapS + (hinge * bladeMass)) * frame.gyro);
            hubCouple           = uVec * (((hinge * pull) - (bladeRad_75 * station.lift)) * bladeScalar);
            utilAddForce(heli, hubCouple, pos + frame.locR);
            utilAddForce(heli, hubCouple * -1.0, pos);
        }
        if (logForces) {
            const std::string name = logName + " blade " + std::to_string(i);
            heli.dbgForces.push_back({name, bladeLiftVector, bladeThrustPos - heliCom});
            heli.dbgForces.push_back({name, bladeDragVector, frame.point - heliCom});
            if (isMain) {
                heli.dbgForces.push_back({name, hubCouple, (pos + frame.locR) - heliCom});
                heli.dbgForces.push_back({name, hubCouple * -1.0, pos - heliCom});
            }
        }
    }

    runtime.rtrThrust = rotorThrust;

    //The pack's side force correction - a share, by airspeed, of the torque on the airframe over the rotor's radius, to the
    //retreating side. It balances the tail rotor's push, which goes with that torque. A force only:
    //no torque, it pushes without rolling the aircraft
    if (!rotor.sideForceCorrection.empty()) {
        const Vec3 sideForce = (rVec * ((dir == CW) ? 1.0 : -1.0))
                             * (mathLinearInterp(rotor.sideForceCorrection, velXY)[1] * (reacTorque / bladeRadius));
        utilAddForce(heli, sideForce, pos, false);
        if (logForces) heli.dbgForces.push_back({logName + " side force", sideForce, Vec3{}});
    }

    //A separated blade's centrifugal pull is unopposed
    Vec3 imbalance{0.0, 0.0, 0.0};
    if (separated > 0) {
        const double pull = bladeMass * (bladeRadius * BLADE_CG_FRACTION) * (omega * omega);
        for (std::size_t b = 0; b < blades.size(); ++b) {
            if (blades[b].failureMode == BLADE_SEPARATED) {
                const Vec3 radial = mathVectorRotateAroundAxis(rVec, uVec, azimuth + (b * 360.0 / numBlades));
                imbalance = imbalance - (radial * pull);
            }
        }
        utilAddForce(heli, imbalance, pos);
        if (logForces) heli.dbgForces.push_back({logName + " imbalance", imbalance, pos - heliCom});
    }
    runtime.rtrImbalance = vectorMagnitude(imbalance);

    simpleRotorTorque(heli, rotorIndex, rotorTorque, gearRatio, numBlades - separated, bladeMass, bladeRadius,
        rotor.torqueTau, deltaTime, destroyed);
}

}
