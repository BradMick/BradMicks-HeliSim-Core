/* ----------------------------------------------------------------------------
Function: simpleRotor

Description:
    Simple rotor provides a simple, grounded in reality simulation of a
    helicopters rotor. Translational Lift, Ground Effect and Vortex Ring State
    are all simulated.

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
    const int dir             = rotor.dir;
    const double numBlades    = rotor.numBlades;
    const double gearRatio    = rotor.gearRatio;
    const double bladeRadius  = rotor.bladeRadius;
    const double bladeMass    = rotor.bladeMass;
    const double coneAngle    = rotor.coneAngle;

    //Delta time
    const double deltaTime = heli.state.deltaTime;

    //Control outputs
    const SimpleRotorControls controls = simpleRotorControl(heli, rotorIndex, rotor);
    const double collOutput = controls.collOutput;

    //Disc tilt - the LCT is longitudinal cyclic, - forward as rotation[]
    const double flapLon = mathLinearInterpFromCenter(-1, 1, controls.pitchOutput, rotor.pitchFlapMin, rotor.pitchFlapMid, rotor.pitchFlapMax)
                         - controls.lctOutput;
    double flapLat       = mathLinearInterpFromCenter(-1, 1, controls.rollOutput, rotor.rollFlapMin, rotor.rollFlapMid, rotor.rollFlapMax);
    //Tandem yaw is lateral cyclic too - it tilts the disc through the same range, on top of roll's
    flapLat              = flapLat + mathLinearInterpFromCenter(-1, 1, controls.tandemYawOutput, rotor.rollFlapMin, rotor.rollFlapMid, rotor.rollFlapMax);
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

    //Rotor cone angle
    const double collCone = collOutput * coneAngle;

    //Table key - the control through the rotor's optional controlMap, which shapes the response
    //between the table's rows. Cone, autorotation and mixing still see the control itself.
    const double tableKey = rotor.controlMap.empty() ? collOutput : mathLinearInterp(rotor.controlMap, collOutput)[1];

    //Gross weight over the weight the tables were fitted at, and the air they were fitted in - sea level,
    //15 C - over the air it is flown in: a rotor is loaded by its weight over the density it carries it
    //in, so thin air counts as weight. 1.0 where the pack names no fitted weight.
    const double fitGrossMass = heli.fitGrossMass;
    const double weightRatio  = (fitGrossMass > 0.0) ? (heli.mass.gwt / fitGrossMass) * (ISA_STD_DAY_AIR_DENSITY / airDensity) : 1.0;

    //Blade lift coefficient - the same at all four positions. Air down through a lifting rotor's disc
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

    //Damping's lift, a blade's. A main rotor's is what holds the fitted weight level, whatever the collective, so the
    //stick turns the aircraft as fast at any power. It grows with the g the rotor pulls over 1, then falls off: dig in.
    double dampLift = std::abs(liftCoef * bladeDynPressure * bladeScalar);
    if (type == MAIN) {
        const double gwt       = std::max(heli.mass.gwt, 1.0);
        const double mains     = static_cast<double>(std::count_if(heli.simpleRotors.begin(), heli.simpleRotors.end(),
            [](const SimpleRotor& each) { return each.type == MAIN; }));
        const double nr        = (rpm * gearRatio) / heli.engDesignRpm;
        const double levelLift = GRAVITY / (4.0 * mains);
        const double rotorG    = (dampLift * std::max(viScalar, 1.0) * gndEffScalar) / (gwt * levelLift);
        const double digIn     = (std::max(rotorG, 1.0) - 1.0) / ROTOR_DAMP_G_PEAK;
        dampLift               = ((fitGrossMass > 0.0) ? fitGrossMass : gwt) * levelLift
                               * (airDensity / ISA_STD_DAY_AIR_DENSITY) * (nr * nr)
                               * (1.0 + (ROTOR_DAMP_G_GAIN * digIn * std::exp(1.0 - digIn)));
    }

    //Flap back - the disc tilts aft with speed and sideways with coning, main rotors only
    double lonTilt = flapLon;
    double latTilt = flapLat;
    if (type == MAIN && tipVel > 1.0) {
        const double mu          = velXY / tipVel;
        const double windAzimuth = (velXY > 0.01) ? atan2Deg(velX, velY) : 0.0;
        //Induced velocity - momentum theory on this rotor's thrust
        const double thrust      = std::abs(4.0 * liftCoef * bladeDynPressure * bladeScalar * viScalar);
        double vi                = 0.0;
        if (thrust > 0.0) {
            const double vh2 = thrust / (2.0 * airDensity * rotorArea);
            vi               = std::sqrt(vh2);
            for (int n = 1; n <= 30; ++n) {
                const double vt = std::sqrt((velXY * velXY) + ((velZ + vi) * (velZ + vi)));
                vi              = (0.5 * vi) + (0.5 * (vh2 / std::max(vt, 0.5)));
            }
        }
        const double lambda = (velZ + vi) / tipVel;
        const double theta0 = rad(collOutput * BLADE_PITCH_RANGE);
        //Aft, away from the relative wind
        const double a1     = deg(mu * (((8.0 / 3.0) * theta0) - (2.0 * lambda)) / (1.0 - (0.5 * mu * mu)));
        //Lateral - toward the advancing side: counter-clockwise leans right (Padfield 4.2), clockwise left
        const double b1     = ((4.0 / 3.0) * mu * collCone / (1.0 + (0.5 * mu * mu))) * ((dir == CW) ? 1.0 : -1.0);
        lonTilt             = lonTilt + (b1 * sinDeg(windAzimuth)) - (a1 * cosDeg(windAzimuth));
        latTilt             = latTilt + (b1 * cosDeg(windAzimuth)) + (a1 * sinDeg(windAzimuth));
    }

    //Disc frame - the whole disc tilts: longitudinal about the lateral axis, then lateral about
    //the tilted forward axis
    Vec3 discUVec       = mathVectorRotateAroundAxis(uVec, rVec, lonTilt);
    const Vec3 discFVec = mathVectorRotateAroundAxis(fVec, rVec, lonTilt);
    discUVec            = mathVectorRotateAroundAxis(discUVec, discFVec, latTilt);
    const Vec3 discRVec = mathVectorRotateAroundAxis(rVec, discFVec, latTilt);

    //Blade frames in the tilted disc, lift coned along the blade, and each blade's axial flow along
    //its own lift - per-blade inflow. The airframe's turning moves each blade through the air at its own point: kept
    //apart, it damps a pitching or rolling airframe
    const double thrustSign = (liftCoef < 0) ? -1.0 : 1.0;
    struct BladeFrame { Vec3 liftDir; Vec3 bladeThrustPos; };
    std::array<BladeFrame, 4> bladeFrames;
    std::array<double, 4> bladeInflow{};
    std::array<double, 4> bladeTurnInflow{};
    for (int i = 0; i < 4; ++i) {
        const double psi          = i * 90.0;
        const Vec3 locRVec        = mathVectorRotateAroundAxis(discRVec, discUVec, psi);
        const Vec3 locFVec        = mathVectorRotateAroundAxis(discFVec, discUVec, psi);
        const Vec3 liftDir        = mathVectorRotateAroundAxis(discUVec, locFVec, collCone);
        const Vec3 bladeOffset    = mathVectorRotateAroundAxis(locRVec * bladeRadius, locFVec, collCone);
        const Vec3 bladeThrustPos = pos + (bladeOffset * 0.75);
        const Vec3 turnVel        = vectorCrossProduct(angVelModel, bladeThrustPos - heliCom);
        bladeFrames[i]     = {liftDir, bladeThrustPos};
        bladeInflow[i]     = -(((vectorDotProduct(velModel, liftDir) * thrustSign) - axialVel) / VEL_VRS);
        bladeTurnInflow[i] = vectorDotProduct(turnVel, liftDir) / VEL_VRS;
    }
    //Average held to the hub's
    double inflowMean = 0.0;
    for (const double inflow : bladeInflow) inflowMean = inflowMean + inflow;
    inflowMean = inflowMean / 4;
    double turnInflowMean = 0.0;
    for (const double inflow : bladeTurnInflow) turnInflowMean = turnInflowMean + inflow;
    turnInflowMean = turnInflowMean / 4;

    //Cyclic lift coefficients fade with collective, down to a floor - 1.0 where the pack declares none
    const std::vector<double>& cyclicFade = heli.cyclicFade;
    const double cyclicScale = cyclicFade.empty() ? 1.0
        : mathLinearInterp(InterpPair{{{cyclicFade[1], cyclicFade[0]}, {cyclicFade[2], 1.0}}}, heli.input.collectiveOutput)[1];
    //The cyclic's lift coefficient change - the stick times its coefficient, which the tables give by collective and
    //airspeed, a grid for each side of the stick. The disc's tilt goes with the thrust; these make up what it does not give
    double rollLift  = 0.0;
    double pitchLift = 0.0;
    if (type == MAIN) {
        rollLift  = controls.rollOutput  * mathLinearInterp2D(rotor.rollLiftCoefTable[(controls.rollOutput > 0.0) ? 1 : 0],   collOutput, velXY) * cyclicScale;
        pitchLift = controls.pitchOutput * mathLinearInterp2D(rotor.pitchLiftCoefTable[(controls.pitchOutput > 0.0) ? 1 : 0], collOutput, velXY) * cyclicScale;
    }
    //The stick's tilt turns the aircraft by the thrust, which comes and goes with the collective and the g. What the thrust is off
    //the weight's, the blades make up, so the stick answers the same unloaded, in a pull and with the collective down. Only for the
    //tilt past the trim's: made up for the trim's too, a bump that adds g is not pushed back, and the nose wanders hands off
    if (type == MAIN && heli.controlScheme == CONVENTIONAL && bladeDynPressure > 0.0) {
        const double mains     = static_cast<double>(std::count_if(heli.simpleRotors.begin(), heli.simpleRotors.end(),
            [](const SimpleRotor& each) { return each.type == MAIN; }));
        const double nr        = (rpm * gearRatio) / heli.engDesignRpm;
        const double levelLift = (heli.mass.gwt * GRAVITY / mains) * (nr * nr);
        const double lift      = 4.0 * liftCoef * bladeDynPressure * bladeScalar * viScalar * gndEffScalar;
        const double hubArm    = vectorDotProduct(pos - heliCom, uVec);
        const double tiltCoef  = ((levelLift - lift) * hubArm) / (2.0 * bladeRad_75 * bladeDynPressure * bladeScalar)
                               * ((lift > levelLift) ? ROTOR_TILT_LOADED_SHARE : 1.0);
        const double trimLon   = mathLinearInterpFromCenter(-1, 1, heli.fmc.forceTrimPosPitch, rotor.pitchFlapMin, rotor.pitchFlapMid, rotor.pitchFlapMax);
        const double trimLat   = mathLinearInterpFromCenter(-1, 1, heli.fmc.forceTrimPosRoll, rotor.rollFlapMin, rotor.rollFlapMid, rotor.rollFlapMax);
        rollLift               = rollLift  + (tiltCoef * (sinDeg(flapLat) - sinDeg(trimLat)) * cyclicScale);
        pitchLift              = pitchLift + (tiltCoef * (sinDeg(flapLon) - sinDeg(trimLon)) * cyclicScale);
    }

    //Blade drag coefficient - the same at all four positions
    const double dragCoef = mathLinearInterp2D(rotor.dragCoefTable, tableKey, velXY);

    double rotorThrust = 0.0;
    double reacTorque  = 0.0;
    for (int i = 0; i < 4; ++i) {
        const double psi = i * 90.0;
        const BladeFrame& frame = bladeFrames[i];

        //Blade lift
        double bladeLift = ((liftCoef * liftMults[i]) + (pcLiftCoef * pcShares[i])) * bladeDynPressure;
        bladeLift        = bladeLift * bladeScalar;
        const double bladeDampLift = dampLift * (liftMults[i] + pcShares[i]);

        //Differential lift from the controls, mixed for the control scheme
        const LiftCoefDelta delta   = simpleRotorGetLiftCoefDelta(heli, rotor, psi, controls, rollLift, pitchLift);
        const double liftCoefDelta  = delta.rollLiftCoef + delta.pitchLiftCoef;
        double bladeLiftDelta       = liftCoefDelta * bladeDynPressure * cycMults[i];
        bladeLiftDelta              = bladeLiftDelta * bladeScalar;

        //Blade drag
        double bladeDrag      = dragCoef * bladeDynPressure * dragMults[i];
        bladeDrag             = bladeDrag * bladeScalar;

        //Total rotor torque - drag brakes the rotor, upflow in a descent drives it
        rotorTorque = rotorTorque + (bladeDrag * bladeRad_75);
        reacTorque  = reacTorque  + (bladeDrag * bladeRad_75 * rotor.reacTqScalar);
        if (type == MAIN) {
            const double upflow = std::max(-velZ, 0.0);
            rotorTorque         = rotorTorque - (autoTorque * upflow * (1.0 - collOutput) * bladeScalar);
        }


        //Build the lift vector
        bladeLift                  = (bladeLift * (viScalar + bladeInflow[i] - inflowMean) * gndEffScalar)
                                   + (bladeDampLift * (bladeTurnInflow[i] - turnInflowMean)) + bladeLiftDelta;
        const Vec3 bladeLiftVector = frame.liftDir * bladeLift;
        rotorThrust                = rotorThrust + bladeLift;
        //Build the drag vector - in the mast's plane, at the blade's 75% point about the mast: the rotor's torque
        //reaches the airframe about the mast, whatever the disc's tilt
        const Vec3 bladeDragPos    = pos + (mathVectorRotateAroundAxis(rVec, uVec, psi) * bladeRad_75);
        const Vec3 bladeDragVector = mathVectorRotateAroundAxis(fVec, uVec, psi) * (-bladeDrag * torqueSign * rotor.reacTqScalar);

        //Thrust acts at the thrust position, drag at the drag position
        utilAddForce(heli, bladeLiftVector, frame.bladeThrustPos);
        utilAddForce(heli, bladeDragVector, bladeDragPos);
        if (logForces) {
            const std::string name = logName + " blade " + std::to_string(i);
            heli.dbgForces.push_back({name, bladeLiftVector, frame.bladeThrustPos - heliCom});
            heli.dbgForces.push_back({name, bladeDragVector, bladeDragPos - heliCom});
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
                const Vec3 radial = mathVectorRotateAroundAxis(discRVec, discUVec, azimuth + (b * 360.0 / numBlades));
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
