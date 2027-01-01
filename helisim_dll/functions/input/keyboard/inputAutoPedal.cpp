/* ----------------------------------------------------------------------------
Function: inputAutoPedal

Description:
    Auto pedal - an input assist that works the pedals for the pilot, like a pilot's feet.

    Four regimes, selected by hysteresis:
        TAXI (on the wheels) - the air's loops: under the hover gate, hold HEADING as the hover
                               does, against the torque as the collective comes up, so the
                               aircraft rolls straight on a castoring tail wheel; above it, the
                               nose on the direction of travel, as nose-to-tail does. In and out
                               on the squat switch.
        HDG  (hover)        - hold HEADING (deg); the ball is meaningless without airflow
        NTT  (accel, <50ft) - NOSE-TO-TAIL: drive the ground track's angle off the nose to zero
        AERO (>50ft AGL)    - AERODYNAMIC: drive lateral accel (beta_g) to zero, ball centred;
                              on Core's rigid body the row's kd is pedal per deg/s of yaw rate. A pull
                              or a push moves the ball with no slip there, the rotor's side force going
                              with its thrust, so away from 1 g the ball is not steered by: the nose is
                              kept on the slip it had in trim, on the nose-to-tail row's kp

    The foot moves at a pilot's pace - brisk for a nudge, faster the further it has to go, a
    full stroke in about a second - and stops on the pedal without overshooting. It is the
    pedal: a held pedal asks for a rate of yaw (inputRateCommand) and the foot
    strokes toward the pedal that gives it.

    In the hover it turns as the proportional collective climbs. A held pedal asks for a rate of yaw that
    eases in at AUTOPEDAL_TURN_ACC, and the foot goes to the pedal that balances it
    (bmkhs_fnc_inputTurnPedal), with what the SAS is taking out. Let go, the rate eases out and the
    heading is held where the turn stops: under AUTOPEDAL_HDG_SETTLE_DPS, or slow and no longer slowing.
    Against the torque it asks for no more than the engines have room for (bmkhs_fnc_inputPowerRoom).

    On the wheels a released foot goes to the pedal that stops the yaw, and the heading is held with
    the foot on it and the yaw stopped, or AUTOPEDAL_TAXI_STOP_TIME after the release. An
    analog pedal springing back faster than a foot moves is a release, the same as a key.

    The foot works the primary pedal. Settled with the pedal released, its position becomes the
    yaw trim, so another crew member takes the controls without a jump, and the pedal that holds
    the heading: turns are made from it, and in the hover the hold starts on it.

    In the hover a key's tap moves the heading held by AUTOPEDAL_TAP_DEG; held past
    AUTOPEDAL_TAP_TIME it is a turn.

    The collective feeds the pedal forward, the pack's autoPedalCollective[]: the foot moves with the
    lever, against the main rotor's torque, so the nose is not waited for. It fades out as the aircraft
    accelerates, to nothing at the row's speed, and washes back in as it slows to the hover, the lever
    moving or not. The loops carry the rest of the pedal.

    On skids nothing holds a heading: the foot is on the collective's pedal.

    On the wheels a held pedal asks one steady rate, the pack's autoPedalTaxiRate, with no tap - a
    pilot taxis on one smooth rate of turn. Held through lift-off it is a rolling takeoff, as the forward
    key's: the rate command blends it from that rate into the air's by AUTOTAXI_BLEND_FT, until
    then or the wheels. Lifting off with no pedal held, the air's rates.

    On the wheels the foot works harder and faster - AUTOPEDAL_TAXI_FOOT_GAIN at static load, by
    weight on wheels: its loops, its ease and its pace. There the pedal turns the aircraft about a
    third as hard as in the hover, and a castoring tail wheel leaves it none of the yaw damping the
    airframe has in the air.

Parameters:
    heli           - The helicopter [Heli]
    deltaTime      - Frame time [Number]
    pedalLeftRight - Pilot's pedal [Number]
    climbShare     - Climbing out of a rolling takeoff, a held key's share of its rate, by height [Number]

Returns:
    The foot's pedal, as inputFromTrim takes it: from the yaw trim, -1..1 [Number]
---------------------------------------------------------------------------- */
#include "functions/input/input.h"

#include "functions/core/core.h"
#include "functions/core/core.hpp"
#include "functions/pid/pid.h"
#include "functions/rotor/rotor.hpp"
#include "functions/util/util.h"

#include <algorithm>
#include <cmath>

namespace bmkhs {

double inputAutoPedal(Heli& heli, double deltaTime, double pedalLeftRight, double climbShare) {
    Input& input = heli.input;
    Fmc& fmc     = heli.fmc;
    Pid& pidAutoPedalHdg  = fmc.pid_autoPedalHdg;
    Pid& pidAutoPedalNtt  = fmc.pid_autoPedalNtt;
    Pid& pidAutoPedalAero = fmc.pid_autoPedalAero;

    double hdgOut     = 0.0;
    double nttOut     = 0.0;
    double aeroOut    = 0.0;
    double taxiOut    = 0.0;
    const double curHdg = heli.sim.direction;
    double desiredHdg   = input.autoPedalHdg;

    //Use the RAW radar altitude - the displayed one is rounded to 10ft above 50ft.
    const double radAltRaw = heli.state.radAlt * METERS_TO_FEET;

    //FORWARD speed, not ground speed - a sideways hover drift is not the aircraft leaving the hover.
    const double velFwd = heli.state.velModelSpaceNoWind.y;

    //Regime, with hysteresis so the boundary cannot chatter. Only the active PID runs;
    //the idle ones are held reset so nothing winds up while contributing nothing.
    AutoPedalRegime regime = input.autoPedalRegime;
    //TAXI <-> the air, on the squat switch. Weight on wheels needs wheels; a skid aircraft never taxis.
    //Off the wheels it lands in the regime the speed says - HDG from a hover lift-off, NTT from a roll.
    const bool wheels   = heli.suspension.numWheels > 0;
    const bool onGround = stateOnGround(heli);
    const bool onWheels = wheels && onGround;
    //Leaving the wheels with a pedal held is a rolling takeoff, until AUTOTAXI_BLEND_FT or the wheels
    const bool climb = !onWheels && radAltRaw < AUTOTAXI_BLEND_FT
        && (input.autoPedalClimb || (regime == AutoPedalRegime::taxi && std::abs(pedalLeftRight) >= RATECMD_DEADBAND));
    input.autoPedalClimb = climb;
    if (regime != AutoPedalRegime::taxi && onWheels) {
        regime = AutoPedalRegime::taxi;
        pidReset(pidAutoPedalHdg);
        pidReset(pidAutoPedalNtt);
        pidReset(pidAutoPedalAero);
    }
    if (regime == AutoPedalRegime::taxi && !onWheels) {
        regime = (velFwd >= AUTOPEDAL_NTT_SPD) ? AutoPedalRegime::ntt : AutoPedalRegime::hdg;
        pidReset(pidAutoPedalHdg);
        pidReset(pidAutoPedalNtt);
    }
    //The hover gate and the regime switch are the SAME threshold, or nothing works in between.
    if (regime == AutoPedalRegime::hdg && velFwd >= AUTOPEDAL_NTT_SPD) {
        regime = AutoPedalRegime::ntt;
        pidReset(pidAutoPedalHdg);
    }
    if ((regime == AutoPedalRegime::ntt || regime == AutoPedalRegime::aero) && velFwd < AUTOPEDAL_NTT_SPD) {
        regime = AutoPedalRegime::hdg;
        pidReset(pidAutoPedalNtt);
        pidReset(pidAutoPedalAero);
    }
    //NTT <-> AERO - ball only when high AND fast
    const double gsKts = heli.state.gndSpeed * MPS_TO_KNOTS;
    if (regime == AutoPedalRegime::ntt && radAltRaw > AUTOPEDAL_AERO_IN_FT && gsKts > AUTOPEDAL_AERO_IN_KTS) {
        regime = AutoPedalRegime::aero;
        pidReset(pidAutoPedalNtt);
    }
    if (regime == AutoPedalRegime::aero && (radAltRaw < AUTOPEDAL_AERO_OUT_FT || gsKts < AUTOPEDAL_AERO_OUT_KTS)) {
        regime = AutoPedalRegime::ntt;
        pidReset(pidAutoPedalAero);
    }
    input.autoPedalRegime = regime;
    if (regime != AutoPedalRegime::aero) input.autoPedalPath.reset();

    //On skids nothing holds a heading
    const bool onSkids = onGround && !wheels && regime == AutoPedalRegime::hdg;

    //The collective's pedal, + right: from flat pitch's, against the main rotor's torque, fading out with forward speed
    double feed = 0.0;
    //The way the pedal goes against the torque
    const auto main       = std::find_if(heli.rotors.begin(), heli.rotors.end(), [](const Rotor& r) { return r.type != TAIL; });
    const double feedSide = (main != heli.rotors.end() && main->dir == CW) ? 1.0 : -1.0;
    if (input.autoPedalFeedGain != 0.0 && input.autoPedalFeedSpd > 0.0) {
        feed = (input.autoPedalFeedFlat + (feedSide * input.autoPedalFeedGain * input.collectiveOutput)) * mathLinearInterp(InterpPair{{{0.0, 1.0}, {input.autoPedalFeedSpd, 0.0}}}, velFwd)[1];
        feed = std::clamp(feed, -1.0, 1.0);
    }
    //What it has moved since the last frame: nothing when the feet have just taken the pedals
    const double feedMove = onWheels ? 0.0 : feed - input.autoPedalFeed.value_or(feed);
    input.autoPedalFeed   = feed;

    const double yawRate = deg(heli.state.angVelModelSpace.z);
    if (deltaTime > 0.0) {
        input.autoPedalSlowing += (((std::abs(input.autoPedalYawPrev) - std::abs(yawRate)) / deltaTime) - input.autoPedalSlowing) * std::min(deltaTime / 0.25, 1.0);
    }
    input.autoPedalYawPrev = yawRate;
    double ftYaw         = fmc.forceTrimPosYaw;
    double pos           = input.autoPedalPos;
    //The pedal that holds the heading and the one the running loop carries move with it
    double trim          = std::clamp(input.autoPedalTrim + feedMove, -1.0, 1.0);
    input.autoPedalTrim  = trim;
    for (Pid* pid : {&pidAutoPedalHdg, &pidAutoPedalNtt, &pidAutoPedalAero}) {
        if (pid->prevError && pid->ki != 0) {
            pid->integral = std::clamp(pid->integral + feedMove / pid->ki, -pid->ki_clamp, pid->ki_clamp);
        }
    }

    //The pedal a turn in the hover takes: the one that balances the rate asked for, and AUTOPEDAL_TURN_GAIN times that for what the nose is off it
    const auto turning = [&]() -> double {
        const double yawRateHold = input.rateCommandYaw.rateHold;
        if (yawRateHold <= 0.0) return trim;
        return std::clamp(trim + std::abs(input.autoPedalOver) * ((input.autoPedalAsk + (AUTOPEDAL_TURN_GAIN * (input.autoPedalAsk - yawRate))) / yawRateHold), -1.0, 1.0);
    };

    //The foot's gain, by weight on wheels, so the gain is continuous through the switch: 1 as the wheel lifts and in the air
    const double footGain = wheels ? 1.0 + ((AUTOPEDAL_TAXI_FOOT_GAIN - 1.0) * inputWeightOnWheels(heli)) : 1.0;

    //On the pedals - unless the pedal is springing back faster than a foot moves
    const double raw        = std::abs(input.inputPedalBind);
    const double rawPrev    = input.autoPedalRawPrev;
    const bool sprungPrev   = input.autoPedalSprung;
    const bool onPedals     = raw > 0.01;
    bool sprung             = onPedals && sprungPrev;
    if (onPedals) {
        if (raw > rawPrev) sprung = false;                                          //pushing again
        if (rawPrev - raw > AUTOPEDAL_FOOT_RATE_MAX * deltaTime) sprung = true;     //spring, not a foot
    }
    input.autoPedalRawPrev = raw;
    input.autoPedalSprung  = sprung;
    bool engaged          = onPedals && !sprung;
    const bool wasEngaged = rawPrev > 0.01 && !sprungPrev;

    //A key's tap in the hover: the hold keeps the foot, and the heading it holds moves
    const double keyTimePrev = input.autoPedalKeyTime;
    const double keyTime     = engaged ? keyTimePrev + deltaTime : 0.0;
    input.autoPedalKeyTime   = keyTime;
    if (engaged && keyTime <= AUTOPEDAL_TAP_TIME && input.pedalScheme == PedalScheme::kbGamepad
        && regime == AutoPedalRegime::hdg && !onGround && pedalLeftRight != 0.0) {
        engaged = false;
        if (keyTimePrev == 0.0) {
            input.autoPedalTapDeg = input.autoPedalTapDeg + (AUTOPEDAL_TAP_DEG * ((pedalLeftRight < 0.0) ? -1.0 : 1.0));
        }
    }

    //In the hover a held pedal asks for a rate of yaw, a mouse's travel its share of it, eased in and, let go, eased out. Against the
    //torque it eases in by the room the engines have, and back out of it short of their limit, so the height is not paid for the turn
    const double turn = (engaged && pedalLeftRight != 0.0 && regime == AutoPedalRegime::hdg && !onGround && !climb) ? ((pedalLeftRight > 0.0) ? 1.0 : -1.0) : 0.0;
    if (regime != AutoPedalRegime::hdg || onGround) {
        input.autoPedalAsk = 0.0;
    } else {
        const double yawRateHold = input.rateCommandYaw.rateHold;
        if (turn != 0.0 && turn != input.autoPedalTurn) input.autoPedalOver = (yawRateHold > 0.0) ? inputTurnPedal(heli, turn * yawRateHold) - trim : 0.0;
        const double want  = (turn != 0.0) ? std::clamp(pedalLeftRight, -1.0, 1.0) * yawRateHold : 0.0;
        const double ease  = AUTOPEDAL_TURN_ACC * deltaTime;
        double step        = std::clamp(want - input.autoPedalAsk, -ease, ease);
        const double spare = (input.propCollRoom - AUTOPEDAL_TURN_ROOM) / (1.0 - AUTOPEDAL_TURN_ROOM);
        //Stopping a turn the other way takes the same pedal: slower near the limit, but it always stops
        if (step * feedSide > 0.0) step *= (input.autoPedalAsk * feedSide < 0.0) ? std::clamp(input.propCollRoom / AUTOPEDAL_STOP_ROOM, AUTOPEDAL_TURN_STOP, 1.0) : std::clamp(spare, 0.0, 1.0);
        if (spare < 0.0 && input.autoPedalAsk * feedSide > 0.0) step = -feedSide * std::min(ease * std::min(-spare, 1.0), std::abs(input.autoPedalAsk));
        input.autoPedalAsk += step;
    }
    input.autoPedalTurn = turn;

    //A turn let go with the ball steering: the loop starts from the pedal held before it
    const bool letGo = wasEngaged && !engaged && regime == AutoPedalRegime::aero;

    //The setpoint tracks the aircraft while the pilot is on the pedals, on skids, and at any speed above the
    //hover gate - there the slip channels own the axis. Otherwise the heading holds.
    if (engaged || onSkids || velFwd > AUTOPEDAL_NTT_SPD) {
        desiredHdg = heli.sim.direction;
        input.autoPedalHdg      = desiredHdg;
        input.autoPedalHdgSet   = !engaged && !onSkids;     //slowing into the hover holds at once
        input.autoPedalEaseTime = 0.0;
        input.autoPedalTapDeg   = 0.0;
        //The pedal that holds the heading: off the pedals the foot's; on the wheels the foot's as a press starts; on
        //skids the collective's. In the air a press leaves it - the settled foot sets it below, and with the ball
        //steering that alone does: a second press starts from the same pedal as the first
        if (onSkids || (!sprung && regime != AutoPedalRegime::aero && (!onPedals || (!wasEngaged && onGround)))) {
            //On the skids the collective's pedal is only what holds the torque: centered until the lever asks for that
            trim = !onSkids ? pos : (feedSide < 0.0) ? std::min(feed, 0.0) : std::max(feed, 0.0);
            input.autoPedalTrim = trim;
        }
    } else {
        if (!input.autoPedalHdgSet) {
            //Released: on the wheels the foot is easing the turn to a stop, in the hover it is catching the nose
            const double feel   = onWheels ? std::clamp(trim - AUTOPEDAL_FEEL * footGain * yawRate, -1.0, 1.0) : turning();
            const bool slow     = std::abs(yawRate) < AUTOPEDAL_HDG_SETTLE_DPS && input.autoPedalAsk == 0.0;
            const bool arrived  = std::abs(pos - feel) < AUTOPEDAL_FOOT_ARRIVED;
            const double easing = input.autoPedalEaseTime + deltaTime;
            input.autoPedalEaseTime = easing;
            //Hold where the turn stopped. In the hover: the yaw stopped, or slow and no longer slowing on a trim that is a little off.
            //On the wheels both - or a turn that pedal has not stopped by AUTOPEDAL_TAXI_STOP_TIME is held where it is.
            const bool stopped = onWheels ? ((slow && arrived) || easing > AUTOPEDAL_TAXI_STOP_TIME)
                : (slow || (arrived && input.autoPedalAsk == 0.0 && std::abs(yawRate) < AUTOPEDAL_COAST_DPS && input.autoPedalSlowing < AUTOPEDAL_COAST_DPS2));
            if (stopped) {
                desiredHdg = heli.sim.direction;
                input.autoPedalHdg    = desiredHdg;
                input.autoPedalHdgSet = true;
                //In the hover the hold starts on the trim, its derivative on the turn still going
                if (!onWheels) {
                    pidAutoPedalHdg.integral  = (pidAutoPedalHdg.ki == 0) ? 0.0
                        : std::clamp(trim / pidAutoPedalHdg.ki, -pidAutoPedalHdg.ki_clamp, pidAutoPedalHdg.ki_clamp);
                    pidAutoPedalHdg.prevError = 0.0;
                    pidAutoPedalHdg.derivFilt = -yawRate;
                }
            }
        }
        //The taps, once there is a heading to move
        if (input.autoPedalTapDeg != 0.0 && input.autoPedalHdgSet) {
            desiredHdg = std::fmod(desiredHdg + input.autoPedalTapDeg + 360.0, 360.0);
            input.autoPedalHdg    = desiredHdg;
            input.autoPedalTapDeg = 0.0;
        }
    }

    //ERROR SIGNS ARE VETTED - do not unify them. Heading is (actual - desired); the slip channels
    //are negated, because a heading error and a lateral acceleration need opposite pedal sense.
    const double betaG = heli.state.aero_beta_g;    // g,   + = accel right

    //Nose-to-tail is the FLIGHT PATH on the nose - the ground track, not the airflow. The tail
    //follows the nose past obstacles, and an aircraft that settles in moves straight onto its gear
    //instead of sideways into a dynamic rollover. Air sideslip would crab it into a crosswind.
    //Same sense as beta_deg (+ = moving right of the nose), so calm air is unchanged.
    const double gndVelX  = heli.state.velModelSpaceNoWind.x;
    const double gndVelY  = heli.state.velModelSpaceNoWind.y;
    const double gndVelXY = vectorMagnitude(Vec3{gndVelX, gndVelY, 0.0});
    const double trackDeg = (gndVelXY > 0.0) ? asinDeg(gndVelX / gndVelXY) : 0.0;

    double hdgError  = simplifyAngle180(curHdg - desiredHdg);
    double nttError  = 0.0 - trackDeg;
    //On Core's rigid body, and in DCS, the nose is free and the ball follows the sideslip: right pedal moves it positive
    const bool noseFree = heli.noseFree();
    double aeroError = (0.0 - betaG) * (noseFree ? -1.0 : 1.0);

    //PILOT DEADBAND. Subtracting the band rather than zeroing inside it keeps the response
    //continuous - the correction just starts from zero once the error is worth correcting.
    //The slip channels only. A heading has none: inside a band nothing straightens the aircraft -
    //on a castoring tail wheel least of all - and it wanders from one edge to the other.
    if (std::abs(aeroError) <= AUTOPEDAL_AERO_DEADBAND_G) {
        aeroError = 0.0;
    } else {
        aeroError = aeroError - (AUTOPEDAL_AERO_DEADBAND_G * ((aeroError < 0) ? -1.0 : 1.0));
    }
    if (std::abs(nttError) <= AUTOPEDAL_NTT_DEADBAND_DEG) {
        nttError = 0.0;
    } else {
        nttError = nttError - (AUTOPEDAL_NTT_DEADBAND_DEG * ((nttError < 0) ? -1.0 : 1.0));
    }
    //On the wheels the loops work harder by the foot's gain; in the air it is 1
    hdgError = hdgError * footGain;
    nttError = nttError * footGain;

    //Hand-off: a loop fresh from reset starts from the pedal the foot holds - nothing moves at the switch.
    //A turn let go starts it from the trim, and the error moves the foot
    const auto takeOver = [pos, trim, letGo](Pid& pid, double err) {
        if (!pid.prevError) {
            const double i = (pid.ki == 0) ? 0.0 : (letGo ? trim : pos - pid.kp * err) / pid.ki;
            pid.integral  = std::clamp(i, -pid.ki_clamp, pid.ki_clamp);
            pid.prevError = err;
        }
    };

    //Only the active regime's PID runs.
    switch (regime) {
        case AutoPedalRegime::hdg:
            if (input.autoPedalHdgSet) {
                takeOver(pidAutoPedalHdg, -hdgError);
                hdgOut = pidRun(pidAutoPedalHdg, deltaTime, 0.0, hdgError);
                hdgOut = std::clamp(hdgOut, -1.0, 1.0);
            } else {
                hdgOut = turning();
            }
            break;
        case AutoPedalRegime::ntt:
            takeOver(pidAutoPedalNtt, -nttError);
            nttOut = pidRun(pidAutoPedalNtt, deltaTime, 0.0, nttError);
            nttOut = std::clamp(nttOut, -1.0, 1.0);
            break;
        case AutoPedalRegime::aero:
        {
            //The ball's share, by the load factor - the aircraft's, or a level turn's at this bank, pulled yet or not - and the slip in trim: it follows the aircraft while the ball has the pedal, and a held pedal
            const double slip = heli.state.aero_beta_deg;
            double ball     = 1.0;
            double turnRate = 0.0;     //deg/s, + nose right: the yaw rate of a level turn at this bank and speed
            if (noseFree) {
                const Vec3& dir      = heli.sim.vectorDir;
                const Vec3& up       = heli.sim.vectorUp;
                const double cosBank = up.z / std::max(std::sqrt(std::max(1.0 - dir.z * dir.z, 0.0)), 0.05);
                const double offG    = std::max(std::abs(heli.state.loadFactor.z - 1.0), 1.0 / std::max(cosBank, 0.05) - 1.0);
                ball     = mathLinearInterp(InterpPair{{{AUTOPEDAL_AERO_G_IN, 1.0}, {AUTOPEDAL_AERO_G_OUT, 0.0}}}, offG)[1];
                turnRate = deg(-GRAVITY * vectorCrossProduct(dir, up).z / std::max(vectorMagnitude(heli.state.velModelSpaceNoWind), 1.0));
            }
            double path = input.autoPedalPath.value_or(slip);
            path = engaged ? slip : path + ((slip - path) * std::min(deltaTime / AUTOPEDAL_AERO_PATH_TIME, 1.0) * ball);
            input.autoPedalPath = path;
            aeroError = aeroError * ball;
            takeOver(pidAutoPedalAero, -aeroError);
            aeroOut = pidRun(pidAutoPedalAero, deltaTime, 0.0, aeroError);
            aeroOut = aeroOut + ((1.0 - ball) * pidAutoPedalNtt.kp * (slip - path));
            //On Core's rigid body the row's kd damps the yaw, as the heading rows' does: off the ball's rate, onto
            //the yaw rate. There the ball answers the pedal late and the wrong way first; the yaw rate at once. A turn's own yaw
            //is not damped: the pedal stored against it would stay in through the roll out.
            if (noseFree) {
                aeroOut = aeroOut - pidAutoPedalAero.kd * (pidAutoPedalAero.derivFilt.value_or(0.0) + yawRate - turnRate);
            }
            aeroOut = std::clamp(aeroOut, -1.0, 1.0);
            break;
        }
        case AutoPedalRegime::taxi:
            //The air's loops
            if (velFwd > AUTOPEDAL_NTT_SPD) {
                //A takeoff or landing roll: the nose on the direction of travel
                pidReset(pidAutoPedalHdg);
                takeOver(pidAutoPedalNtt, -nttError);
                taxiOut = pidRun(pidAutoPedalNtt, deltaTime, 0.0, nttError);
                taxiOut = std::clamp(taxiOut, -1.0, 1.0);
            } else {
                pidReset(pidAutoPedalNtt);
                if (input.autoPedalHdgSet) {
                    takeOver(pidAutoPedalHdg, -hdgError);
                    taxiOut = pidRun(pidAutoPedalHdg, deltaTime, 0.0, hdgError);
                    taxiOut = std::clamp(taxiOut, -1.0, 1.0);
                } else {
                    //Ease toward the pedal that stops the yaw, as in the hover
                    taxiOut = std::clamp(trim - AUTOPEDAL_FEEL * footGain * yawRate, -1.0, 1.0);
                }
            }
            break;
    }

    //Only one regime is ever active, so its output IS the pedal.
    const double yawOutput = hdgOut + nttOut + aeroOut + taxiOut;

    //The foot strokes toward the pilot's pedal while a key is held, the loop's pedal once released:
    //faster the further it has to go, between a nudge and a full stroke - quicker on the wheels by the
    //foot's gain - and it stops on the pedal.
    double target = engaged ? pedalLeftRight : yawOutput;
    //A held pedal asks for a rate of yaw
    const bool asksRate = engaged && pedalLeftRight != 0.0;
    if (turn != 0.0) {
        //What the SAS takes out, put back
        target = std::clamp(turning() - fmc.fmcSasYawOut, -1.0, 1.0);
        input.rateCommandYaw.rate = input.autoPedalAsk;
        input.rateCommandYaw.on   = true;
    }
    if (asksRate && turn == 0.0) {
        //The rate command releases under its deadband; the foot is on the pedal
        const double key   = std::max(std::abs(pedalLeftRight), RATECMD_DEADBAND) * ((pedalLeftRight < 0.0) ? -1.0 : 1.0);
        //On the wheels the pedal is all the taxi rate; climbing out of a rolling takeoff it blends into the air's
        const double share = onWheels ? 0.0 : (climb ? climbShare : 1.0);
        //In the hover the turn eases in, as a pilot's foot does
        const double ease  = (regime == AutoPedalRegime::hdg) ? RATECMD_EASE_YAW : 0.0;
        //A key held past a tap is as far along as if it had eased in from the press
        const double start = key * ease * keyTimePrev;
        const double out   = inputRateCommand(heli, deltaTime, ControlAxis::yaw, key, input.pedalScheme == PedalScheme::kbGamepad,
            yawRate, -curHdg, onGround, share, key * input.autoPedalTaxiRate, ease, start);
        target = std::clamp(trim + out, -1.0, 1.0);
    }
    if (!asksRate) {
        input.rateCommandYaw.on   = false;
        input.rateCommandYaw.held = 0.0;
    }
    if (engaged) {
        pidReset(pidAutoPedalHdg);
        pidReset(pidAutoPedalNtt);
        pidReset(pidAutoPedalAero);
    }
    const double toGo = target - pos;
    double rate       = footGain * std::clamp(AUTOPEDAL_FOOT_RATE_PER * std::abs(toGo), AUTOPEDAL_FOOT_RATE_MIN, AUTOPEDAL_FOOT_RATE_MAX);
    //Turning against the torque, a held pedal goes in no faster than the engines have room for
    if (asksRate && !onGround && toGo * feedSide > 0.0 && pedalLeftRight * feedSide > 0.0) rate *= std::clamp(input.propCollRoom, 0.0, 1.0);
    pos = pos + (std::min(rate * deltaTime, std::abs(toGo)) * ((toGo < 0.0) ? -1.0 : 1.0));
    input.autoPedalPos = pos;

    //Trim - where a centred pedal rests, so another crew member takes the controls without a jump
    double settled = input.rateCommandYaw.settled;
    settled = (keyTime == 0.0 && !onGround && std::abs(yawRate) < RATECMD_TRIM_RATE) ? settled + deltaTime : 0.0;
    //Settled, the foot holds the heading - not while a pedal is down, a tap's foot is on its way
    if (settled > RATECMD_TRIM_TIME) input.autoPedalTrim = pos;
    if (fmc.fmcTrimOn) {
        //Neutral on the ground
        if (onGround) ftYaw = utilSmooth(ftYaw, 0.0, deltaTime, RATECMD_TRIM_TIME);
        //Settled with the pedal released: the foot's pedal becomes the trim
        if (settled > RATECMD_TRIM_TIME && std::abs(pos - ftYaw) > RATECMD_DEADBAND) {
            ftYaw   = pos;
            settled = 0.0;
        }
        fmc.forceTrimPosYaw = ftYaw;
    }
    input.rateCommandYaw.settled = settled;

    //The foot's pedal as a share of the travel left on its side of the trim - the reverse of inputFromTrim
    const double over   = pos - ftYaw;
    const double travel = (over < 0.0) ? 1.0 + ftYaw : 1.0 - ftYaw;
    return (travel > 0.0) ? over / travel : 0.0;
}

}
