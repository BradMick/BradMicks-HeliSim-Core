/* ----------------------------------------------------------------------------
Function: fmcFlightDirector

Description:
    Flies the engaged flight director modes. Each axis it holds replaces that
    axis's hold output in fmc:

        vertical      ralt / alt / altp  - altitude error to a climb rate, climb rate
                                           to collective, never past continuous torque
        longitudinal  ias                - airspeed to a pitch attitude, pitch to cyclic
                      hvr                - slows to a stop over the ground, then hands
                                           the aircraft to the attitude hold's position hold
        lateral       hdg / nav          - a standard rate bank for the airspeed, rolling
                                           out onto the heading, bank to cyclic; below
                                           bankAboveKts ground speed, or in HVR, heading
                                           to pedal

    Every command is eased onto at its declared rate - a step in a target is not a step
    in a control. Works in m, m/s and deg; the config's pilot units convert as read.
    ALTP climbs to its target and, inside captureFt, hands over to ALT holding it.
    With the gate shut every mode drops.

Parameters:
    heli - The helicopter [Heli]
    on   - Declared and its gate holding [Boolean]

Returns:
    The axes it holds and their outputs [FdOutput]
---------------------------------------------------------------------------- */
#include "functions/fmc/fmc.h"

#include "functions/core/core.h"

#include <algorithm>
#include <cmath>

#include "fmc.hpp"
#include "functions/core/core.hpp"

namespace bmkhs {

FdOutput fmcFlightDirector(Heli& heli, bool on) {
    Fmc& fmc = heli.fmc;
    if (!fmc.flightDirector) return {};
    FlightDirector& fd = *fmc.flightDirector;

    const auto engaged = [&heli](std::string_view mode) { return fmcFdEngaged(heli, mode); };
    const auto drop    = [&heli, &engaged](std::string_view mode) { if (engaged(mode)) fmcFdMode(heli, mode); };
    const auto target  = [&heli](const char* name) { return varNumber(heli, std::string("bmkhs_fdTgt_") + name); };

    if (!on) {
        for (const std::string& mode : fd.modes) drop(mode);
        for (Pid* pid : {&fd.vs, &fd.ias, &fd.pitch, &fd.roll, &fd.yaw, &fd.hvrPitch, &fd.hvrRoll}) pidReset(*pid);
        for (std::optional<double>* ref : {&fd.climbRef, &fd.iasRef, &fd.pitchRef, &fd.bankRef}) ref->reset();
        fd.hvrRef.reset();
        fd.hvrBase.reset();
        fd.hvrHeld   = false;
        fd.hvrBeeped = false;
        fd.gndVelPrev.reset();
        fd.gndAcc = {};
        fd.log    = {};
        return {};
    }

    const double deltaTime = heli.state.deltaTime;
    const double hdgNow    = heli.sim.direction;
    const double pitchNow  = heli.sim.pitch;
    const double bankNow   = heli.sim.bank;
    //Airspeed, forward through the air; ground velocity, model space - m/s
    const double airspeed = heli.state.velModelSpace.y;
    const double gndVelX  = heli.state.velModelSpaceNoWind.x;
    const double gndVelY  = heli.state.velModelSpaceNoWind.y;
    const double gndSpeed = heli.state.gndSpeed;
    const double climbNow = heli.state.velClimb;
    //ALT / ALTP fly pressure altitude - the environment's base altitude, as the altimeter reads
    const double altNow   = heli.environment.barAlt * FEET_TO_METERS;

    const auto hold = [](double value, double limit) { return std::min(std::max(value, -limit), limit); };
    //A command eased toward what is wanted at no more than rate a second, from where the
    //aircraft is when the mode starts
    const auto slew = [deltaTime, &hold](std::optional<double>& ref, double want, double rate, double now) {
        const double from = ref.value_or(now);
        ref = from + hold(want - from, rate * deltaTime);
        return *ref;
    };

    //The active waypoint - bearing and distance, for the cockpit and NAV
    double wptBrg = -1.0;
    if (fmc.fdWaypoint) {
        const Vec3 to = *fmc.fdWaypoint - heli.sim.posASL;
        wptBrg            = std::round(std::fmod(atan2Deg(to.x, to.y) + 360.0, 360.0));
        fmc.fdWptBearing  = wptBrg;
        fmc.fdWptDistance = std::round(vectorMagnitude(Vec3{to.x, to.y, 0.0}));
    } else {
        fmc.fdWptBearing  = -1.0;
        fmc.fdWptDistance = -1.0;
        drop("nav");
    }

    //Force trim pressed - the director stands aside on the cyclic
    const bool override = fmc.forceTrimInterupted;
    if (override) {
        fd.hvrHeld   = false;
        fd.hvrBeeped = false;
    }
    //Cyclic past the attitude hold's breakout - that axis only
    const double bo    = fmc.attitudeHold ? fmc.attitudeHold->breakout : FMC_ATT_BREAKOUT;
    const bool ovPitch = override || std::abs(heli.input.cyclicFwdAft) > bo;
    const bool ovRoll  = override || std::abs(heli.input.cyclicLeftRight) > bo;
    //HVR flown through - it slows from where the pilot leaves it and anchors where it stops
    if ((ovPitch || ovRoll) && engaged("hvr")) {
        fd.hvrHeld   = false;
        fd.hvrBeeped = false;
        fd.hvrRef.reset();
    }

    //HVR holding on the attitude hold - when that drops, so does HVR
    if (fd.hvrHeld && !fmc.attHoldActive) drop("hvr");
    //HVR is a low speed mode
    if (gndSpeed > FMC_FD_HVR_BELOW_KTS * KNOTS_TO_MPS) drop("hvr");

    //Speed floor - every mode but RALT and HVR drops 2 kt below it
    const double floor = fd.floorKts * KNOTS_TO_MPS;
    if (floor > 0.0 && airspeed < floor - FMC_FD_FLOOR_DROP_KTS * KNOTS_TO_MPS) {
        for (const std::string& mode : fd.modes) {
            if (mode != "ralt" && mode != "hvr") drop(mode);
        }
    }

    //ALTP capture - inside the band it becomes ALT on the same target
    if (engaged("altp") && std::find(fd.modes.begin(), fd.modes.end(), "alt") != fd.modes.end()
        && std::abs(altNow - target("altp")) < fd.captureFt * FEET_TO_METERS) {
        fmcFdTarget(heli, "alt", target("altp"));
        fmcFdMode(heli, "alt", false);
    }

    //Beep moves the IAS / HDG target; in HVR, the ground velocity it holds
    const std::array<double, 2> beep = heli.trim.trimBeepFd;
    const bool beeping = beep[0] != 0.0 || beep[1] != 0.0;
    const auto sgn     = [](double value) { return (value > 0.0) ? 1.0 : (value < 0.0) ? -1.0 : 0.0; };
    const bool hvr     = engaged("hvr");
    if (hvr) {
        if (beeping) {
            const double step = FMC_FD_HVR_BEEP_KTS * KNOTS_TO_MPS * deltaTime;
            const std::array<double, 2> ref = fd.hvrHeld ? std::array{0.0, 0.0} : fd.hvrRef.value_or(std::array{gndVelX, gndVelY});
            //Beep + is forward / left; model X is right
            fd.hvrRef    = std::array{ref[0] - sgn(beep[1]) * step, ref[1] + sgn(beep[0]) * step};
            fd.hvrHeld   = false;
            fd.hvrBeeped = true;
        }
    } else {
        if (beep[0] != 0.0 && engaged("ias")) {
            fmcFdTarget(heli, "ias", target("ias") + sgn(beep[0]) * fd.iasAccelKts * KNOTS_TO_MPS * deltaTime, false);
        }
        if (beep[1] != 0.0 && engaged("hdg")) {
            fmcFdTarget(heli, "hdg", target("hdg") + sgn(-beep[1]) * fd.turnRateDps * deltaTime, false);
        }
    }

    FdOutput out;
    //What it is asking for, for the flight log - {climb m/s, pitch, bank, torque headroom}
    std::array<double, 4> log{};

    //Vertical
    const char* vMode = engaged("ralt") ? "ralt" : engaged("alt") ? "alt" : engaged("altp") ? "altp" : nullptr;
    if (vMode) {
        const double cur   = (std::string_view(vMode) == "ralt") ? heli.state.radAlt : altNow;
        const double err   = target(vMode) - cur;
        const double vsMax = fd.vsMaxFpm * FPM_TO_MPS;
        //altGain is fpm per ft - per second either way
        double want = hold(err * fd.altGain * FPM_TO_MPS / FEET_TO_METERS, vsMax);

        //Never past continuous torque - the engine's first book limit, single-engine where that
        //applies. Inside tqBand of it, the climb allowed is the present one plus the headroom left
        //times tqFpmGain: a little more with room, the present climb at the limit, less over it -
        //so torque eases onto the limit and stops there. It limits what is wanted, and the climb
        //rate eases onto that like any other change.
        if (!heli.engines.empty()) {
            const auto& limits = heli.isSingleEng ? heli.engines[0].tqLimitsSe : heli.engines[0].tqLimits;
            double tq = 0.0;
            for (const EngineRuntime& runtime : heli.engineRuntime) tq = std::max(tq, runtime.engPctTq);
            if (!limits.empty()) {
                const double room = limits[0][0] - tq;
                log[3] = room;
                if (room < fd.tqBand) want = std::min(want, climbNow + room * fd.tqFpmGain * FPM_TO_MPS);
            }
        }
        const double cmd = slew(fd.climbRef, want, fd.vsAccelFpm * FPM_TO_MPS, climbNow);

        log[0]   = cmd;
        out.coll = hold(pidRun(fd.vs, deltaTime, cmd, climbNow), fd.collAuthority);
    } else {
        pidReset(fd.vs);
        fd.climbRef.reset();
    }

    //The attitude loops: the pitch or bank wanted, eased onto and flown by the cyclic
    const auto flyPitch = [&](double want) {
        want   = slew(fd.pitchRef, hold(want, fd.maxPitchDeg), fd.pitchRateDps, pitchNow);
        log[1] = want;
        out.pitch = hold(-pidRun(fd.pitch, deltaTime, 0.0, pitchNow - want), fd.cycAuthority);
    };
    const auto flyBank = [&](double want) {
        want   = slew(fd.bankRef, want, fd.rollRateDps, bankNow);
        log[2] = want;
        out.roll = hold(-pidRun(fd.roll, deltaTime, 0.0, bankNow - want), fd.cycAuthority);
    };

    //Longitudinal - IAS
    if (engaged("ias") && !ovPitch) {
        const double spd = slew(fd.iasRef, target("ias"), fd.iasAccelKts * KNOTS_TO_MPS, airspeed);
        //Slow is nose down
        flyPitch(-pidRun(fd.ias, deltaTime, spd, airspeed));
    } else {
        if (engaged("ias")) out.pitch = 0.0;
        pidReset(fd.ias);
        fd.iasRef.reset();
        //HVR flies the same pitch loop
        if (!hvr) {
            pidReset(fd.pitch);
            fd.pitchRef.reset();
        }
    }

    //Longitudinal - HVR. The ground velocity it started with, eased to nothing through the capped
    //attitude; stopped, the attitude hold's position hold holds the spot. A beeped velocity is held;
    //beeped back to nothing, or flown through, it slows and anchors where it stops.
    //Ground acceleration, model space, filtered - m/s per s
    const std::array<double, 2> gndVel     = {gndVelX, gndVelY};
    const std::array<double, 2> gndVelPrev = fd.gndVelPrev.value_or(gndVel);
    const double kAcc = deltaTime / (FMC_FD_ACCEL_FILTER_S + deltaTime);
    for (std::size_t i = 0; i < 2; ++i) {
        fd.gndAcc[i] += kAcc * (((gndVel[i] - gndVelPrev[i]) / std::max(deltaTime, 0.001)) - fd.gndAcc[i]);
    }
    fd.gndVelPrev = gndVel;
    if (hvr && !override && !fd.hvrHeld) {
        //Base - the attitude that holds no acceleration, from where it starts
        const std::array<double, 2> base = fd.hvrBase.value_or(std::array{
            hold(pitchNow + deg(std::atan(fd.gndAcc[1] / 9.80665)), fd.maxPitchDeg),
            hold(bankNow - deg(std::atan(fd.gndAcc[0] / 9.80665)), fd.maxBankDeg)});
        fd.hvrBase = base;
        std::array<double, 2> ref = fd.hvrRef.value_or(gndVel);
        const double mag = std::hypot(ref[0], ref[1]);
        double next      = mag;
        if (fd.hvrBeeped) {
            if (!beeping && mag < FMC_FD_HVR_HOLD_KTS * KNOTS_TO_MPS) {
                next         = 0.0;
                fd.hvrBeeped = false;
            }
        } else {
            next = std::max(mag - fd.hvrDecelKts * KNOTS_TO_MPS * deltaTime, 0.0);
        }
        ref = (mag > 0.0) ? std::array{ref[0] * (next / mag), ref[1] * (next / mag)} : std::array{0.0, 0.0};
        fd.hvrRef = ref;
        //Slowing - the velocity integral waits for the stop
        const bool slowing = next > 0.0 && !fd.hvrBeeped;

        //Velocity to attitude, limited and eased as IAS, then flown by the attitude loops
        if (ovRoll) {
            out.roll = 0.0;
            pidReset(fd.hvrRoll);
            pidReset(fd.roll);
            fd.bankRef.reset();
        } else {
            const double held = fd.hvrRoll.integral;
            const double want = base[1] - pidRun(fd.hvrRoll, deltaTime, -ref[0], -gndVelX);
            if (slowing) fd.hvrRoll.integral = held;
            flyBank(hold(want, fd.maxBankDeg));
        }
        if (ovPitch) {
            out.pitch = 0.0;
            pidReset(fd.hvrPitch);
            pidReset(fd.pitch);
            fd.pitchRef.reset();
        } else {
            //Slow is nose down
            const double held = fd.hvrPitch.integral;
            const double want = base[0] - pidRun(fd.hvrPitch, deltaTime, ref[1], gndVelY);
            if (slowing) fd.hvrPitch.integral = held;
            flyPitch(want);
        }

        //Stopped and settled - the attitude hold's position hold takes the spot
        const double still = FMC_FD_HVR_HOLD_KTS * KNOTS_TO_MPS;
        if (next == 0.0 && !fd.hvrBeeped && gndSpeed <= still && std::hypot(fd.gndAcc[0], fd.gndAcc[1]) <= still) {
            fd.hvrHeld = true;
            //The spot it stops on
            fmc.attHoldDesiredPos = heli.sim.pos;
            //Position hold starts on the cyclic applied last frame - no step
            if (fmc.attitudeHold) {
                const auto start = [&hold](Pid& pid, double applied) { if (pid.ki != 0.0) pid.integral = hold(applied / pid.ki, pid.ki_clamp); };
                start(fmc.attitudeHold->posPitch, fmc.fmcAttHoldCycPitchOut);
                start(fmc.attitudeHold->posRoll, fmc.fmcAttHoldCycRollOut);
            }
            if (!fmc.attHoldActive) fmcAttitudeHoldEnable(heli);
        }
    } else {
        if (hvr && override) {
            out.roll  = 0.0;
            out.pitch = 0.0;
        }
        pidReset(fd.hvrRoll);
        pidReset(fd.hvrPitch);
        if (hvr) {
            pidReset(fd.pitch);
            pidReset(fd.roll);
            fd.pitchRef.reset();
            fd.bankRef.reset();
        } else {
            fd.hvrHeld   = false;
            fd.hvrBeeped = false;
        }
        fd.hvrRef.reset();
        fd.hvrBase.reset();
    }

    //Lateral - HDG, or NAV to the waypoint
    if (engaged("hdg") || engaged("nav")) {
        const double tgtHdg = engaged("hdg") ? target("hdg") : wptBrg;
        const double hdgErr = simplifyAngle180(tgtHdg - hdgNow);
        if (!hvr && gndSpeed > fd.bankAboveKts * KNOTS_TO_MPS) {
            //Standard rate for the airspeed - tan(bank) = V * rate / g - rolling out as the heading nears
            const double rateBank = deg(std::atan(std::max(airspeed, 0.0) * rad(fd.turnRateDps) / 9.80665));
            const double bank     = std::min({rateBank, fd.maxBankDeg, std::abs(hdgErr) * fd.bankPerDeg});
            if (ovRoll) {
                out.roll = 0.0;
                pidReset(fd.roll);
                fd.bankRef.reset();
            } else {
                flyBank((hdgErr < 0.0) ? -bank : bank);
            }
            pidReset(fd.yaw);
        } else {
            //Slow, or hovering - pedal turns it. Wings level unless HVR has the cyclic.
            if (!hvr) {
                if (ovRoll) {
                    out.roll = 0.0;
                    pidReset(fd.roll);
                    fd.bankRef.reset();
                } else {
                    flyBank(0.0);
                }
            }
            out.yaw = hold(pidRun(fd.yaw, deltaTime, 0.0, simplifyAngle180(hdgNow - tgtHdg)), fd.pedAuthority);
        }
    } else {
        if (!hvr) {
            pidReset(fd.roll);
            fd.bankRef.reset();
        }
        pidReset(fd.yaw);
    }

    fd.log = log;
    return out;
}

}