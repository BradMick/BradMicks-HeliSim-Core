/* ----------------------------------------------------------------------------
Function: fmcAttitudeHold

Description:
    Attitude hold on the cyclic: position, velocity or attitude by ground speed, airspeed
    by KTAS. The sub-mode is chosen whether it is engaged or not.

Parameters:
    heli - The helicopter [Heli]
    on   - Declared and its gate holding [Boolean]

Returns:
    The cyclic it adds, pitch and roll [Array]
---------------------------------------------------------------------------- */
#include "functions/fmc/fmc.h"

#include "functions/core/core.h"

#include <algorithm>
#include <cmath>

#include "fmc.hpp"
#include "functions/core/core.hpp"

namespace bmkhs {

std::array<double, 2> fmcAttitudeHold(Heli& heli, bool on) {
    Fmc& fmc = heli.fmc;
    if (!fmc.attitudeHold) return {0.0, 0.0};
    AttitudeHold& att  = *fmc.attitudeHold;
    const State& state = heli.state;

    const double posBelow = att.posBelowKts * KNOTS_TO_MPS;
    const double velBelow = att.velBelowKts * KNOTS_TO_MPS;
    const double attBelow = att.attBelowKts * KNOTS_TO_MPS;

    //Fly-through - a cyclic axis past the breakout is not active
    const bool boPitch = std::abs(heli.input.cyclicFwdAft) > att.breakout;
    const bool boRoll  = std::abs(heli.input.cyclicLeftRight) > att.breakout;

    //Airspeed hold, KTAS
    bool hasSpd           = att.subModes[static_cast<std::size_t>(AttSubMode::spd)];
    const double spdAbove = att.spdAboveKts * KNOTS_TO_MPS;
    const double spdBelow = spdAbove - FMC_ATT_SPD_BAND_KTS * KNOTS_TO_MPS;
    const double maxPitch = FMC_ATT_SPD_MAX_PITCH_DEG;
    const double settle   = FMC_ATT_SPD_SETTLE_KTS * KNOTS_TO_MPS;
    //Pitch limit from level: a fresh capture past maxPitch starts at the captured pitch - no step
    const auto spdLimit = [&fmc, maxPitch](double refPitch) {
        return fmc.attHoldSpdSetPitch ? fmc.attHoldSpdLimit.value_or(maxPitch) : std::max(maxPitch, std::abs(refPitch));
    };
    const double airspeed = state.velModelSpace.y;
    //Airspeed rate, filtered - m/s per s
    const double dtSpd = std::max(state.deltaTime, 0.001);
    fmc.attHoldSpdRate += (dtSpd / (0.5 + dtSpd)) * (((airspeed - fmc.attHoldSpdPrev.value_or(airspeed)) / dtSpd) - fmc.attHoldSpdRate);
    fmc.attHoldSpdPrev  = airspeed;

    //Position & Velocity hold
    const AttSubMode subMode = fmc.attHoldSubMode;
    const double velX        = state.velModelSpaceNoWind.x;
    const double velY        = state.velModelSpaceNoWind.y;
    const double deltaTime   = state.deltaTime;
    const double gndSpeed    = state.gndSpeed;

    //Attitude hold
    const double curPitch = heli.sim.pitch;
    const double curRoll  = heli.sim.bank;

    double cycPitchOut = 0.0;
    double cycRollOut  = 0.0;

    //Beep - the stick's travel; a director target's goes to the director
    const std::array<double, 2> beepDelta = heli.trim.trimBeepDelta;
    const bool beeping = (att.trimGain[0] != 0.0 || att.trimGain[1] != 0.0)
        && (beepDelta[0] != 0.0 || beepDelta[1] != 0.0)
        && fmc.attHoldActive;

    //Submode selection, by ground speed: position hold below posBelowKts; velocity hold up to
    //velBelowKts accelerating, and attitude hold above it until back below attBelowKts. Airspeed
    //hold above spdAboveKts KTAS until 10 kt below it, pitch only.
    //FD HVR is position hold, at any speed it runs at
    const bool hvr = varTrue(heli, "bmkhs_fd_hvr");
    if (hvr) hasSpd = false;
    AttSubMode want = AttSubMode::vel;
    if (hasSpd && (airspeed > spdAbove || (subMode == AttSubMode::spd && airspeed >= spdBelow))) want = AttSubMode::spd;
    else if (beeping && gndSpeed <= posBelow)                                                    want = AttSubMode::vel;
    else if (gndSpeed <= posBelow)                                                               want = AttSubMode::pos;
    else if (subMode == AttSubMode::att && gndSpeed >= attBelow)                                 want = AttSubMode::att;
    else if (gndSpeed > velBelow)                                                                want = AttSubMode::att;
    if (!att.subModes[static_cast<std::size_t>(want)]) {
        //Nearest declared
        using M = AttSubMode;
        const std::array<AttSubMode, 3> nearest = (want == M::pos) ? std::array{M::vel, M::att, M::spd}
                                                : (want == M::vel) ? std::array{M::att, M::pos, M::spd}
                                                :                 std::array{M::vel, M::pos, M::spd};
        for (const AttSubMode mode : nearest) {
            if (att.subModes[static_cast<std::size_t>(mode)]) { want = mode; break; }
        }
    }
    if (hvr) want = AttSubMode::pos;
    //No change while flying through
    if (boPitch || boRoll) want = subMode;
    fmc.attHoldSubMode = want;

    const AttSubMode newSubMode = want;
    const bool onAttitude       = newSubMode == AttSubMode::att || newSubMode == AttSubMode::spd;
    if (newSubMode != subMode) {
        //Capture
        if (fmc.attHoldActive) {
            if (newSubMode == AttSubMode::pos)      fmc.attHoldDesiredPos = heli.sim.pos;
            else if (newSubMode == AttSubMode::vel) fmc.attHoldDesiredVel = {-velX, velY};
            else                                    fmc.attHoldDesiredAtt = {curPitch, curRoll};    //airspeed captured once it settles
        }
        //Clear derivative
        const auto clear = [](Pid& pid) {
            pid.prevError.reset();
            pid.derivFilt = 0.0;
        };
        for (Pid* pid : {&att.posRoll, &att.posPitch, &att.attRoll, &att.attPitch}) clear(*pid);
        if (hasSpd) clear(att.spdPitch);
        //Only spd runs it
        if (newSubMode == AttSubMode::spd) pidReset(att.spdPitch);
        fmc.attHoldSpdPending = newSubMode == AttSubMode::spd;
        fmc.attHoldSpdSetPitch.reset();
    }
    if (beeping) {
        const auto [dPitch, dRoll] = beepDelta;
        if (onAttitude) {
            auto [setPitch, setRoll] = fmc.attHoldDesiredAtt;
            const double limit       = spdLimit(setPitch);
            //Speed loop folded in - no step
            if (newSubMode == AttSubMode::spd && dPitch != 0.0 && !fmc.attHoldSpdPending) setPitch = fmc.attHoldSpdSetPitch.value_or(setPitch);
            setPitch -= dPitch * att.trimGain[0];
            if (newSubMode == AttSubMode::spd) setPitch = std::min(std::max(setPitch, -limit), limit);
            fmc.attHoldDesiredAtt = {setPitch, setRoll - dRoll * att.trimGain[1]};
        }
        //Airspeed re-captured once it settles
        if (newSubMode == AttSubMode::spd && dPitch != 0.0) fmc.attHoldSpdPending = true;
    }
    fmc.attHoldBeeping = beeping;

    //Always on - engaged whenever it can be, released by force trim, the ground or its gate, and
    //re-engaged on the new reference once they clear. The flight director's hover owns it while active.
    if (att.alwaysOn == 1) {
        const bool can = on && !fmc.forceTrimInterupted && !stateOnGround(heli);
        if (!can) fmc.attHoldActive = false;
        if (can && !fmc.attHoldActive && !hvr) fmcAttitudeHoldEnable(heli);
    }

    if (on && fmc.attHoldActive && !fmc.forceTrimInterupted) {
        const auto held = [](double value) { return std::clamp(value, -1.0, 1.0); };
        //FD HVR flying a velocity - position hold stands by on the present spot
        const bool standBy = hvr && !(fmc.flightDirector && fmc.flightDirector->hvrHeld);
        if (newSubMode == AttSubMode::pos && standBy) {
            pidReset(att.posRoll);
            pidReset(att.posPitch);
            fmc.attHoldDesiredPos = heli.sim.pos;
        }
        //Position hold - fly back to the spot at a speed set by the distance, through the velocity loop
        if (newSubMode == AttSubMode::pos && !standBy) {
            const Vec3 dPos  = fmc.attHoldDesiredPos - heli.sim.pos;
            const double hdg = heli.sim.direction;
            //Model space, m: X right, Y fwd. Closing speed, m/s
            Vec3 vSet{(dPos.x * cosDeg(hdg) - dPos.y * sinDeg(hdg)) * FMC_ATT_POS_GAIN,
                      (dPos.x * sinDeg(hdg) + dPos.y * cosDeg(hdg)) * FMC_ATT_POS_GAIN, 0.0};
            const double vMax = FMC_ATT_POS_MAX_KTS * KNOTS_TO_MPS;
            if (vectorMagnitude(vSet) > vMax) vSet = vectorNormalized(vSet) * vMax;

            //Roll measures -velX
            cycRollOut  = held(pidRun(att.posRoll, deltaTime, -vSet.x, -velX));
            cycPitchOut = held(pidRun(att.posPitch, deltaTime, vSet.y, velY));
        }
        //Velocity hold
        if (newSubMode == AttSubMode::vel) {
            cycRollOut  = held(pidRun(att.posRoll, deltaTime, fmc.attHoldDesiredVel[0], -velX));
            cycPitchOut = held(pidRun(att.posPitch, deltaTime, fmc.attHoldDesiredVel[1], velY));
        }
        //Attitude hold; airspeed hold flies pitch to the speed
        if (onAttitude) {
            auto [setPitch, setRoll] = fmc.attHoldDesiredAtt;
            if (newSubMode == AttSubMode::spd) {
                //Eases in to maxPitch from a capture past it
                const double limit  = std::max(maxPitch, spdLimit(setPitch) - FMC_ATT_SPD_EASE_DPS * deltaTime);
                fmc.attHoldSpdLimit = limit;
                if (fmc.attHoldSpdPending) {
                    //Attitude held until the speed settles; attitude reference kept - no step
                    if (!beeping && std::abs(fmc.attHoldSpdRate) < settle) {
                        fmc.attHoldSpdPending = false;
                        fmc.attHoldDesiredSpd = airspeed;
                    }
                    pidReset(att.spdPitch);
                } else {
                    //Slow is nose down
                    setPitch -= pidRun(att.spdPitch, deltaTime, fmc.attHoldDesiredSpd, airspeed);
                }
                setPitch = std::min(std::max(setPitch, -limit), limit);
                fmc.attHoldSpdSetPitch = setPitch;
            }
            //Heading hold's bank
            setRoll += fmc.hdgHoldBankDeg;
            cycRollOut  = -held(pidRun(att.attRoll, deltaTime, 0.0, simplifyAngle180(curRoll - setRoll)));
            cycPitchOut = -held(pidRun(att.attPitch, deltaTime, 0.0, simplifyAngle180(curPitch - setPitch)));
        }
    } else {
        for (Pid* pid : {&att.posRoll, &att.posPitch, &att.attRoll, &att.attPitch}) pidReset(*pid);
        if (hasSpd) pidReset(att.spdPitch);
        fmc.attHoldSpdSetPitch.reset();
    }

    //Not active axes - no output, loops cleared, reference kept
    if (boPitch) {
        cycPitchOut = 0.0;
        for (Pid* pid : {&att.posPitch, &att.attPitch, &att.spdPitch}) pidReset(*pid);
    }
    if (boRoll) {
        cycRollOut = 0.0;
        for (Pid* pid : {&att.posRoll, &att.attRoll}) pidReset(*pid);
    }

    return {std::clamp(cycPitchOut, -att.authority, att.authority), std::clamp(cycRollOut, -att.authority, att.authority)};
}

}