/* ----------------------------------------------------------------------------
Function: fmcHeadingHold

Description:
    Heading hold: heading on the pedals slow, by a coordinated bank on the attitude hold's
    roll reference fast, with the pedals centring the ball. Always engaged in flight unless
    the pilot is on the pedals or force trim.

Parameters:
    heli - The helicopter [Heli]
    on   - Declared and its gate holding [Boolean]

Returns:
    The pedal it adds [Number]
---------------------------------------------------------------------------- */
#include "functions/fmc/fmc.h"

#include "functions/core/core.h"

#include <algorithm>
#include <cmath>

#include "fmc.hpp"
#include "functions/core/core.hpp"

namespace bmkhs {

double fmcHeadingHold(Heli& heli, bool on) {
    Fmc& fmc = heli.fmc;
    if (!fmc.headingHold) return 0.0;
    HeadingHold& hold = *fmc.headingHold;

    const double hdgBelow  = hold.hdgBelowKts * KNOTS_TO_MPS;
    const double blendTo   = hold.blendToKts * KNOTS_TO_MPS;
    const double enterBank = hold.trnEnterBankDeg;
    const auto [exitBank, exitRate, exitSec] = hold.trnExit;
    //The turn sub-mode - pedals on the ball; none = heading on the pedals at every speed
    const HdgSubMode turn = hold.hasTrn ? HdgSubMode::trn : hold.hasYaw ? HdgSubMode::yaw : HdgSubMode::hdg;

    //The SAS yaw loop is cleared alongside, where the aircraft has one
    const auto resetYaw       = [&fmc] { if (fmc.sas) pidReset(fmc.sas->yaw); };
    const double cycBreakout  = fmc.attitudeHold ? fmc.attitudeHold->breakout : FMC_ATT_BREAKOUT;

    const double deltaTime = heli.state.deltaTime;
    const double gndSpeed  = heli.state.gndSpeed;
    const double angVelZ   = heli.state.angVelModelSpace.z;
    const double curBank   = heli.sim.bank;
    const double hdgError  = simplifyAngle180(heli.sim.direction - fmc.hdgHoldDesiredHdg);
    //The ball, g: zero is aerodynamic trim. On Core's rigid body, and in DCS, the nose is free: right pedal moves the ball
    //positive, and the error is turned about.
    const double sideslipError = (heli.state.aero_beta_g - fmc.hdgHoldDesiredSideslip) * (heli.noseFree() ? -1.0 : 1.0);
    HdgSubMode subMode = fmc.hdgHoldSubMode;
    double hdgOutput   = 0.0;
    double trnOutput   = 0.0;
    double output      = 0.0;

    const bool onGnd = stateOnGround(heli);
    //Breakout values expand as the aircraft goes faster, by the attitude hold's sub-mode, so both holds change
    //band together, on its hysteresis: {pos, vel, att}, spd as att.
    const double breakoutValue = hold.breakout[std::min<std::size_t>(static_cast<std::size_t>(fmc.attHoldSubMode), 2)];
    //Auto pedal is ignored while HOTAS pedals are in use
    const bool autoPedal = coreSettings().autoPedal && heli.input.pedalScheme != PedalScheme::hotas;
    const double pedal   = heli.input.pedalLeftRight;
    const bool breakout  = (pedal <= -breakoutValue && pedal < 0.0) || (pedal >= breakoutValue && pedal > 0.0);
    //Pilot action - pedals, force trim, roll stick, lateral beep, bank
    const bool action = breakout
        || fmc.forceTrimInterupted
        || std::abs(heli.input.cyclicLeftRight) > cycBreakout
        || heli.trim.trimBeepDelta[1] != 0.0
        || (enterBank > 0.0 && std::abs(curBank) > enterBank);
    if (!on || onGnd || fmc.forceTrimInterupted || breakout) {
        fmc.hdgHoldActive = false;
        //Pedals or force trim in flight - yaw SAS; auto pedal - aut
        const HdgSubMode idle = autoPedal ? HdgSubMode::aut : HdgSubMode::yaw;
        if (on && !onGnd && (turn != HdgSubMode::hdg || autoPedal)) fmc.hdgHoldSubMode = idle;
    } else if (!fmc.hdgHoldActive) {
        fmc.hdgHoldActive     = true;
        fmc.hdgHoldDesiredHdg = heli.sim.direction;
        //Clear the PIDs on engage: what they gathered before the mode dropped out would land on the pedals as a kick
        pidReset(hold.hdg);
        pidReset(hold.trn);
        resetYaw();
        //Heading captured once settled
        if (turn != HdgSubMode::hdg && !autoPedal) {
            fmc.hdgHoldSubMode   = HdgSubMode::yaw;
            fmc.hdgHoldTrnSettle = 0.0;
            subMode              = HdgSubMode::yaw;
        }
    }
    double bankDeg = 0.0;
    //Finally, if the heading hold is active, perform the required functions
    if (fmc.hdgHoldActive) {
        //Sub-mode. Below blendToKts heading hold; out of it is yaw SAS.
        //At and above it: attitude hold on - hdg, trn on pilot action; off - trn always.
        //  auto pedal                          -> aut, PIDs idle, any speed
        //  no turn mode                        -> hdg, pedals
        //  attitude hold off, fast             -> trn
        //  hdg, pilot action (attitude hold)   -> yaw slow, trn fast
        //  yaw / trn / aut, settled for the exit time -> hdg
        const bool attHoldOn = fmc.attHoldActive;
        const bool fast      = gndSpeed >= blendTo;
        const HdgSubMode out = fast ? turn : HdgSubMode::yaw;
        const bool yawRateOk = std::abs(angVelZ * RAD_TO_DEG) < exitRate;
        HdgSubMode target    = HdgSubMode::hdg;
        if (autoPedal) {
            target = HdgSubMode::aut;
        } else if (turn == HdgSubMode::hdg) {
            target = HdgSubMode::hdg;
        } else if (!attHoldOn && fast) {
            target = turn;
        } else if (subMode == HdgSubMode::hdg) {
            target = (attHoldOn && action) ? out : HdgSubMode::hdg;
        } else {
            //Attitude hold off: yaw rate and 1 s
            const bool settled   = attHoldOn ? (!action && std::abs(curBank) < exitBank && yawRateOk) : yawRateOk;
            fmc.hdgHoldTrnSettle = settled ? fmc.hdgHoldTrnSettle + deltaTime : 0.0;
            const double needed  = attHoldOn ? exitSec : std::max<double>(exitSec, FMC_HDG_SAS_REENGAGE_S);
            target = (!settled || fmc.hdgHoldTrnSettle < needed) ? out : HdgSubMode::hdg;
        }

        if (subMode != target) {
            //trn PID kept through hdg / yaw / trn
            if (subMode == HdgSubMode::aut || target == HdgSubMode::aut) {
                pidReset(hold.trn);
                resetYaw();
            }
            if (target == HdgSubMode::hdg) {
                pidReset(hold.hdg);
                fmc.hdgHoldDesiredHdg = heli.sim.direction;
                //Roll under 3 deg - reference to zero
                if (attHoldOn && subMode != HdgSubMode::aut) fmc.attHoldDesiredAtt[1] = 0.0;
            }
            if (subMode == HdgSubMode::hdg) fmc.hdgHoldTrnSettle = 0.0;
            subMode            = target;
            fmc.hdgHoldSubMode = subMode;
        }

        //Ball share - 0 at hdgBelowKts, 1 at blendToKts
        const double w = (turn == HdgSubMode::hdg) ? 0.0 : mathLinearInterp(InterpPair{{{hdgBelow, 0.0}, {blendTo, 1.0}}}, gndSpeed)[1];

        //Heading on the pedals
        if (subMode == HdgSubMode::hdg && w < 1.0) hdgOutput = std::clamp(pidRun(hold.hdg, deltaTime, 0.0, hdgError), -1.0, 1.0);
        else                                       pidReset(hold.hdg);
        //Ball on the pedals
        if (subMode != HdgSubMode::aut && w > 0.0) trnOutput = std::clamp(pidRun(hold.trn, deltaTime, sideslipError, 0.0), -1.0, 1.0);
        else                                       pidReset(hold.trn);
        //"aut": auto pedal owns the yaw axis; fmc zeroes the output

        //Heading at speed - a coordinated bank on the attitude hold's roll reference
        if (subMode == HdgSubMode::hdg && w > 0.0 && attHoldOn) {
            bankDeg = w * std::clamp<double>(-hdgError * FMC_HDG_BANK_PER_DEG, -FMC_HDG_MAX_BANK_DEG, FMC_HDG_MAX_BANK_DEG);
        }

        output = ((subMode == HdgSubMode::hdg) ? (1.0 - w) * hdgOutput : 0.0) + ((subMode != HdgSubMode::aut) ? w * trnOutput : 0.0);
    } else {
        pidReset(hold.hdg);
        pidReset(hold.trn);
        resetYaw();
    }
    fmc.hdgHoldBankDeg = bankDeg;

    return std::clamp(output, -hold.authority, hold.authority);
}

}