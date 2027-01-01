/* ----------------------------------------------------------------------------
Function: inputWrite

Description:
    Turns the player's input (input*) into the control positions and what the rotors get.

Parameters:
    heli    - The helicopter [Heli]
    piloted - This player is flying the aircraft [Boolean]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/input/input.h"

#include "functions/actuator/actuator.h"
#include "functions/core/core.h"
#include "functions/core/core.hpp"
#include "functions/pid/pid.h"
#include "functions/trim/trim.h"

#include <algorithm>
#include <cmath>

namespace bmkhs {

void inputWrite(Heli& heli, bool piloted) {
    const Settings& settings = coreSettings();
    Input& input             = heli.input;
    Fmc& fmc                 = heli.fmc;

    /////////////////////////////////////////////////////////////////////////////////////////////
    // Hydraulics           /////////////////////////////////////////////////////////////////////
    /////////////////////////////////////////////////////////////////////////////////////////////
    //Mechanical controls, boosted or not, never freeze. Unsupplied, everything else does.
    const bool mechanical = heli.actuator.hydBoost || heli.actuator.mechanicalControls;
    const bool frozen     = !mechanical && !heli.fltCtrlsSupplied;
    //The tail rotor, lost by having no hydraulic authority to move it or no drive turning it
    const bool tailFrozen = frozen || (!mechanical && !heli.tailRtrSupplied) || !heli.tailRtrDriven;

    //The rate command, per axis: the mouse's, and the keyboard's unless sticky has it
    bool ratePitch = piloted && !frozen
        && (input.pitchScheme == CyclicScheme::mouse || (input.pitchScheme == CyclicScheme::kb && !settings.keyboardStickyPitch));
    const bool rateRoll = piloted && !frozen
        && (input.rollScheme == CyclicScheme::mouse || (input.rollScheme == CyclicScheme::kb && !settings.keyboardStickyRoll));
    if (!ratePitch) { input.rateCommandPitch.on = false; input.rateCommandPitch.rest = false; }
    if (!rateRoll)  { input.rateCommandRoll.on  = false; input.rateCommandRoll.rest  = false; }

    //The proportional collective, taken up afresh when the player has the controls again
    const bool propColl = piloted && !frozen && settings.proportionalCollective && input.keyboardCollective;
    if (!propColl) input.propCollState = PropCollState::off;

    //Frozen controls stay where they were
    if (frozen) return;

    //Auto pedal is the feet of a player without pedals - HOTAS pedals in use, it is ignored
    const bool autoPedal = settings.autoPedal && input.pedalScheme != PedalScheme::hotas;

    if (piloted) {
        const double deltaTime        = heli.state.deltaTime;
        inputPowerRoom(heli, deltaTime);
        const double inputLagValue    = input.inputLagValue;
        const bool fltControlLockout  = input.flightControlLockOut;

        double cyclicFwdAft    = input.inputPitch;
        double cyclicLeftRight = input.inputRoll;
        double pedalLeftRight  = input.inputPedal;

        //Climbing out of a rolling takeoff, a key held from the wheels blends into its rate by AUTOTAXI_BLEND_FT: its share of the rate
        const double radAltFt   = std::max(heli.state.radAlt * METERS_TO_FEET, 0.0);
        const double climbShare = std::min(std::pow(radAltFt / AUTOTAXI_BLEND_FT, 2.0), 1.0);

        /////////////////////////////////////////////////////////////////////////////////////////////
        // Auto Pedal          /////////////////////////////////////////////////////////////////////
        /////////////////////////////////////////////////////////////////////////////////////////////
        if (autoPedal) {
            pedalLeftRight = inputAutoPedal(heli, deltaTime, pedalLeftRight, climbShare);
        }
        /////////////////////////////////////////////////////////////////////////////////////////////
        // Auto Taxi           /////////////////////////////////////////////////////////////////////
        /////////////////////////////////////////////////////////////////////////////////////////////
        const bool onGround = stateOnGround(heli);
        const bool hasWheels = heli.suspension.numWheels > 0;
        const bool autoTaxi  = ratePitch && settings.autoTaxi && hasWheels;
        const AutoTaxiRegime regime = input.autoTaxiRegime;
        //Leaving the wheels with the forward key or mouse held is a rolling takeoff. Up to AUTOTAXI_BLEND_FT the key blends into the rate command.
        const bool climb = autoTaxi && !onGround && radAltFt < AUTOTAXI_BLEND_FT
            && (regime == AutoTaxiRegime::climb || (regime == AutoTaxiRegime::takeoff && cyclicFwdAft >= RATECMD_DEADBAND));
        //On the wheels the pitch key or mouse is a taxi speed. Any other held from the wheels keeps it until released.
        const bool taxi = autoTaxi && !climb
            && (onGround || (std::abs(cyclicFwdAft) >= RATECMD_DEADBAND && (regime == AutoTaxiRegime::taxi || regime == AutoTaxiRegime::takeoff)));
        if (taxi) {
            cyclicFwdAft = inputAutoTaxi(heli, deltaTime, cyclicFwdAft);
            //The rate command takes the axis afresh at lift-off, or with the takeoff hold's loop. Trim is neutral on the ground, as it leaves it.
            ratePitch = false;
            input.rateCommandPitch.on   = false;
            input.rateCommandPitch.held = 0.0;
            if (onGround && fmc.fmcTrimOn) fmc.forceTrimPosPitch = utilSmooth(fmc.forceTrimPosPitch, heli.cyclicNeutral[0], deltaTime, RATECMD_TRIM_TIME);
        } else {
            //Lifting off from the forward key's takeoff hold, the rate command takes its loop as it stands - the cyclic carries on
            if (climb && regime == AutoTaxiRegime::takeoff) input.rateCommandPitch.on = true;
            input.autoTaxiRegime = climb ? AutoTaxiRegime::climb : AutoTaxiRegime::off;
        }        /////////////////////////////////////////////////////////////////////////////////////////////
        // Rate Command and the FMC ////////////////////////////////////////////////////////////////
        /////////////////////////////////////////////////////////////////////////////////////////////
        //The FMC has an axis: force trim on, and the attitude hold or a director mode on it
        const auto director = [&heli](const char* mode) { return varTrue(heli, std::string("bmkhs_fd_") + mode); };
        const bool fmcHold  = fmc.fmcAttHoldAvail
            && (fmc.attHoldActive || (!onGround && fmc.attitudeHold && fmc.attitudeHold->alwaysOn == 1));
        const bool fmcPitch = heli.trim.trimOn && fmc.fmcPitchOn && (fmcHold || director("ias") || director("hvr"));
        const bool fmcRoll  = heli.trim.trimOn && fmc.fmcRollOn && (fmcHold || director("hdg") || director("nav") || director("hvr"));
        //Cyclic in use holds force trim; released and settled, it lets go
        const bool cyclicInUse = (ratePitch && std::abs(cyclicFwdAft) >= RATECMD_DEADBAND)
            || (rateRoll && std::abs(cyclicLeftRight) >= RATECMD_DEADBAND);
        if ((ratePitch || rateRoll) && (fmcPitch || fmcRoll)) {
            if (cyclicInUse) {
                if (!fmc.forceTrimInterupted) trimForceHold(heli);
            } else {
                if (fmc.forceTrimInterupted
                    && (!ratePitch || input.rateCommandPitch.settled > RATECMD_TRIM_TIME)
                    && (!rateRoll || input.rateCommandRoll.settled > RATECMD_TRIM_TIME)) {
                    trimForceRelease(heli);
                }
            }
        }
        input.rateCommandPitch.rest = ratePitch && fmcPitch && !cyclicInUse && !fmc.forceTrimInterupted;
        input.rateCommandRoll.rest  = rateRoll && fmcRoll && !cyclicInUse && !fmc.forceTrimInterupted;
        /////////////////////////////////////////////////////////////////////////////////////////////
        // Rate Command        /////////////////////////////////////////////////////////////////////
        /////////////////////////////////////////////////////////////////////////////////////////////
        if (ratePitch || rateRoll) {
            const double pitch = heli.sim.pitch;
            const double bank  = heli.sim.bank;
            //Body rates: + nose down, + roll left - the cyclic's own sense
            const double pitchRate = heli.state.angVelModelSpace.x;
            const double rollRate  = heli.state.angVelModelSpace.y;
            //Climbing out, the forward key's share of its rate grows with height; the rest holds the auto taxi pitch floor
            const double share     = (climb && cyclicFwdAft >= RATECMD_DEADBAND) ? climbShare : 1.0;
            const double floorHold = RATECMD_HOLD_GAIN * simplifyAngle180(pitch - input.autoTaxiPitchFloor);
            //Resting: cyclic on its trim, the attitude held follows the aircraft
            if (ratePitch) {
                if (input.rateCommandPitch.rest) {
                    cyclicFwdAft = 0.0;
                    input.rateCommandPitch.ref  = pitch;
                    input.rateCommandPitch.rate = 0.0;
                    pidReset(input.rateCommandPitch.pid);
                } else {
                    cyclicFwdAft = inputRateCommand(heli, deltaTime, ControlAxis::pitch, cyclicFwdAft,
                        input.pitchScheme == CyclicScheme::kb, deg(pitchRate), pitch, onGround, share, floorHold);
                }
            }
            if (rateRoll) {
                if (input.rateCommandRoll.rest) {
                    cyclicLeftRight = 0.0;
                    input.rateCommandRoll.ref  = bank;
                    input.rateCommandRoll.rate = 0.0;
                    pidReset(input.rateCommandRoll.pid);
                } else {
                    cyclicLeftRight = inputRateCommand(heli, deltaTime, ControlAxis::roll, cyclicLeftRight,
                        input.rollScheme == CyclicScheme::kb, deg(rollRate), bank, onGround);
                }
            }
        }
        /////////////////////////////////////////////////////////////////////////////////////////////
        // Flight Ctrl Lockout  /////////////////////////////////////////////////////////////////////
        /////////////////////////////////////////////////////////////////////////////////////////////
        if (fltControlLockout) {
            //The lockout is for the pilot's own controls - the feet are not locked out
            const double pedalOwn = autoPedal ? 0.0 : pedalLeftRight;
            if ((cyclicFwdAft < CENTER_TRIM_VAL && cyclicFwdAft > -CENTER_TRIM_VAL)
                && (cyclicLeftRight < CENTER_TRIM_VAL && cyclicLeftRight > -CENTER_TRIM_VAL)
                && (pedalOwn < CENTER_TRIM_VAL && pedalOwn > -CENTER_TRIM_VAL)) {
                input.flightControlLockOut = false;
            }
            if (settings.cyclicCenterTrimMode) {
                cyclicFwdAft    = 0.0;
                cyclicLeftRight = 0.0;
            }

            if (settings.pedalCenterTrimMode && !autoPedal) {
                pedalLeftRight = 0.0;
            }
        }
        /////////////////////////////////////////////////////////////////////////////////////////////
        // Auto Taxi Roll       /////////////////////////////////////////////////////////////////////
        /////////////////////////////////////////////////////////////////////////////////////////////
        //Rolling on the wheels with the roll key or mouse at rest, the hand holds the roll rate at zero:
        //cyclic into a turn as the aircraft leans out of it, and back off as it stands up
        if (rateRoll && settings.autoTaxi && onGround && hasWheels
            && std::abs(input.inputRoll) < RATECMD_DEADBAND && heli.state.gndSpeed >= AUTOPEDAL_TAXI_SPD) {
            //Roll rate + left, the cyclic's own sense
            input.autoTaxiRollOut = pidRun(input.pid_autoTaxiRoll, deltaTime, 0.0, deg(heli.state.angVelModelSpace.y));
        } else {
            pidReset(input.pid_autoTaxiRoll);
            input.autoTaxiRollOut = utilSmooth(input.autoTaxiRollOut, 0.0, deltaTime, AUTOTAXI_HAND_TIME);
        }
        cyclicLeftRight = std::clamp(cyclicLeftRight + input.autoTaxiRollOut, -1.0, 1.0);
        /////////////////////////////////////////////////////////////////////////////////////////////
        // Cyclic and Pedals    /////////////////////////////////////////////////////////////////////
        /////////////////////////////////////////////////////////////////////////////////////////////
        cyclicFwdAft    = actuator(heli, ControlAxis::pitch, cyclicFwdAft, inputLagValue);
        cyclicLeftRight = actuator(heli, ControlAxis::roll, cyclicLeftRight, inputLagValue);
        pedalLeftRight  = actuator(heli, ControlAxis::yaw, pedalLeftRight, inputLagValue);

        input.cyclicFwdAft    = cyclicFwdAft;
        input.cyclicLeftRight = cyclicLeftRight;
        if (!tailFrozen) {
            input.pedalLeftRight = pedalLeftRight;
        }
        /////////////////////////////////////////////////////////////////////////////////////////////
        // Collective           /////////////////////////////////////////////////////////////////////
        /////////////////////////////////////////////////////////////////////////////////////////////
        double collectiveValue    = input.collectiveOutput;
        const double collectiveIn = input.inputCollective;
        //Held - a flight director vertical mode driving the lever itself (fmc), or placed running in trim (trimSeedRunning).
        //Moving the collective takes it back and uncouples the mode - an axis has to meet the lever first, so nothing jumps.
        const std::array<const char*, 3> vertical{"ralt", "alt", "altp"};
        const bool coupled = std::any_of(vertical.begin(), vertical.end(), [&heli](const char* mode) { return fmcFdEngaged(heli, mode); });
        //However the mode let go
        if (coupled) input.collectivePickup = true;        if (input.collectivePickup
            && input.inputCollectiveMoved
            && (input.keyboardCollective || std::abs(collectiveIn - collectiveValue) < 0.03)) {
            for (const char* mode : vertical) {
                if (fmcFdEngaged(heli, mode)) fmcFdMode(heli, mode);
            }
            input.collectivePickup = false;
        }
        if (input.collectivePickup) {
            input.propCollState = PropCollState::off;
        } else {
            collectiveValue = propColl ? inputProportionalCollective(heli, deltaTime) : collectiveIn;
        }
        collectiveValue = actuator(heli, ControlAxis::collective, collectiveValue, inputLagValue);
        input.collectiveOutput = collectiveValue;
    }

    /////////////////////////////////////////////////////////////////////////////////////////////
    // To the rotors        /////////////////////////////////////////////////////////////////////
    /////////////////////////////////////////////////////////////////////////////////////////////
    //While the feet are not flying, the foot follows the pedal and no heading is held - they take both from where they are
    if (!piloted || !autoPedal) {
        const double foot      = std::clamp(inputFromTrim(input.pedalLeftRight, fmc.forceTrimPosYaw), -1.0, 1.0);
        input.autoPedalPos     = foot;
        input.autoPedalTrim    = foot;
        input.autoPedalHdgSet  = false;
        input.autoPedalKeyTime = 0.0;
        input.autoPedalTurn    = 0.0;
        input.autoPedalAsk     = 0.0;
        input.autoPedalPath.reset();
        input.autoPedalFeed.reset();
    }
    //Pilot and trim, SAS, the holds and mixing
    inputToRotors(heli, tailFrozen);
    //The pedals' mechanical lag, on where they end up
    if (piloted && !tailFrozen && heli.actuator.mechanicalControls && heli.actuator.mechanicalLagPedals > 0.0) {
        input.fltCtrlYawOut = actuatorLag(heli, ControlAxis::yaw, input.fltCtrlYawOut, 1.0 / heli.actuator.mechanicalLagPedals);
    }
}

}
