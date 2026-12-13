/* ----------------------------------------------------------------------------
Function: inputWrite

Description:
    Turns the player's input (input*) into the control positions and what the rotors get.

    Auto taxi and its roll need the wheels, and the flight director's modes and
    the attitude hold's the FMC - not ported yet.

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
    //Hydraulic boost is mechanical control, it never freezes. Unsupplied, everything else does.
    const bool boost      = heli.actuator.hydBoost;
    const bool frozen     = !boost && !heli.fltCtrlsSupplied;
    //The tail rotor, lost by having no hydraulic authority to move it or no drive turning it
    const bool tailFrozen = frozen || (!boost && !heli.tailRtrSupplied) || !heli.tailRtrDriven;

    //The rate command, per axis: the mouse's, and the keyboard's unless sticky has it
    const bool ratePitch = piloted && !frozen
        && (input.pitchScheme == CyclicScheme::mouse || (input.pitchScheme == CyclicScheme::kb && !settings.keyboardStickyPitch));
    const bool rateRoll = piloted && !frozen
        && (input.rollScheme == CyclicScheme::mouse || (input.rollScheme == CyclicScheme::kb && !settings.keyboardStickyRoll));
    if (!ratePitch) { input.rateCommandPitch.on = false; input.rateCommandPitch.rest = false; }
    if (!rateRoll)  { input.rateCommandRoll.on  = false; input.rateCommandRoll.rest  = false; }

    //Frozen controls stay where they were
    if (frozen) return;

    //Auto pedal is the feet of a player without pedals - HOTAS pedals in use, it is ignored
    const bool autoPedal = settings.autoPedal && input.pedalScheme != PedalScheme::hotas;

    if (piloted) {
        const double deltaTime        = heli.state.deltaTime;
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
        //Auto taxi - with the wheels, not ported yet
        /////////////////////////////////////////////////////////////////////////////////////////////
        // Rate Command and the FMC ////////////////////////////////////////////////////////////////
        /////////////////////////////////////////////////////////////////////////////////////////////
        //The FMC has an axis: force trim on, and the attitude hold or a director mode on it.
        //AttitudeHold's alwaysOn and the director's modes come with the FMC - not ported yet.
        const bool fmcHold  = fmc.fmcAttHoldAvail && fmc.attHoldActive;
        const bool fmcPitch = heli.trim.trimOn && fmc.fmcPitchOn && fmcHold;
        const bool fmcRoll  = heli.trim.trimOn && fmc.fmcRollOn && fmcHold;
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
            //Climbing out of a rolling takeoff, the forward key's share of its rate grows with height and the
            //rest holds the auto taxi pitch floor - with auto taxi, not ported yet
            //Resting: cyclic on its trim, the attitude held follows the aircraft
            if (ratePitch) {
                if (input.rateCommandPitch.rest) {
                    cyclicFwdAft = 0.0;
                    input.rateCommandPitch.ref  = pitch;
                    input.rateCommandPitch.rate = 0.0;
                    pidReset(input.rateCommandPitch.pid);
                } else {
                    cyclicFwdAft = inputRateCommand(heli, deltaTime, ControlAxis::pitch, cyclicFwdAft,
                        input.pitchScheme == CyclicScheme::kb, deg(pitchRate), pitch, onGround);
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
        //Rolling on the wheels, the hand holds the roll rate at zero - with the wheels, not ported yet
        cyclicLeftRight = std::clamp(cyclicLeftRight, -1.0, 1.0);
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
        //A flight director vertical mode drives the lever itself, and moving the collective takes it
        //back - with the FMC, not ported yet
        const double collectiveValue = actuator(heli, ControlAxis::collective, input.inputCollective, inputLagValue);
        input.collectiveOutput = collectiveValue;
    }

    /////////////////////////////////////////////////////////////////////////////////////////////
    // To the rotors        /////////////////////////////////////////////////////////////////////
    /////////////////////////////////////////////////////////////////////////////////////////////
    //While the feet are not flying, the foot follows the pedal - they take it from where it is
    if (!piloted || !autoPedal) {
        input.autoPedalPos = inputGetInterp(input.pedalLeftRight, fmc.forceTrimPosYaw);
    }
    //Pilot and trim, SAS, the holds and mixing - each reaches its trim ± 1
    const double ftPitch = fmc.forceTrimPosPitch;
    const double ftRoll  = fmc.forceTrimPosRoll;
    const double ftYaw   = fmc.forceTrimPosYaw;
    const double pitch = inputGetInterp(input.cyclicFwdAft, ftPitch)
        + fmc.fmcSasPitchOut + fmc.fmcAttHoldCycPitchOut + fmc.mixPitchOut;
    const double roll  = inputGetInterp(input.cyclicLeftRight, ftRoll)
        + fmc.fmcSasRollOut + fmc.fmcAttHoldCycRollOut + fmc.mixRollOut;
    const double yaw   = inputGetInterp(input.pedalLeftRight, ftYaw)
        + fmc.fmcSasYawOut + fmc.fmcHdgHoldPedalYawOut + fmc.mixYawOut;
    const double coll  = input.collectiveOutput + fmc.fmcAltHoldCollOut + fmc.mixCollOut;

    input.fltCtrlPitchOut = std::clamp(pitch, ftPitch - 1.0, ftPitch + 1.0);
    input.fltCtrlRollOut  = std::clamp(roll, ftRoll - 1.0, ftRoll + 1.0);
    input.fltCtrlCollOut  = coll;
    if (!tailFrozen) {
        input.fltCtrlYawOut = std::clamp(yaw, ftYaw - 1.0, ftYaw + 1.0);
    }
}

}
