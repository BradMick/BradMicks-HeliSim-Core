/* ----------------------------------------------------------------------------
Function: inputVariables

Description:
    Initialises the pilot input state - cyclic, pedal and collective.

Parameters:
    heli   - The helicopter [Heli]
    config - The aircraft's HeliSim config [Config]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/input/input.h"

#include "functions/config/config.h"
#include "functions/core/core.h"
#include "functions/util/util.h"

namespace bmkhs {

void inputVariables(Heli& heli, const Config& config) {
    Input& input = heli.input;

    //Cyclic and pedal input - the SQF seeds each scheme's binds; the sim gives the axis that has it
    input.pitchAxis = 0.0;
    input.rollAxis  = 0.0;
    input.pedalAxis = 0.0;
    //Collective input - its binds at rest are the lever's middle
    input.collectiveAxis = 0.5;

    //Read here, where the SQF reads it in inputWrite each frame: the DLL keeps no config after coreConfig
    input.inputLagValue = getNumber(config, "inputLagValue");

    //What the player is asking for
    input.inputPitch           = 0.0;
    input.inputRoll            = 0.0;
    input.inputPedal           = 0.0;
    input.inputCollective      = 0.0;
    input.inputCollectiveMoved = false;
    //What the rotors get
    input.fltCtrlPitchOut = 0.0;
    input.fltCtrlRollOut  = 0.0;
    input.fltCtrlYawOut   = 0.0;
    input.fltCtrlCollOut  = 0.0;

    input.cyclicFwdAft         = 0.0;
    input.cyclicPitchValue     = 0.0;
    input.prevCyclicPitchValue = 0.0;

    input.cyclicLeftRight     = 0.0;
    input.cyclicRollValue     = 0.0;
    input.prevCyclicRollValue = 0.0;

    input.pedalLeftRight    = 0.0;
    input.pedalYawValue     = 0.0;
    input.prevPedalYawValue = 0.0;

    input.collectiveOutput = 0.0;
    input.collectivePickup = false;

    //Input state
    input.kbStickyInterupt     = false;
    input.flightControlLockOut = false;
    input.kbCollectiveUp       = false;
    input.kbCollectiveDn       = false;

    //Keyboard rate command: the attitude held, how long the key has been down, the rate asked for, the rates a tap
    //and a hold ask, the gains.
    //Resting, the FMC has the axis.
    for (auto [rateCommand, axis] : {std::pair{&input.rateCommandPitch, "Pitch"}, std::pair{&input.rateCommandRoll, "Roll"},
                                     std::pair{&input.rateCommandYaw, "Yaw"}}) {
        rateCommand->ref     = 0.0;
        rateCommand->held    = 0.0;
        rateCommand->on      = false;
        rateCommand->rate    = 0.0;
        rateCommand->settled = 0.0;
        rateCommand->rest    = false;
        std::vector<double> rates = configNumbers(getArray(config, std::string("rateCommand") + axis));
        if (rates.size() != 2) {
            utilConfigError(heli, std::string("[BMKHS] INPUT CONFIG ERROR: rateCommand") + axis
                + "[] {tap, held} is missing. The keys and mouse do nothing on that axis.");
            rates = {0.0, 0.0};
        }
        rateCommand->rateTap  = rates[0];
        rateCommand->rateHold = rates[1];
        std::vector<double> gains = configNumbers(getArray(config, std::string("pidRateCommand") + axis));
        if (gains.size() != 4) {
            utilConfigError(heli, std::string("[BMKHS] INPUT CONFIG ERROR: pidRateCommand") + axis
                + "[] {kp, ki, kd, limit} is missing. The rate command does nothing on that axis.");
            gains = {0.0, 0.0, 0.0, 0.0};
        }
        rateCommand->pid = pidCreate(gains[0], gains[1], gains[2], gains[3]);
    }

    //Auto taxi - with the wheels, not ported yet

    //Auto pedal
    input.autoPedalHdg      = heli.sim.direction;
    input.autoPedalRegime   = AutoPedalRegime::hdg;
    input.autoPedalPos      = 0.0;
    input.autoPedalTrim     = 0.0;
    input.autoPedalHdgSet   = true;
    input.autoPedalEaseTime = 0.0;
    input.autoPedalRawPrev  = 0.0;
    input.autoPedalSprung   = false;
    input.autoPedalClimb    = false;
    input.autoPedalKeyTime  = 0.0;
    input.autoPedalTapDeg   = 0.0;
    //The pedal at lift-off, fed in as skids get light. Skids without it is a config error.
    if (!isClass(config, "Wheels") && !isNumber(config, "autoPedalLiftoff")) {
        utilConfigError(heli, "[BMKHS] INPUT CONFIG ERROR: autoPedalLiftoff, the pedal at lift-off, is missing."
            " Auto pedal stays at neutral until the skids are off the ground.");
    }
    input.autoPedalLiftoff = getNumber(config, "autoPedalLiftoff");
    //The rate a held pedal asks for on the wheels. Wheels declared without it is a config error.
    if (isClass(config, "Wheels") && !isNumber(config, "autoPedalTaxiRate")) {
        utilConfigError(heli, "[BMKHS] INPUT CONFIG ERROR: Wheels declared but autoPedalTaxiRate is missing."
            " Auto pedal does not turn the aircraft on the wheels.");
    }
    input.autoPedalTaxiRate = getNumber(config, "autoPedalTaxiRate");
}

}
