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
#include "functions/core/core.hpp"
#include "functions/util/util.h"

namespace bmkhs {

void inputVariables(Heli& heli, const Config& config) {
    Input& input = heli.input;

    //Cyclic, pedal and collective input, per control scheme. The lever's binds at rest are its middle.
    input.pitchBinds      = ControlBinds{};
    input.rollBinds       = ControlBinds{};
    input.pedalBinds      = ControlBinds{};
    input.collectiveBinds = ControlBinds{};

    //Read here, where the SQF reads it in inputWrite each frame: the DLL keeps no config after coreConfig
    input.inputLagValue = getNumber(config, "inputLagValue");

    //What the player is asking for
    input.inputPitch           = 0.0;
    input.inputRoll            = 0.0;
    input.inputPedal           = 0.0;
    input.inputPedalBind       = 0.0;
    input.inputCollective      = 0.0;
    input.inputCollectiveMoved = false;
    input.inputCollectiveKey   = 0;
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

    //Proportional collective
    input.propCollState     = PropCollState::off;
    input.propCollLever     = 0.0;
    input.propCollTqLagged  = 0.0;
    input.propCollCmd       = 0.0;
    input.propCollClimbPrev = 0.0;
    input.propCollPress     = 0.0;
    input.propCollLevelTime = 0.0;
    input.propCollSlow      = true;
    input.propCollHeight    = 0.0;
    input.propCollRising    = false;
    input.propCollBank      = 0.0;
    input.propCollRoom      = 1.0;
    input.propCollEasing    = false;
    input.propCollWindows.clear();

    //Keyboard rate command: the attitude held, how long the key has been down, the rate asked for, the gains.
    //The rates a tap and a hold ask are the rotors': rotorVariables.
    //Resting, the FMC has the axis.
    for (auto [rateCommand, axis] : {std::pair{&input.rateCommandPitch, "Pitch"}, std::pair{&input.rateCommandRoll, "Roll"},
                                     std::pair{&input.rateCommandYaw, "Yaw"}}) {
        rateCommand->ref     = 0.0;
        rateCommand->held    = 0.0;
        rateCommand->on      = false;
        rateCommand->rate    = 0.0;
        rateCommand->settled = 0.0;
        rateCommand->rest    = false;
        std::vector<double> gains = configNumbers(getArray(config, std::string("pidRateCommand") + axis));
        if (gains.size() != 4) {
            utilConfigError(heli, std::string("[BMKHS] INPUT CONFIG ERROR: pidRateCommand") + axis
                + "[] {kp, ki, kd, limit} is missing. The rate command does nothing on that axis.");
            gains = {0.0, 0.0, 0.0, 0.0};
        }
        rateCommand->pid = pidCreate(gains[0], gains[1], gains[2], gains[3]);
    }

    //Auto taxi. The gains matter only with wheels; wheels declared without the row is a config error.
    input.autoTaxiRegime     = AutoTaxiRegime::off;
    input.autoTaxiSpd        = 0.0;
    input.autoTaxiOut        = 0.0;
    input.autoTaxiRollOut    = 0.0;
    input.autoTaxiPitchFloor = getNumber(config, "autoTaxiPitchFloor");
    const auto taxiGains = [&](const char* name, const char* lost) {
        std::vector<double> gains = configNumbers(getArray(config, name));
        if (gains.size() != 4) {
            if (isClass(config, "Wheels")) {
                utilConfigError(heli, std::string("[BMKHS] INPUT CONFIG ERROR: Wheels declared but ") + name
                    + "[] {kp, ki, kd, limit} is missing. " + lost);
            }
            gains = {0.0, 0.0, 0.0, 0.0};
        }
        return gains;
    };
    //Declared per kt of taxi speed error; the loop runs in m/s
    const std::vector<double> taxi = taxiGains("pidAutoTaxi", "Auto taxi does nothing.");
    input.pid_autoTaxi = pidCreate(taxi[0] * MPS_TO_KNOTS, taxi[1] * MPS_TO_KNOTS, taxi[2] * MPS_TO_KNOTS, taxi[3]);
    //Its roll, rolling on the wheels: the roll rate held at zero
    const std::vector<double> taxiRoll = taxiGains("pidAutoTaxiRoll", "Auto taxi does not level the aircraft in a turn.");
    input.pid_autoTaxiRoll = pidCreate(taxiRoll[0], taxiRoll[1], taxiRoll[2], taxiRoll[3]);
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
    //The collective's pedal: {pedal per unit of collective in the hover, kt it has faded out by, the pedal at flat pitch, + right: 0 left out}. Skids without it is a config error.
    std::vector<double> feedRow = configNumbers(getArray(config, "autoPedalCollective"));
    if (feedRow.size() != 2 && feedRow.size() != 3) {
        if (!isClass(config, "Wheels")) {
            utilConfigError(heli, "[BMKHS] INPUT CONFIG ERROR: autoPedalCollective[] {pedal per collective, kt} is missing."
                " Auto pedal does not move with the collective, and stays at neutral until the skids are off the ground.");
        }
        feedRow = {0.0, 0.0};
    }
    input.autoPedalFeedGain = feedRow[0];
    input.autoPedalFeedSpd  = feedRow[1] * KNOTS_TO_MPS;
    input.autoPedalFeedFlat = (feedRow.size() > 2) ? feedRow[2] : 0.0;
    input.autoPedalFeed.reset();
    input.autoPedalPath.reset();
    input.autoPedalTurn    = 0.0;
    input.autoPedalOver    = 0.0;
    input.autoPedalAsk     = 0.0;
    input.autoPedalYawPrev = 0.0;
    input.autoPedalSlowing = 0.0;
    //The rate a held pedal asks for on the wheels. Wheels declared without it is a config error.
    if (isClass(config, "Wheels") && !isNumber(config, "autoPedalTaxiRate")) {
        utilConfigError(heli, "[BMKHS] INPUT CONFIG ERROR: Wheels declared but autoPedalTaxiRate is missing."
            " Auto pedal does not turn the aircraft on the wheels.");
    }
    input.autoPedalTaxiRate = getNumber(config, "autoPedalTaxiRate");
}

}
