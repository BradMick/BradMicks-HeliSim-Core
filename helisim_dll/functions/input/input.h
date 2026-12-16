#ifndef BMKHS_HELISIM_DLL_INPUT_H
#define BMKHS_HELISIM_DLL_INPUT_H

#include "functions/pid/pid.h"

#include <optional>
#include <string_view>

namespace bmkhs {

struct Config;
struct Heli;

//The control schemes, as the SQF names them. The pedal's are its own: a gamepad's pedal is a button,
//with the keys, where its stick is an axis, with the HOTAS.
enum class CyclicScheme { kb, hotasGamepad, mouse };
enum class PedalScheme { kbGamepad, hotas, mouse };

//A control's axis - the SQF passes it by name
enum class ControlAxis { pitch, roll, yaw, collective };

//Auto pedal's regime: hdg in the hover, ntt accelerating, aero high and fast, taxi on the wheels
enum class AutoPedalRegime { hdg, ntt, aero, taxi };

//One axis's keyboard rate command: the attitude held, how long the key has been down, the rate asked for, the pack's rates, its loop
struct RateCommand {
    double ref = 0.0;                   //the attitude held, deg
    double held = 0.0;                  //s the key has been down
    bool on = false;
    double rate = 0.0;                  //deg/s asked for
    double rateTap = 0.0;               //deg/s a key's tap asks
    double rateHold = 0.0;              //deg/s a held key asks, and full mouse travel
    double settled = 0.0;               //s settled
    bool rest = false;                  //pitch and roll: resting, the FMC has the axis
    Pid pid;
};

//The pilot's controls - what the sim's binds give, what the player asks for, and what the rotors get.
//inputVariables seeds it.
struct Input {
    //What the sim's binds give this frame - coreInput sets them. The SQF keeps each scheme's binds apart
    //and the last used has the axis; the sim gives the axis that has it, with its scheme.
    double pitchAxis = 0.0;             //+ forward, -1..1
    double rollAxis = 0.0;              //+ left
    double pedalAxis = 0.0;             //+ right
    CyclicScheme pitchScheme = CyclicScheme::kb;
    CyclicScheme rollScheme = CyclicScheme::kb;
    PedalScheme pedalScheme = PedalScheme::kbGamepad;
    bool keyboardCollective = true;     //the keys have the collective; false, the lever
    bool kbCollectiveUp = false;        //the raise key held
    bool kbCollectiveDn = false;        //the lower key held
    double collectiveAxis = 0.5;        //the lever, 0..1 - its binds' raise less lower, taken to 0..1
    std::optional<double> collectiveAxisPrev;   //the lever last frame; none until it has been read

    double inputLagValue = 0.0;         //the controls' mechanical lag, as the pack declares it

    //What the player is asking for
    double inputPitch = 0.0;
    double inputRoll = 0.0;
    double inputPedal = 0.0;
    double inputCollective = 0.0;
    bool inputCollectiveMoved = false;
    //What the rotors get
    double fltCtrlPitchOut = 0.0;       //-1 to 1
    double fltCtrlRollOut = 0.0;
    double fltCtrlYawOut = 0.0;
    double fltCtrlCollOut = 0.0;

    //Where the controls are, over their trim, and keyboard sticky's accumulated values
    double cyclicFwdAft = 0.0;
    double cyclicPitchValue = 0.0;
    double prevCyclicPitchValue = 0.0;
    double cyclicLeftRight = 0.0;
    double cyclicRollValue = 0.0;
    double prevCyclicRollValue = 0.0;
    double pedalLeftRight = 0.0;
    double pedalYawValue = 0.0;
    double prevPedalYawValue = 0.0;
    double collectiveOutput = 0.0;      //the collective, 0 to 1
    bool collectivePickup = false;      //the collective held where it is until the pilot's meets it

    bool kbStickyInterupt = false;
    bool flightControlLockOut = false;

    RateCommand rateCommandPitch;
    RateCommand rateCommandRoll;
    RateCommand rateCommandYaw;

    //Auto pedal
    double autoPedalHdg = 0.0;          //the heading held, deg
    AutoPedalRegime autoPedalRegime = AutoPedalRegime::hdg;
    double autoPedalPos = 0.0;          //where the feet have the pedals
    double autoPedalTrim = 0.0;         //the pedal that holds the heading
    bool autoPedalHdgSet = true;        //heading captured
    double autoPedalEaseTime = 0.0;     //s since the pedal was released, until it is
    double autoPedalRawPrev = 0.0;      //the pilot's raw pedal, last frame
    bool autoPedalSprung = false;       //an analog pedal springing back - released
    bool autoPedalClimb = false;        //a pedal held through lift-off, until AUTOTAXI_BLEND_FT
    double autoPedalKeyTime = 0.0;      //s the pedal has been held
    double autoPedalTapDeg = 0.0;       //deg tapped, not yet in the heading held, + right
    double autoPedalLiftoff = 0.0;      //the pedal at lift-off from skids, + right
    double autoPedalTaxiRate = 0.0;     //deg/s a held pedal asks on the wheels
};

void inputVariables(Heli& heli, const Config& config);
void inputUpdate(Heli& heli);
bool inputRead(Heli& heli);
void inputWrite(Heli& heli, bool piloted);
void inputToRotors(Heli& heli, bool tailFrozen);
double inputGetInterp(double currentInput, double previousInput);
void inputCenterTrimMode(Heli& heli);
void inputControlHandle(Heli& heli, std::string_view name, bool state);
void stickyInterrupt(Heli& heli, bool state);
double inputRateCommand(Heli& heli, double deltaTime, ControlAxis axis, double key, bool isKeyboard, double measured,
    double attitude, bool onGround, double share = 1.0, double rest = 0.0, double ease = 0.0, double start = 0.0);
double inputAutoPedal(Heli& heli, double deltaTime, double pedalLeftRight, double climbShare);

}

#endif
