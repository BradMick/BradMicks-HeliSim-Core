#ifndef BMKHS_HELISIM_DLL_INPUT_H
#define BMKHS_HELISIM_DLL_INPUT_H

#include "functions/pid/pid.h"

#include <array>
#include <optional>
#include <string_view>
#include <vector>

namespace bmkhs {

struct Config;
struct Heli;

//The control schemes, as the SQF names them. The pedal's are its own: a gamepad's pedal is a button,
//with the keys, where its stick is an axis, with the HOTAS.
enum class CyclicScheme { kb, hotasGamepad, mouse };
enum class PedalScheme { kbGamepad, hotas, mouse };

//A control's axis - the SQF passes it by name
enum class ControlAxis { pitch, roll, yaw, collective };

//What has an axis: the keys, the sim's analog controls, or the mouse - each control names its own (CyclicScheme, PedalScheme)
enum class InputSource { keys, hotas, mouse };

//One scheme's binds on an axis, as the handlers keep them: each way's own value, 0..1
struct AxisBinds {
    double plus = 0.0;                  //forward, left, right pedal, raise
    double minus = 0.0;
    double position() const { return plus - minus; }
};

//An axis's binds, every scheme's kept apart, and where each that is not keys rested when another last took it (inputScheme)
struct ControlBinds {
    AxisBinds keys;
    AxisBinds hotas;
    AxisBinds mouse;
    double hotasRest = 0.0;
    double mouseRest = 0.0;

    const AxisBinds& of(CyclicScheme scheme) const {
        return (scheme == CyclicScheme::kb) ? keys : (scheme == CyclicScheme::hotasGamepad) ? hotas : mouse;
    }
    const AxisBinds& of(PedalScheme scheme) const {
        return (scheme == PedalScheme::kbGamepad) ? keys : (scheme == PedalScheme::hotas) ? hotas : mouse;
    }
};

//Auto pedal's regime: hdg in the hover, ntt accelerating, aero high and fast, taxi on the wheels
enum class AutoPedalRegime { hdg, ntt, aero, taxi };
//Auto taxi's: off, holding a taxi speed, taking off, climbing out of a rolling takeoff
enum class AutoTaxiRegime { off, taxi, takeoff, climb };
//The keyboard's proportional collective's (inputProportionalCollective):
//  off       not in use
//  standby   the altitude hold has the collective
//  ground    on the ground: the keys move the lever
//  climb     up held
//  descend   down held
//  level     released, easing the climb to nothing
//  hold      slow and level: the height captured is held
//  cruise    fast and level: the lever stays, but for the lift a bank costs
//  lowering  no engine drives the rotor: the lever is going to the bottom
//  direct    it is there: the keys move the lever
//The time used over one tier of a limit, s, and whether it has run out
struct PropCollWindow {
    double used = 0.0;
    bool spent  = false;
};

enum class PropCollState { off, standby, ground, climb, descend, level, hold, cruise, lowering, direct };
inline const char* propCollStateName(PropCollState state) {
    constexpr const char* NAMES[] = {"off", "standby", "ground", "climb", "descend", "level", "hold", "cruise", "lowering", "direct"};
    return NAMES[static_cast<int>(state)];
}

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
    //The binds, as inputAnalogHandler and inputNonAnalogHandler take them, and the scheme that has each axis - inputScheme's
    ControlBinds pitchBinds;            //+ forward
    ControlBinds rollBinds;             //+ left
    ControlBinds pedalBinds;            //+ right
    ControlBinds collectiveBinds;       //+ raise
    CyclicScheme pitchScheme = CyclicScheme::kb;
    CyclicScheme rollScheme = CyclicScheme::kb;
    PedalScheme pedalScheme = PedalScheme::kbGamepad;
    bool keyboardCollective = true;     //the keys have the collective; false, the lever

    std::optional<double> collectiveAxisPrev;   //the lever last frame; none until it has been read

    double inputLagValue = 0.0;         //the controls' mechanical lag, as the pack declares it

    //What the player is asking for
    double inputPitch = 0.0;
    double inputRoll = 0.0;
    double inputPedal = 0.0;
    double inputPedalBind = 0.0;        //the pedal as the binds have it, before mouse sensitivity: auto pedal's press and release
    double inputCollective = 0.0;
    bool inputCollectiveMoved = false;
    int inputCollectiveKey = 0;         //the key held: 1 up, -1 down, 0 neither
    //What the rotors get
    double fltCtrlPitchOut = 0.0;       //each the trim + or - 1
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

    //Auto taxi
    AutoTaxiRegime autoTaxiRegime = AutoTaxiRegime::off;
    double autoTaxiSpd = 0.0;           //taxi speed held, m/s + forward
    double autoTaxiOut = 0.0;           //its cyclic
    double autoTaxiPitchFloor = 0.0;    //deg
    double autoTaxiRollOut = 0.0;       //its roll cyclic, + left
    Pid pid_autoTaxi;
    Pid pid_autoTaxiRoll;               //the roll rate held at zero, rolling on the wheels

    //Proportional collective
    PropCollState propCollState = PropCollState::off;
    double propCollLever = 0.0;         //where it has the lever
    double propCollTqLagged = 0.0;      //the torque asked of the engines, PROPCOLL_TQ_LAG behind, Nm
    double propCollCmd = 0.0;           //climb asked for, m/s
    double propCollClimbPrev = 0.0;     //climb last frame, m/s
    double propCollPress = 0.0;         //the lever when the key went down
    double propCollLevelTime = 0.0;     //s leveling off
    bool propCollSlow = true;           //slow enough to hold a height
    double propCollHeight = 0.0;        //the height held, m AGL
    bool propCollRising = false;        //off the ground or climbing on the key, and not yet leveled
    double propCollBank = 0.0;          //lever added for the bank
    double propCollRoom = 1.0;          //room to the limit that stops the lever and the pedal, in bands of it
    bool propCollEasing = false;        //that limit's time has run out: back under it slowly
    std::vector<std::array<std::vector<PropCollWindow>, 3>> propCollWindows;    //the time used over each limit, by engine: torque, TGT, Ng, each by tier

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
    double autoPedalFeedGain = 0.0;     //the collective's pedal: per unit of collective in the hover
    double autoPedalFeedSpd = 0.0;      //m/s forward it has faded out by
    double autoPedalFeedFlat = 0.0;     //that pedal at flat pitch, + right
    std::optional<double> autoPedalFeed;    //that pedal last frame, + right; none until the feet have the pedals
    std::optional<double> autoPedalPath;    //the slip in trim, deg, kept through a pull or a push; none outside aero
    double autoPedalTurn = 0.0;         //the way the foot is turning it in the hover: -1 left, 1 right, 0 not
    double autoPedalOver = 0.0;         //that turn's pedal, from the trim
    double autoPedalAsk = 0.0;          //the yaw rate it asks for, eased in and out, deg/s, + right
    double autoPedalYawPrev = 0.0;      //deg/s last frame
    double autoPedalSlowing = 0.0;      //how fast the yaw is slowing, smoothed, deg/s2
    double autoPedalTaxiRate = 0.0;     //deg/s a held pedal asks on the wheels
};

void inputVariables(Heli& heli, const Config& config);
void inputUpdate(Heli& heli);
void inputAnalogHandler(Heli& heli, std::string_view name, double value);
void inputNonAnalogHandler(Heli& heli, std::string_view name, bool value);
void inputScheme(Heli& heli, ControlAxis axis, InputSource source);
bool inputRead(Heli& heli);
bool inputGiven(Heli& heli);
void inputWrite(Heli& heli, bool piloted);
void inputToRotors(Heli& heli, bool tailFrozen);
double inputFromTrim(double input, double trim);
double inputFromNeutral(double control, double neutral);
double inputCyclic(double input, double trim);
void inputCenterTrimMode(Heli& heli);
void inputControlHandle(Heli& heli, std::string_view name, bool state);
void stickyInterrupt(Heli& heli, bool state);
double inputRateCommand(Heli& heli, double deltaTime, ControlAxis axis, double key, bool isKeyboard, double measured,
    double attitude, bool onGround, double share = 1.0, double rest = 0.0, double ease = 0.0, double start = 0.0);
double inputAutoTaxi(Heli& heli, double deltaTime, double key);
double inputWeightOnWheels(const Heli& heli);
double inputTurnPedal(const Heli& heli, double rate);
double inputProportionalCollective(Heli& heli, double deltaTime);
void inputPowerRoom(Heli& heli, double deltaTime);
double inputAutoPedal(Heli& heli, double deltaTime, double pedalLeftRight, double climbShare);

}

#endif
