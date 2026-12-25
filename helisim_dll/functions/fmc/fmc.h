#ifndef BMKHS_HELISIM_DLL_FMC_H
#define BMKHS_HELISIM_DLL_FMC_H

#include "functions/config/config.h"
#include "functions/math/math.h"
#include "functions/pid/pid.h"
#include "functions/var/var.h"

#include <array>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace bmkhs {

struct Heli;

//The holds' sub-modes, as the SQF names them
enum class AttSubMode { pos, vel, att, spd };
enum class AltSubMode { rad, bar };
enum class HdgSubMode { hdg, trn, yaw, aut };

//The FMC's features as a pack declares them - class FMC, fmc.hpp. One not declared does not exist. The gains run in
//SI; every other field is in the pack's units.
struct Sas {
    ConfigArray gate;
    std::array<double, 3> authority{};  //{pitch, roll, yaw}
    Pid pitch;
    Pid roll;
    Pid yaw;
};

struct AttitudeHold {
    ConfigArray gate;
    std::array<bool, 4> subModes{};     //declared, by AttSubMode
    double posBelowKts = 0.0;
    double velBelowKts = 0.0;
    double attBelowKts = 0.0;
    double authority = 0.0;
    double alwaysOn = 0.0;
    double spdAboveKts = 0.0;
    double breakout = 0.0;
    std::array<double, 2> trimGain{};   //{pitch, roll}
    Pid posPitch;
    Pid posRoll;
    Pid attPitch;
    Pid attRoll;
    Pid spdPitch;
};

struct AltitudeHold {
    ConfigArray gate;
    double radBelowFt = 0.0;
    double radBelowKts = 0.0;
    double engageFpm = 0.0;
    double collBand = 0.0;
    double dropAboveTq = 0.0;
    std::vector<double> beep;           //{step ft, rate ft/s, fast rate ft/s, fast after s}, or empty
    Pid rad;
    Pid bar;
};

struct HeadingHold {
    ConfigArray gate;
    bool hasYaw = false;                //declares "yaw"
    bool hasTrn = false;                //declares "trn"
    double hdgBelowKts = 0.0;
    double blendToKts = 0.0;
    double authority = 0.0;
    double trnEnterBankDeg = 0.0;
    std::array<double, 3> breakout{};   //pedal, by the attitude hold's {pos, vel, att}
    std::array<double, 3> trnExit{};    //{bank deg, yaw rate deg/s, held s}
    Pid hdg;
    Pid trn;
};

//A flight director target's range, in m, m/s or deg
struct FdTarget {
    double min = 0.0;
    double max = 0.0;
    double step = 0.0;
    bool wraps = false;
};

struct FlightDirector {
    ConfigArray gate;
    std::vector<std::string> modes;     //of "ralt" "alt" "altp" "ias" "hdg" "nav" "hvr"
    std::map<std::string, FdTarget, std::less<>> targets;
    double altGain = 0.0;
    double vsMaxFpm = 0.0;
    double vsAccelFpm = 0.0;
    double tqBand = 0.0;
    double tqFpmGain = 0.0;
    double captureFt = 0.0;
    double iasAccelKts = 0.0;
    double maxPitchDeg = 0.0;
    double pitchRateDps = 0.0;
    double maxBankDeg = 0.0;
    double turnRateDps = 0.0;
    double bankPerDeg = 0.0;
    double rollRateDps = 0.0;
    double bankAboveKts = 0.0;
    double hvrDecelKts = 0.0;
    double floorKts = 0.0;
    double collAuthority = 0.0;
    double cycAuthority = 0.0;
    double pedAuthority = 0.0;
    Pid vs;
    Pid ias;
    Pid pitch;
    Pid roll;
    Pid yaw;
    Pid hvrPitch;
    Pid hvrRoll;

    //What each mode is asking for as it is eased, none until the mode has started: climb m/s, airspeed m/s, pitch and bank deg
    std::optional<double> climbRef;
    std::optional<double> iasRef;
    std::optional<double> pitchRef;
    std::optional<double> bankRef;
    //HVR: the ground velocity asked for and the attitude that holds it, {right, forward} and {pitch, bank}
    std::optional<std::array<double, 2>> hvrRef;
    std::optional<std::array<double, 2>> hvrBase;
    bool hvrHeld = false;               //the attitude hold has the spot
    bool hvrBeeped = false;             //holding a beeped velocity
    std::optional<std::array<double, 2>> gndVelPrev;
    std::array<double, 2> gndAcc{};     //filtered, m/s2
    std::optional<double> collBase;     //the lever where a vertical mode coupled
    std::array<double, 4> log{};        //for the flight log: climb m/s, pitch, bank, torque headroom
};

//One control mix - class ControlMixing
struct ControlMix {
    std::string name;
    bool fromPedal = false;             //its source: the pedal, or the collective
    std::size_t target = 0;             //pitch, roll, yaw, collective
    std::vector<std::array<double, 2>> table;
    std::vector<std::array<double, 2>> airspeed;    //by kt, or empty
    ConfigArray gate;
};

//The altitude beep, held
struct AltBeepHeld {
    double sign = 0.0;
    double pressed = 0.0;               //mission time, s
    bool stepped = false;
};

//The axes the flight director holds, and their outputs
struct FdOutput {
    std::optional<double> coll;
    std::optional<double> pitch;
    std::optional<double> roll;
    std::optional<double> yaw;
};

//The FMC: what the pack declares, its modes and references, and what it adds to the controls. fmcVariables seeds it.
struct Fmc {
    std::optional<Sas> sas;
    std::optional<AttitudeHold> attitudeHold;
    std::optional<AltitudeHold> altitudeHold;
    std::optional<HeadingHold> headingHold;
    std::optional<FlightDirector> flightDirector;
    std::vector<ControlMix> mixes;

    Pid pid_autoPedalHdg;
    Pid pid_autoPedalNtt;
    Pid pid_autoPedalAero;

    //What the FMC and the control mixes add to the controls
    double fmcAttHoldCycPitchOut = 0.0;
    double fmcSasPitchOut = 0.0;
    double fmcSasRollOut = 0.0;
    double fmcHdgHoldPedalYawOut = 0.0;
    double fmcSasYawOut = 0.0;
    double fmcAltHoldCollOut = 0.0;
    double fmcAttHoldCycRollOut = 0.0;
    double mixPitchOut = 0.0;
    double mixRollOut = 0.0;
    double mixYawOut = 0.0;
    double mixCollOut = 0.0;

    //The channel switches
    bool fmcPitchOn = true;
    bool fmcRollOn = true;
    bool fmcYawOn = true;
    bool fmcCollOn = true;
    bool fmcTrimOn = true;
    //Declared and its gate holding - set by fmc
    bool fmcSasAvail = false;
    bool fmcAttHoldAvail = false;
    bool fmcAltHoldAvail = false;
    bool fmcHdgHoldAvail = false;
    bool fmcFdAvail = false;

    //Flight director: the pack's active waypoint, posASL, and where it is. Its modes and targets are variables,
    //bmkhs_fd_<mode> and bmkhs_fdTgt_<target>.
    std::optional<Vec3> fdWaypoint;
    double fdWptBearing = -1.0;         //deg, -1 with none
    double fdWptDistance = -1.0;        //m, -1 with none
    struct Blend { double weight = 0.0; double last = 0.0; };
    std::array<Blend, 3> fmcFdBlend;    //pitch, roll, yaw: the director's share of the axis and its last output

    //Force trim
    bool forceTrimInterupted = false;
    double forceTrimPosPitch = 0.0;
    double forceTrimPosRoll = 0.0;
    double forceTrimPosYaw = 0.0;

    //Attitude hold
    bool attHoldActive = false;
    AttSubMode attHoldSubMode = AttSubMode::pos;
    Vec3 attHoldDesiredPos;                         //m, z over the ground
    std::array<double, 2> attHoldDesiredVel{};      //m/s, {left, forward}
    std::array<double, 2> attHoldDesiredAtt{};      //deg, {pitch, roll}
    double attHoldDesiredSpd = 0.0;                 //KTAS, m/s
    bool attHoldSpdPending = false;                 //the airspeed is captured once it settles
    std::optional<double> attHoldSpdSetPitch;       //the pitch the speed loop asked for last, deg
    std::optional<double> attHoldSpdLimit;          //its limit from level, deg, once it has run
    std::optional<double> attHoldSpdPrev;           //airspeed last frame, m/s
    double attHoldSpdRate = 0.0;                    //filtered, m/s2
    bool attHoldBeeping = false;

    //Altitude hold
    bool altHoldActive = false;
    double altHoldDesiredAlt = 0.0;                 //m
    AltSubMode altHoldSubMode = AltSubMode::rad;
    double altHoldCollRef = 0.0;
    std::optional<AltBeepHeld> altBeepHeld;

    //Heading hold
    bool hdgHoldActive = false;
    double hdgHoldDesiredHdg = 0.0;                 //deg
    double hdgHoldDesiredSideslip = 0.0;            //g
    HdgSubMode hdgHoldSubMode = HdgSubMode::hdg;
    double hdgHoldTrnSettle = 0.0;                  //s settled
    double hdgHoldBankDeg = 0.0;                    //the bank it asks the attitude hold for
};

//Each control mix's sum: pitch (+ fwd), roll (+ left), yaw (+ right pedal), collective (+ up)
using ControlMixing = std::array<double, 4>;

void fmcVariables(Heli& heli, const Config& config);
std::span<const BoundVar> fmcBound();
void fmc(Heli& heli);
std::array<double, 2> fmcAttitudeHold(Heli& heli, bool on);
void fmcAttitudeHoldEnable(Heli& heli, bool byPilot = false);
double fmcAltitudeHold(Heli& heli, bool on);
void fmcAltitudeHoldEnable(Heli& heli);
double fmcHeadingHold(Heli& heli, bool on);
void fmcHoldModesDisable(Heli& heli);
std::array<double, 3> fmcSas(Heli& heli, bool on);
ControlMixing fmcControlMixing(const Heli& heli, double coll);
FdOutput fmcFlightDirector(Heli& heli, bool on);
bool fmcFdEngaged(const Heli& heli, std::string_view mode);
void fmcFdMode(Heli& heli, std::string_view mode, bool capture = true);
void fmcFdStep(Heli& heli, std::string_view target, double dir);
void fmcFdSync(Heli& heli, std::string_view target, bool snap = true);
void fmcFdTarget(Heli& heli, std::string_view target, double value, bool snap = true);
void fmcSetChannel(Heli& heli, std::string_view channel, bool state);

}

#endif