#ifndef BMKHS_HELISIM_DLL_DCS_H
#define BMKHS_HELISIM_DLL_DCS_H

#include "functions/input/input.h"
#include "functions/math/math.h"

#include <string>

namespace bmkhs {

struct Heli;

/* ----------------------------------------------------------------------------
The DCS entry. A pack's EFM hands each of DCS's EFM API calls
(wHumanCustomPhysicsAPI.h) to the dcs* export of the same name. The entry
turns what DCS gives into what Core reads of a sim, and hands Core's forces
and outputs back as DCS takes them. DCS calls an EFM with no aircraft, so it
flies Core's aircraft DCS_HELI.
---------------------------------------------------------------------------- */
constexpr int DCS_HELI = 0;

//What ed_fm_set_command brings. A key sends 1 pressed and 0 released.
enum class DcsCommand : int {
    //DCS's own axes, -1..1, in DCS's senses
    axisPitch       = 2001,     //+ aft
    axisRoll        = 2002,     //+ right
    axisRudder      = 2003,     //+ right pedal
    axisCollective  = 2004,     //-1 full up
    //Core's
    cyclicForward   = 20000,
    cyclicBackward  = 20001,
    cyclicLeft      = 20002,
    cyclicRight     = 20003,
    pedalLeft       = 20004,
    pedalRight      = 20005,
    collectiveUp    = 20006,
    collectiveDown  = 20007,
    forceTrim       = 20008,
    forceTrimPanic  = 20009,
    stickyInterrupt = 20010,
    enginesStart    = 20011,
    enginesStop     = 20012,
    //Core's debug
    flightLog       = 20013     //Enable Flight Log, on and off
};

//What ed_fm_get_param asks that the entry answers - ed_fm_param_enum's numbers
constexpr unsigned DCS_PARAM_PROPELLER_RPM       = 8;       //ED_FM_PROPELLER_0_RPM
constexpr unsigned DCS_PARAM_PROPELLER_INTEGRITY = 11;      //ED_FM_PROPELLER_0_INTEGRITY_FACTOR
constexpr unsigned DCS_PARAM_ENGINE_STRIDE       = 100;     //an engine's block: ED_FM_ENGINE_1_RPM - ED_FM_ENGINE_0_RPM
constexpr unsigned DCS_PARAM_ENGINE_END          = 2000;    //ED_FM_END_ENGINE_BLOCK
constexpr unsigned DCS_PARAM_GEAR_POST_STATE     = 2002;    //ED_FM_SUSPENSION_0_GEAR_POST_STATE
constexpr unsigned DCS_PARAM_SUSPENSION_STRIDE   = 10;      //a gear's block
constexpr unsigned DCS_PARAM_SUSPENSION_COUNT    = 11;      //ED_FM_SUSPENSION_0 to _10

//Each scheme's binds, as Core's handlers keep them - the last used has the axis
struct DcsBinds {
    double kbCyclicForward = 0.0;
    double kbCyclicBackward = 0.0;
    double kbCyclicLeft = 0.0;
    double kbCyclicRight = 0.0;
    double kbPedalLeft = 0.0;
    double kbPedalRight = 0.0;
    bool kbCollectiveUp = false;
    bool kbCollectiveDn = false;
    double hotasPitch = 0.0;            //Core's senses: + forward
    double hotasRoll = 0.0;             //+ left
    double hotasPedal = 0.0;            //+ right
    double hotasCollective = 0.5;       //the lever, 0..1
    CyclicScheme pitchScheme = CyclicScheme::kb;
    CyclicScheme rollScheme = CyclicScheme::kb;
    PedalScheme pedalScheme = PedalScheme::kbGamepad;
    bool keyboardCollective = true;
};

//What DCS has given, in its own axes and units
struct Dcs {
    std::string config;                 //the pack's declarations
    bool startPending = false;          //coreInit and coreConfig wait for the first frame, the sim's state in
    bool engineOn = false;              //the player's Engines Start and Stop - Arma's engineOn
    bool placedInAir = false;           //the start was ed_fm_hot_start_in_air

    //ed_fm_set_surface
    double surfaceHeight = 0.0;         //the terrain under the aircraft's center, m above sea level
    double surfaceHeightObjects = 0.0;  //the same, objects on it
    //ed_fm_set_atmosphere
    bool airGiven = false;
    double airTemperature = 0.0;        //K
    double airPressure = 0.0;           //Pa
    double airDensity = 0.0;            //kg/m3
    Vec3 airWind;                       //world axes, m/s, its turbulence in it
    //ed_fm_set_current_mass_state
    bool massGiven = false;
    double mass = 0.0;                  //kg
    Vec3 centerOfMass;                  //body axes, m
    //ed_fm_set_current_state - world axes
    Vec3 position;                      //m
    Vec3 velocity;                      //m/s
    Vec3 angularVelocity;               //rad/s, right-handed
    Vec3 forward;                       //the body's x axis
    Vec3 up;                            //and its y
    //ed_fm_set_current_state_body_axis
    double pitch = 0.0;                 //rad
    double roll = 0.0;                  //rad
    //ed_fm_suspension_feedback
    bool contact = false;               //a gear carried force since the last frame

    DcsBinds binds;

    //The frame's force at the center of mass and its moment, body axes - ed_fm_add_local_force and _moment
    Vec3 force;
    Vec3 moment;
};

Dcs& dcsEntry();
void dcsStart(const char* config, bool engineOn, bool inAir);
void dcsSim(Heli& heli);
void dcsInput(Heli& heli);
void dcsSetCommand(Heli& heli, int command, double value);

}

#endif
