#ifndef BMKHS_HELISIM_DLL_DCS_H
#define BMKHS_HELISIM_DLL_DCS_H

#include "functions/frame/frame.h"
#include "functions/input/input.h"
#include "functions/math/math.h"

#include <array>
#include <optional>
#include <string>
#include <vector>

namespace bmkhs {

struct Config;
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
    flightLog       = 20013,    //Enable Flight Log, on and off
    //The rest of Core's flight control actions, DCS_ACTIONS
    holdAltitude    = 20014,
    holdAttitude    = 20015,
    holdsOff        = 20016,
    beepTrimForward = 20017,
    beepTrimBack    = 20018,
    beepTrimLeft    = 20019,
    beepTrimRight   = 20020,
    altBeepUp       = 20021,
    altBeepDown     = 20022,
    parkingBrake    = 20023,
    tailWheelLock   = 20024,
    //The flight director: its modes, then each target up, down and synced
    fdRalt          = 20025,
    fdAlt           = 20026,
    fdAltp          = 20027,
    fdIas           = 20028,
    fdHdg           = 20029,
    fdNav           = 20030,
    fdHvr           = 20031,
    fdRaltUp        = 20032,
    fdRaltDown      = 20033,
    fdRaltSync      = 20034,
    fdAltUp         = 20035,
    fdAltDown       = 20036,
    fdAltSync       = 20037,
    fdAltpUp        = 20038,
    fdAltpDown      = 20039,
    fdAltpSync      = 20040,
    fdIasUp         = 20041,
    fdIasDown       = 20042,
    fdIasSync       = 20043,
    fdHdgUp         = 20044,
    fdHdgDown       = 20045,
    fdHdgSync       = 20046,
    //Its targets on an axis, -1..1 across their range
    fdRaltTarget    = 20047,
    fdAltTarget     = 20048,
    fdAltpTarget    = 20049,
    fdIasTarget     = 20050,
    fdHdgTarget     = 20051
};

//What ed_fm_get_param asks that the entry answers - ed_fm_param_enum's numbers
constexpr unsigned DCS_PARAM_PROPELLER_RPM       = 8;       //ED_FM_PROPELLER_0_RPM
constexpr unsigned DCS_PARAM_PROPELLER_INTEGRITY = 11;      //ED_FM_PROPELLER_0_INTEGRITY_FACTOR
constexpr unsigned DCS_PARAM_ENGINE_STRIDE       = 100;     //an engine's block: ED_FM_ENGINE_1_RPM - ED_FM_ENGINE_0_RPM
constexpr unsigned DCS_PARAM_ENGINE_END          = 2000;    //ED_FM_END_ENGINE_BLOCK
constexpr unsigned DCS_PARAM_GEAR_POST_STATE     = 2002;    //ED_FM_SUSPENSION_0_GEAR_POST_STATE
constexpr unsigned DCS_PARAM_SUSPENSION_STRIDE   = 10;      //a gear's block
constexpr unsigned DCS_PARAM_SUSPENSION_COUNT    = 11;      //ED_FM_SUSPENSION_0 to _10
constexpr unsigned DCS_PARAM_INTERNAL_FUEL       = 2119;    //ED_FM_FUEL_INTERNAL_FUEL
constexpr unsigned DCS_PARAM_TOTAL_FUEL          = 2120;    //ED_FM_FUEL_TOTAL_FUEL

//A control's command that came before Core was up
struct DcsPending {
    int command = 0;
    double value = 0.0;
};

//The stations DCS may number, 0 up
constexpr int DCS_STATIONS = 16;

//A gun's ammunition, as the pack declares it - class DcsGuns. DCS weighs a round as less than it is.
struct DcsGun {
    int station = -1;                   //DCS's number for its station, 0 up
    Vec3 arm;                           //where its rounds are, the frame Core flies in, m
    double roundMass = 0.0;             //one linked round, kg
    double roundMassDcs = 0.0;          //what DCS weighs it as, kg
};

//The fitted parts a pack may declare for DCS
constexpr int DCS_EQUIPMENT = 8;

//A part the aircraft shows and hides that DCS does not weigh, as the pack declares it - class DcsEquipment
struct DcsEquipment {
    double mass = 0.0;                  //kg
    Vec3 arm;                           //the frame Core flies in, m
};

//What the pack declares for DCS alone
struct DcsPack {
    double originHeight = 0.0;          //the model origin over the ground on its gear, m - the debug window's RALT is less it
    double pitch = 0.0;                 //deg, the DCS model drawn this much further nose up than the pack's sits - dcsFrame.cpp
    Vec3 origin;                        //the DCS model's origin in the frame Core flies in, m
    double gearHeight = 0.0;            //the pack model's origin over the ground on its gear, m: Core's height is the gear's, as Arma's getPosASL
    std::optional<Vec3> fuelArm;        //where all of the internal fuel is, the frame Core flies in, m; none at the main tank
    std::vector<DcsGun> guns;
    std::vector<DcsEquipment> equipment;    //no more than DCS_EQUIPMENT, in the order declared
};

//A load DCS's mass is without until dcsChangeMass has told DCS of it: fuel, what DCS leaves out of a gun's rounds, a fitted part.
struct DcsLoad {
    double mass = 0.0;                  //kg aboard
    Vec3 position;                      //body axes, m
    double told = 0.0;                  //kg DCS's mass has
    Vec3 toldPosition;                  //and where it has it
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
    //ed_fm_set_internal_fuel, ed_fm_set_external_fuel, ed_fm_unlimited_fuel
    bool fuelGiven = false;
    bool fuelUnlimited = false;
    DcsLoad internalFuel;
    DcsLoad externalFuel;
    int externalStation = -1;           //the station carrying a tank, -1 for none
    bool externalPlaced = false;        //the pack declares where the external tank is
    //dcsSetRounds, by station
    std::array<double, DCS_STATIONS> rounds{};
    std::array<DcsLoad, DCS_STATIONS> ammo;
    //dcsSetEquipment, in the order declared
    std::array<bool, DCS_EQUIPMENT> equipmentFitted{};
    std::array<DcsLoad, DCS_EQUIPMENT> equipment;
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

    std::vector<DcsPending> pending;    //the controls' commands since a start, given to Core once it is up

    //The frame's force at the center of mass and its moment, body axes - ed_fm_add_local_force and _moment
    Vec3 force;
    Vec3 moment;

    //Every load DCS's mass is told of
    std::array<DcsLoad*, 2 + DCS_STATIONS + DCS_EQUIPMENT> loads() {
        std::array<DcsLoad*, 2 + DCS_STATIONS + DCS_EQUIPMENT> all{&internalFuel, &externalFuel};
        for (int i = 0; i < DCS_STATIONS; ++i) all[2 + i] = &ammo[i];
        for (int i = 0; i < DCS_EQUIPMENT; ++i) all[2 + DCS_STATIONS + i] = &equipment[i];
        return all;
    }
};

Dcs& dcsEntry();
void dcsStart(const char* config, bool engineOn, bool inAir);
void dcsSim(Heli& heli);
void dcsVariables(Heli& heli, const Config& config);
void dcsFuelPlace(Heli& heli);
Vec3 dcsVectorToCore(const Heli& heli, Quantity quantity, const Vec3& value);
Vec3 dcsVectorFromCore(const Heli& heli, Quantity quantity, const Vec3& value);
Vec3 dcsPositionToCore(const Heli& heli, const Vec3& value);
Vec3 dcsPositionFromCore(const Heli& heli, const Vec3& value);
void dcsAmmoUpdate(Heli& heli);
void dcsEquipmentUpdate(Heli& heli);
void dcsFuelBurn(Heli& heli, double dt);
void dcsSetCommand(Heli& heli, int command, double value);

}

#endif
