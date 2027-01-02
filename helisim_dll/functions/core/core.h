#ifndef BMKHS_HELISIM_DLL_CORE_H
#define BMKHS_HELISIM_DLL_CORE_H

#include "functions/actuator/actuator.h"
#include "functions/aeroSurface/aeroSurface.h"
#include "functions/airfoil/airfoil.h"
#include "functions/controls/controls.h"
#include "functions/damage/damage.h"
#include "functions/debug/debug.h"
#include "functions/engine/engine.h"
#include "functions/environment/environment.h"
#include "functions/fmc/fmc.h"
#include "functions/frame/frame.h"
#include "functions/dcs/dcs.h"
#include "functions/fuel/fuel.h"
#include "functions/fuselage/fuselage.h"
#include "functions/input/input.h"
#include "functions/mass/mass.h"
#include "functions/math/math.h"
#include "functions/rigidBody/rigidBody.h"
#include "functions/rotor/rotor.h"
#include "functions/state/state.h"
#include "functions/suspension/suspension.h"
#include "functions/systems/systems.h"
#include "functions/transmission/transmission.h"
#include "functions/trim/trim.h"
#include "functions/util/util.h"
#include "functions/var/var.h"
#include "functions/wing/wing.h"

#include <cstdint>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace bmkhs {

struct Config;

//Something that happened, for the entry to hand to the pack - utilNotify
struct Event {
    std::string name;
    std::vector<VarValue> data;
};

//A hitpoint Core has damaged or repaired, for the entry to write to the sim's aircraft - damageSet
struct DamageWrite {
    std::string hitPoint;
    double damage = 0.0;
};

//What is aboard, as the sim has it. Core totals it by the pack's tables (massUpdate); each list is in its table's order.
struct SimLoad {
    std::vector<bool> seatOccupied;             //Seats: someone is in it
    std::vector<double> equipmentPhase;         //Equipment: its animation source's phase
    std::vector<double> emptyVariantPhase;      //EmptyMassVariants: its animation's phase
    std::vector<std::pair<std::string, double>> magazines;     //every turret's, name and rounds
    std::vector<std::string> pylonMagazines;    //by pylon, "" for an empty one
    std::vector<double> pylonAmmo;              //by pylon
};

//The surface under a wheel, by a ray from above it down to its full extension
struct SimWheelGround {
    bool hit = false;
    double height = 0.0;                        //ASL, m
};

//What the caller's sim says of one helicopter. Each is named for the command the SQF reads it with.
struct Sim {
    Vec3 posASL;                    //getPosASL, m
    Vec3 posWorld;                  //getPosWorld - its model center, ASL, m
    double terrainHeightASL = 0.0;  //getTerrainHeightASL under it, m
    Vec3 velocity;                  //velocity - world space, m/s
    Vec3 velocityModelSpace;        //velocityModelSpace, m/s
    Vec3 angularVelocityModelSpace; //angularVelocityModelSpace, rad/s
    double direction = 0.0;         //direction - heading, deg clockwise from north
    Vec3 vectorDir;                 //vectorDir - its forward axis in world space
    Vec3 vectorUp;                  //vectorUp - its up axis in world space
    Vec3 pos;                       //getPos - z is its height above the ground under it, m
    double pitch = 0.0;             //BIS_fnc_getPitchBank - deg, + nose up
    double bank = 0.0;              //BIS_fnc_getPitchBank - deg, + right
    bool isTouchingGround = false;  //isTouchingGround
    bool epeContactStart = false;   //EpeContactStart - it touched something since the last frame
    bool crewHasPlayer = false;     //crew and isPlayer - a player is aboard
    bool currentPilotIsPlayer = false;  //currentPilot is player, and the aircraft local - this machine flies it
    bool isEngineOn = false;        //isEngineOn - without systems, what wakes the aircraft and its engines
    bool placedInAir = false;       //the sim placed it in the air - a running start trims there. Arma says no such thing
    //getHitPointDamage, by hitpoint. One the sim does not name reads -1.
    std::unordered_map<std::string, double> hitPointDamage;

    //The air, where the sim has its own, as DCS does. Core's environment is not solved then.
    bool airGiven = false;
    double airTemperature = 0.0;    //deg C
    double airPressure = 0.0;       //hPa
    double airDensity = 0.0;        //kg/m3
    Vec3 airWind;                   //world space, m/s, its gusts already in it

    Vec3 centerOfMass;              //getCenterOfMass - in the aircraft's axes, m
    bool movesAircraft = false;     //the sim moves it by Core's forces alone, as DCS does. Core's rigid body is never on then
    //The pilot's controls, where the sim has read its own binds, as Arma's fn_inputRead does. Core's inputRead is not run then.
    bool inputGiven = false;
    bool piloted = false;           //this machine's player flies it
    int pitchScheme = 0;            //what has each axis: 0 keys, 1 stick, pedals or lever, 2 mouse
    int rollScheme = 0;
    int pedalScheme = 0;
    bool keyboardCollective = true;
    double inputPitch = 0.0;        //+ forward
    double inputRoll = 0.0;         //+ left
    double inputPedal = 0.0;        //+ right
    double inputPedalBind = 0.0;    //as the binds have it, before mouse sensitivity
    double inputCollective = 0.0;   //0..1
    bool inputCollectiveMoved = false;
    int inputCollectiveKey = 0;     //the key held: 1 up, -1 down, 0 neither
    //The mass, where the sim owns it, as DCS does. Core's own totalling is not run then.
    bool massGiven = false;
    double mass = 0.0;              //getMass, kg
    SimLoad load;                   //where it does not: what is aboard

    double fuel = 0.0;              //fuel - the sim's fraction of the aircraft's fuel
    bool timeAccelerated = false;   //accTime over 1
    std::vector<SimWheelGround> wheelGround;    //one to a wheel, in the order declared
    bool wheelsPlaced = false;      //this frame the entry sat the aircraft on its wheels (fn_suspensionPlace)
    bool moved = false;             //Zeus put it where it is since the last frame (fn_rigidBodyMoved)
};

//What the caller's sim says of the mission - the same for every helicopter
struct Mission {
    double missionTime = 0.0;       //CBA_missionTime, s
    double dayTime = 12.0;          //dayTime, hours
    double sunrise = -1.0;          //BIS_fnc_sunriseSunsetTime, hours. No sunrise or sunset is no daily cycle
    double sunset = -1.0;
    double overcast = 0.0;          //0..1
    double rain = 0.0;              //0..1
    double fog = 0.0;               //0..1
    double gusts = 0.0;             //0..1
    Vec3 wind;                      //wind - world space, m/s
};

//Core's settings. coreSettings starts them where the SQF's are by default, not these defaults.
struct Settings {
    int helisimEnvironment = 0;     //the environment setting, as core.hpp numbers them
    bool windDisabled = false;

    //Controls
    bool autoTaxi = true;
    bool cyclicCenterTrimMode = false;
    bool pedalCenterTrimMode = false;
    bool springlessCyclic = false;
    bool springlessPedals = false;
    bool keyboardStickyPitch = false;
    bool keyboardStickyRoll = false;
    bool keyboardGamepadStickyYaw = false;
    bool autoPedal = false;
    bool proportionalCollective = false;
    double mouseSense = 0.0;        //0.1 to 1

    //Testing
    double testGwt = 0.0;           //Fixed Test Gross Weight, kg; 0 for none
    bool flightLog = false;         //Enable Flight Log - debugFlightLog's rows to Core's log
    bool forcesDebug = false;       //each force generator keeps its rows, for the SQF's own flight log
    bool keepsForces() const { return flightLog || forcesDebug; }
};

//One helicopter - what the SQF keeps as variables on the aircraft
struct Heli {
    bool initialised = false;
    bool configured  = false;
    bool useSystems  = false;
    bool useCoreRigidBody = false;      //Core turns and moves the aircraft itself in flight; off, the sim's physics does
    bool noseFree() const { return useCoreRigidBody || sim.movesAircraft; }    //the forces alone turn it. Arma's own physics holds the nose

    Sim sim;
    std::vector<std::string> netNames;  //the networked variables, in order - netNamesMake
    std::uint32_t netLayout = 0;        //a number made from them: two machines whose packs differ do not have the same
    bool netReceived = false;           //its state is the owner's, by coreNetReceive, and not flown here since
    Vars vars;                          //what a pack names: switches, components, tanks, modes
    std::vector<Event> events;                  //since the entry last took them
    std::vector<DamageWrite> damageWrites;      //the same
    std::optional<bool> engineOnWrite;          //the sim's own engine is to be switched so - engineOn
    std::optional<double> fuelWrite;            //the sim's fuel fraction is to be this - setFuel
    bool massWritten = false;                   //Core has worked out mass.gwt and sim.centerOfMass - setMass, setCenterOfMass
    Frame frame;
    State state;
    Environment environment;
    Mass mass;
    std::vector<FuelTank> fuelTanks;            //in the order declared
    Fuel fuel;
    Damage damage;
    DcsPack dcsPack;                            //what the pack declares for DCS alone
    Suspension suspension;
    RigidBody rigidBody;

    std::vector<Engine> engines;
    double engDesignRpm = 0.0;                  //power turbine rpm at 100% Np - the shaft reference
    bool engineInitialised = false;             //the levers and engine states are seeded once
    bool engFirstFrame = true;                  //the engine switch not read yet: on at the first frame is placed running
    std::vector<EngineRuntime> engineRuntime;   //one to an engine, in step with engines
    bool isSingleEng = false;                   //one engine's torque is below 51% of another's

    Systems systems;
    Controls controls;                          //the cockpit's switches and levers
    Input input;
    Fmc fmc;
    Trim trim;
    Actuator actuator;

    //Transmission
    double xmsnOutputRpm = 0.0;                 //its speed at the engines' shaft, rpm
    double xmsnDeltaRpm = 0.0;                  //what the last frame added to it, rpm

    std::vector<double> nrLimits;               //Nr - {normal low, normal high, high rotor, maximum}
    std::array<double, 2> cyclicNeutral{};      //where the cyclic leaves the blades level, {pitch + forward, roll + left}: the trim rests there on the ground
    std::vector<double> cyclicFade;             //{scale at the floor, collective at the floor, collective at full}, or empty
    double drivetrainDrag = 0.0;                //constant torque, as a fraction of each engine's 100% torque
    double drivetrainLoss = 0.0;                //a share of the torque going through

    //Rotors - rotorVariables loads and seeds these
    std::vector<Rotor> rotors;
    std::vector<RotorRuntime> rotorRuntime;     //one to a rotor, in step with rotors
    RotorState rotorState;
    bool rotorConfigured = false;               //all it needs is declared

    //Airfoils and the fuselage's panels - airfoilVariables and fuselageVariables load these
    std::vector<Airfoil> airfoils;              //in the order declared, each found by its name
    std::vector<FuselagePanelSet> fuselagePanels;

    //Wings - wingVariables loads and seeds these
    std::vector<Wing> wings;                    //every lifting surface: wings, fins, the stabilator
    double stabilatorPosition = 0.0;            //deg

    //Damage - a role's hitpoints, as DamagePoints declares them, and the parts that have come off.
    std::unordered_map<std::string, std::vector<std::string>> damagePoints;
    std::vector<std::string> partsLost;

    double rotorBrakeVal = 0.0;                 //controls - the rotor brake: 0 off, 1 BRAKE, 2 LOCK
    //Systems - a pack's component writes these by name. Unwritten, the SQF reads them true.
    bool fltCtrlsSupplied = true;               //hydraulic authority to move the controls
    bool tailRtrSupplied = true;                //and the tail rotor
    bool tailRtrDriven = true;                  //the tail rotor's drive turning it

    //The frame's forces for the caller, where Core's rigid body does not take them - utilAddForce gathers
    //them, coreForces hands them out. Model space: force at the center of mass, N; its moment about it, N m.
    //coreUpdate zeroes both at the start of each frame.
    Vec3 force;
    Vec3 moment;

    //The flight log - debugFlightLog. While it is on, each force generator adds its rows to dbgForces;
    //coreUpdate empties it at the start of each frame.
    bool flightLogHdr = false;                  //the header is written
    double flightLogLast = -1.0;                //mission time of the last row, s
    std::vector<ForceRow> dbgForces;

    std::vector<std::string> configErrors;      //each once, in the order found
    std::string configErrorsText;               //the same, one to a line - what coreConfigErrors hands out

    std::vector<std::string> log;               //diagLog's lines since coreLog last handed them out
    std::string logText;                        //the same, one to a line - what coreLog hands out
    std::vector<std::string> unknownNames;      //names coreGetNumber and coreSetSetting were given and Core does not have, each logged once
};

Heli& coreHeli(int heli);
Mission& coreMission();
Settings& coreSettings();

void coreInit(Heli& heli);
void coreConfig(Heli& heli, const Config& config);

void coreUpdate(Heli& heli, double deltaTime);
void coreUpdateFlightModel(Heli& heli);

void diagLog(Heli& heli, const std::string& text);

}

#endif
