#ifndef BMKHS_HELISIM_DLL_CORE_H
#define BMKHS_HELISIM_DLL_CORE_H

#include "functions/actuator/actuator.h"
#include "functions/aeroSurface/aeroSurface.h"
#include "functions/airfoil/airfoil.h"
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
#include "functions/simpleRotor/simpleRotor.h"
#include "functions/state/state.h"
#include "functions/suspension/suspension.h"
#include "functions/systems/systems.h"
#include "functions/transmission/transmission.h"
#include "functions/trim/trim.h"
#include "functions/wing/wing.h"

#include <string>
#include <unordered_map>
#include <vector>

namespace bmkhs {

struct Config;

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
    double inputCollective = 0.0;   //0..1
    bool inputCollectiveMoved = false;
    //The mass, where the sim owns it, as DCS does. Core's own totalling is not run then.
    bool massGiven = false;
    double mass = 0.0;              //getMass, kg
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

    //Controls. autoTaxi comes with auto taxi.
    bool cyclicCenterTrimMode = false;
    bool pedalCenterTrimMode = false;
    bool springlessCyclic = false;
    bool springlessPedals = false;
    bool keyboardStickyPitch = false;
    bool keyboardStickyRoll = false;
    bool keyboardGamepadStickyYaw = false;
    bool autoPedal = false;
    double mouseSense = 0.0;        //0.1 to 1

    //Testing
    bool flightLog = false;         //Enable Flight Log - debugFlightLog's rows to Core's log
};

//One helicopter - what the SQF keeps as variables on the aircraft
struct Heli {
    bool initialised = false;
    bool configured  = false;
    bool useSystems  = false;
    bool useCoreRigidBody = false;      //Core turns and moves the aircraft itself in flight; off, the sim's physics does

    Sim sim;
    Frame frame;
    State state;
    Environment environment;
    Mass mass;
    std::vector<FuelTank> fuelTanks;            //in the order declared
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
    Input input;
    Fmc fmc;
    Trim trim;
    Actuator actuator;

    //Transmission
    double xmsnOutputRpm = 0.0;                 //its speed at the engines' shaft, rpm
    double xmsnDeltaRpm = 0.0;                  //what the last frame added to it, rpm

    //Simple rotors - simpleRotorVariables loads and seeds these
    std::vector<SimpleRotor> simpleRotors;
    std::vector<SimpleRotorRuntime> simpleRotorRuntime;     //one to a rotor, in step with simpleRotors
    int controlScheme = 0;                      //how the controls reach the rotors, as rotor.hpp numbers them
    std::vector<double> nrLimits;               //Nr - {normal low, normal high, high rotor, maximum}
    double fitGrossMass = 0.0;                  //kg the rotor tables were fitted at; 0 when not declared
    std::vector<double> cyclicFade;             //{scale at the floor, collective at the floor, collective at full}, or empty
    double drivetrainDrag = 0.0;                //constant torque, as a fraction of each engine's 100% torque

    //Airfoils and the fuselage's panels - airfoilVariables and fuselageVariables load these
    std::vector<Airfoil> airfoils;              //in the order declared, each found by its name
    std::vector<FuselagePanelSet> fuselagePanels;

    //Wings - wingVariables loads and seeds these
    std::vector<Wing> wings;                    //every lifting surface: wings, fins, the stabilator
    double stabilatorPosition = 0.0;            //deg

    //Damage - a role's hitpoints, as DamagePoints declares them, and the parts that have come off.
    //Empty until the damage group is ported.
    std::unordered_map<std::string, std::vector<std::string>> damagePoints;
    std::vector<std::string> partsLost;

    //What is read of groups not ported yet, each started as that group's variables seed it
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
