#ifndef BMKHS_HELISIM_DLL_ENGINE_H
#define BMKHS_HELISIM_DLL_ENGINE_H

#include "functions/config/config.h"
#include "functions/pid/pid.h"
#include "functions/var/var.h"

#include <array>
#include <span>
#include <string>
#include <vector>

namespace bmkhs {

struct Heli;

//One engine as its pack declares it. Each field carries the config's own property name; class
//Engine01's sections - Compressor, Combustor and the rest - are flattened into it, as the SQF's are.
struct Engine {
    std::string name;
    std::string engineType;
    std::string damageRole;
    double damageRoleIndex = 0.0;

    double designRpm = 0.0;             //power turbine rpm at 100% Np
    double npFly = 0.0;                 //governed Np, as a fraction of it
    double maxFuelFlow = 0.0;           //kg/s
    double powerKw = 0.0;               //at 100% torque
    //Hard shutdowns - fly weights and the electrical trip
    double maxNg = 0.0;
    double maxNp = 0.0;
    double ngOvrspdProt = 0.0;          //maxNg unless declared; 0 for an engine without fly weights
    double npOvrspdProt = 0.0;          //the older maxNp unless declared; 0 for none

    //Compressor
    double pressureRatio = 0.0;
    double massFlow = 0.0;              //kg/s
    double inletDiameter = 0.0;         //m
    double ramRecovery = 0.0;
    double compDrag = 0.0;
    double compDragFloor = 0.0;
    double lightOffNg = 0.0;
    double selfSustNg = 0.0;
    double idleNg = 0.0;
    double ngLimitMax = 0.0;
    double ngLimitBase = 0.0;
    double ngLimitSlope = 0.0;
    //Ng / maxNg (corrected), PR / design, flow / design, efficiency, compressor turbine expansion
    std::vector<std::array<double, 5>> compressorMap;
    //Airflow trim by FAT, {FAT, multiplier}
    std::vector<std::array<double, 2>> airflowTable;

    //Combustor
    double fuelLhv = 0.0;               //kJ/kg
    double combustorEfficiency = 0.0;
    double maxTgt = 0.0;                //deg C
    double maxTgtSe = 0.0;
    double startTgt = 0.0;
    double startMinTgt = 0.0;
    double residualHeatGain = 0.0;

    //CompressorTurbine
    double turbineEfficiency = 0.0;
    double spoolInertia = 0.0;

    //PowerTurbine
    double ptEfficiency = 0.0;
    double ptInertia = 0.0;
    double ptDrag = 0.0;
    double ptDragFloor = 0.0;

    //Governor
    double fuelIdle = 0.0;
    double fuelFly = 0.0;
    double startFuelBase = 0.0;
    double ffwdGain = 0.0;
    double leverTravelTime = 0.0;       //s
    double loadShareGain = 0.0;
    std::vector<double> pid;            //{kp, ki, kd, limit}
    ConfigArray governorGates;          //what the ECU needs to keep metering fuel; none is always powered

    //Starter
    std::string starterType;
    double starterTorque = 0.0;
    double motoringNg = 0.0;
    ConfigArray starterGates;           //what it needs supplied before the spool will turn

    //Book limits. Oil {minimum, maximum}; the rest low to high {limit, seconds, divisor}.
    double ngMin = 0.0;
    std::vector<double> oilPsiLimits;
    std::vector<std::array<double, 3>> ngLimits;
    std::vector<std::array<double, 3>> npLimits;
    std::vector<std::array<double, 3>> tqLimits;
    std::vector<std::array<double, 3>> tgtLimits;
    std::vector<std::array<double, 3>> tqLimitsSe;
    std::vector<std::array<double, 3>> tgtLimitsSe;

    //Derived, never declared
    double refTq = 0.0;                 //Nm at 100% torque
    double spoolUnitKw = 0.0;           //the spool's torque scale
    double starterPower = 0.0;          //the starter's power limit, in spool units
};

//Where an engine's power lever is
enum class EngPowerLeverState { off, idle, fly };
//What an engine is doing
enum class EngState { off, starting, on };

//What one engine carries frame to frame - its slot in each of the SQF's bmkhs_eng* arrays.
//engineVariables seeds it.
struct EngineRuntime {
    //Everything starts OFF, cold and dark
    EngPowerLeverState engPowerLeverState = EngPowerLeverState::off;
    EngState engState = EngState::off;


    Pid pid_engine;                     //governor PID, from that engine's own gains

    bool engineOverspeed = false;       //latched by either hard trip, cleared by a repair
    bool engFailed = false;             //damage ladder latch, cleared by a repair
    double engOilHealth = 1.0;
    bool engOilPsiLow = false;          //oil below its minimum, running with the lever out of OFF - latched
    bool engChips = false;              //damage ladder latches, cleared by a repair
    bool lowOilPsiFailure = false;
    double engClutchSlip = 1.0;         //the fraction of torque passed; 1 is sound
    //A damaged drive's slip - systemTorque
    double engSlipT = -1.0;             //s into a slip, -1 between them
    double engSlipWait = 0.0;           //s to the next
    double engSlipDepth = 0.0;
    //Book limits: s left in the band it is in, -1 for none, 0 while it does damage
    double engTqTimer = -1.0;           //the drivetrain its torque loads
    std::array<double, 3> engLimitTimers{-1.0, -1.0, -1.0};     //{np, ng, tgt}
    std::array<std::vector<double>, 3> engLimitHeld;            //the same order: s held in each tier
    double engIdleSince = -1.0;         //without systems: the mission time Ng reached idle, -1 until it has
    bool engFuelAvail = true;           //fuel at the pump
    double engStarvedSince = -1.0;      //mission time its tank ran dry, -1 while it has fuel

    //Outputs
    double engFuelFlow = 0.0;           //kg/s
    double engPctNg = 0.0;
    double engNp = 0.0;                 //state with its own torque balance, not read off the rotor
    double engPctNp = 0.0;
    bool engClutch = false;             //the freewheel - true while the turbine is driving the rotor
    double engFreewheelGrip = 0.0;      //how much of the time it has been gripping, 0 to 1
    double engPctTq = 0.0;
    double engTgt = 0.0;                //deg C. State, so it starts at ambient.
    double engOilPsi = 0.0;
    double engOutputTq = 0.0;           //Nm
    double engResidualHeat = 1.0;       //latched on the OFF -> IDLE/FLY transition; 1.0 is a purged hot section
    EngPowerLeverState engPrevLever = EngPowerLeverState::off;
    double engLeverSched = 0.0;         //the lever's tracked position, as a fuel schedule. Travels up, snaps down.
    double engNpRef = -1.0;             //Np when the governor took over at FLY; negative until it does
    double engLimFuel = 0.0;            //fuel the TGT and Ng limiters allow; wide open until one is near its limit
    double engNgPrev = 0.0;
    double engNgRate = 0.0;             //Ng's rate of change, filtered, per s
    double engMinFuel = 0.0;            //minimum flow that holds Ng at idle; zero until Ng falls under it
};

//What the governor asks for
struct Governor {
    double fuelCmd = 0.0;               //commanded fuel, normalised
    double engineLoadShareTq = 0.0;     //this engine's share of rotor demand, Nm
    double orifice = 0.0;               //the orifice as the governor has set it
};

//What the compressor makes of the air, stations 2 -> 3
struct Compressor {
    double nc = 0.0;                    //corrected Ng
    double pr = 0.0;                    //pressure ratio
    double mDot = 0.0;                  //airflow, kg/s
    double t3 = 0.0;                    //K
    double p3 = 0.0;                    //kPa
    double compPower = 0.0;             //kW
    double ctExpansion = 0.0;           //the compressor turbine's expansion ratio
    double inletVel = 0.0;              //m/s
    double theta = 0.0;                 //inlet temperature over standard
};

//The compressor turbine's step, stations 4 -> 4.5
struct CompressorTurbine {
    double ng = 0.0;                    //stepped
    double tgt = 0.0;                   //stepped, deg C
    double t45 = 0.0;                   //K
    double p45 = 0.0;                   //kPa
};

//The free turbine's step, stations 4.5 -> 5
struct PowerTurbine {
    double shaftTq = 0.0;               //Nm
    double np = 0.0;                    //stepped
    bool clutch = false;                //the freewheel is engaged
    double t5 = 0.0;                    //K
};

//Where an engine settles at a torque
struct SteadyState {
    double ng = 0.0;
    double tgt = 0.0;                   //deg C
    double fuel = 0.0;                  //normalised
    double torque = 0.0;                //what it makes, as a fraction of its 100% torque
};

void engineVariables(Heli& heli, const Config& config);
void engineUpdate(Heli& heli);
void engineFuelAvail(Heli& heli, double deltaTime);
void engineDamage(Heli& heli, double deltaTime);
std::span<const BoundVar> engineBound();
//An engine's control: bmkhs_eng1StartSwVal for engine 0 and "StartSwVal" - above 0 START, below 0 IGNITION
//OVERRIDE - and PwrLvrVal: 1 and up FLY, above 0 IDLE, else OFF. An aircraft declaring no controls reads 0.
inline std::string engineControl(std::size_t engine, const char* control) { return "bmkhs_eng" + std::to_string(engine + 1) + control; }
void engineSeedRunning(Heli& heli);
void engineSeedLoad(Heli& heli, double torque, const std::vector<double>& rotorTq);
Governor engineGovernor(Heli& heli, int index, const Engine& engine, double ng, double nc, double np, double tgt,
    EngPowerLeverState lever, double fat, double deltaTime);

double gasTurbineStarter(Heli& heli, int index, const Engine& engine, double ng);
Compressor gasTurbineCompressor(const Engine& engine, double ng, double fat, double pAmb, double velFwd);
double gasTurbineCombustor(const Engine& engine, double t3, double mDot, double fuelCmd, bool running);
CompressorTurbine gasTurbineCompressorTurbine(const Engine& engine, double ng, double tgt, double t4, double p3,
    double mDot, double compPower, double ctExpansion, double starterTq, double residualHeat, double fat,
    double velY, bool running, bool spooling, double deltaTime);
void turboShaftEngine(Heli& heli, int index, const Engine& engine);
SteadyState turboShaftEngineSteadyState(const Heli& heli, const Engine& engine, double torque);
PowerTurbine turboShaftPowerTurbine(const Engine& engine, double t45, double p45, double p2, double mDot,
    bool running, double np, double nrFrac, double deltaTime);

}

#endif
