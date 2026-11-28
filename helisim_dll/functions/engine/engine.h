#ifndef BMKHS_HELISIM_DLL_ENGINE_H
#define BMKHS_HELISIM_DLL_ENGINE_H

#include "functions/config/config.h"

#include <array>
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

void engineVariables(Heli& heli, const Config& config);

Compressor gasTurbineCompressor(const Engine& engine, double ng, double fat, double pAmb, double velFwd);
double gasTurbineCombustor(const Engine& engine, double t3, double mDot, double fuelCmd, bool running);
CompressorTurbine gasTurbineCompressorTurbine(const Engine& engine, double ng, double tgt, double t4, double p3,
    double mDot, double compPower, double ctExpansion, double starterTq, double residualHeat, double fat,
    double velY, bool running, bool spooling, double deltaTime);
PowerTurbine turboShaftPowerTurbine(const Engine& engine, double t45, double p45, double p2, double mDot,
    bool running, double np, double nrFrac, double deltaTime);

}

#endif
