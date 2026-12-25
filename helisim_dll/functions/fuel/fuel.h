#ifndef BMKHS_HELISIM_DLL_FUEL_H
#define BMKHS_HELISIM_DLL_FUEL_H

#include "functions/math/math.h"

#include <string>
#include <unordered_map>
#include <vector>

namespace bmkhs {

struct Config;
struct Heli;

//Where a transfer cell sends its fuel, and the flag that says it is flowing there
struct FuelOutput {
    int tank = -1;              //into heli.fuelTanks
    std::string flowVar;        //"" for none
};

//A tank as the pack declares it - class FuelTanks. Its fuel is a variable, <varName>Mass, and so are
//<varName>Max, Low, Installed and XferOn.
struct FuelTank {
    std::string variableName;
    std::string varName;        //bmkhs_ and that name - fuelTankVarName
    std::string role;           //"main" or "xfer"
    Vec3 arm;                   //the frame Core flies in, m
    Vec3 declaredArm;           //as the pack writes it, m - what the mass is totalled at
    double capacity = 0.0;      //kg
    double lowFuelKg = 0.0;
    bool removable = false;     //counts only while <varName>Installed is true
    std::vector<FuelOutput> outputs;
};

//A tank on a wing station - class AuxTanks
struct AuxTank {
    std::string varName;
    int station = 0;            //counted from 1
    double capacity = 0.0;      //kg
    int feedsIdx = -1;          //the fuel tank it feeds
    int requiresIdx = -1;       //the aux tank that must be fitted first, -1 for none
    std::string group;          //its switch: bmkhs_<group>AuxOn
    std::string flowVar;
};

//An engine's own selector: a control, and the tank each of its positions draws from
struct FuelSelector {
    std::string control;                    //"" for an engine that draws through the crossfeed
    std::vector<std::string> sources;       //tanks' varName, "" for no fuel
};

//The fuel system's plumbing. fuelVariables loads it.
struct Fuel {
    std::vector<int> mains;                         //into heli.fuelTanks
    std::vector<int> transfers;
    std::vector<AuxTank> auxTanks;
    std::vector<std::string> xferDestinations;      //the cockpit's XFER labels, in main order
    std::vector<std::string> xferFlowVars;          //the XFER pump's flag for each
    std::vector<std::string> flowVars;              //every flag, each once
    std::unordered_map<std::string, std::vector<std::string>> crossfeedSources;     //by position: each engine's tank
    std::vector<FuelSelector> engFuelSelectors;     //one to an engine
};

void fuelVariables(Heli& heli, const Config& config);
std::string fuelTankVarName(Heli& heli, const Config& tank, const std::string& kind, int index, const std::vector<std::string>& seenNames);
void fuelSet(Heli& heli);
void fuelUpdate(Heli& heli);
void fuelMgmtUpdate(Heli& heli);
bool fuelTankFitted(const Heli& heli, const FuelTank& tank);
bool fuelAuxPresent(const Heli& heli, const AuxTank& tank);

//One frame's fuel while fuelUpdate works on it
struct FuelFrame {
    std::vector<double> fuelMass;       //per fuel tank, kg
    std::vector<double> fuelMax;
    std::vector<double> fuelLow;
    std::vector<double> auxMass;        //per aux tank, kg
    std::vector<double> auxMax;
    std::unordered_map<std::string, bool> groupOn;      //aux switch groups armed
    bool auxArmed = false;              //an armed aux tank still has fuel
    std::unordered_map<std::string, bool> flowing;      //by flow flag
    double deltaTime = 0.0;
};
void fuelTransfer(Heli& heli, FuelFrame& frame);
void fuelLeak(const Heli& heli, FuelFrame& frame);
std::vector<bool> fuelTransferAux(const Heli& heli, FuelFrame& frame);

}

#endif
