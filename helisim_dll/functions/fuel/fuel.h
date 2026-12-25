#ifndef BMKHS_HELISIM_DLL_FUEL_H
#define BMKHS_HELISIM_DLL_FUEL_H

#include "functions/math/math.h"

#include <string>

namespace bmkhs {

struct Config;
struct Heli;

//A tank as the pack declares it - class FuelTanks
struct FuelTank {
    std::string variableName;
    std::string role;           //"main" or "xfer"
    Vec3 arm;                   //the frame Core flies in, m
    double capacity = 0.0;      //kg
};

void fuelVariables(Heli& heli, const Config& config);

}

#endif
