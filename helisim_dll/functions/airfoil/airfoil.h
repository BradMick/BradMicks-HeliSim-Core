#ifndef BMKHS_HELISIM_DLL_AIRFOIL_H
#define BMKHS_HELISIM_DLL_AIRFOIL_H

#include "functions/config/config.h"

#include <array>
#include <string>
#include <vector>

namespace bmkhs {

struct Heli;

//An airfoil section's table, a row an angle of attack: {AoA, CL, CD, CM}; CM is 0 where a row has three
using AirfoilTable = std::vector<std::array<double, 4>>;

//One section a pack declares, found by its name. A section by Mach has mach, and a table for each of its columns
struct Airfoil {
    std::string name;
    AirfoilTable table;
    std::vector<double> mach;
    std::vector<AirfoilTable> machTables;
};

struct AirfoilCoefs {
    double lift = 0.0;
    double drag = 0.0;
    double liftSlope = 0.0;             //how fast each changes with the angle, a deg
    double dragSlope = 0.0;
    double low = 0.0;                   //the two rows' angles it is between: between them a move needs no second read
    double high = 0.0;
};

void airfoilVariables(Heli& heli, const Config& config);
const Airfoil& airfoilGet(Heli& heli, const std::string& name, const std::string& askedFor = "?");
AirfoilCoefs airfoilCoefs(const Airfoil& airfoil, double aoa, double mach);

}

#endif
