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

//One section a pack declares, found by its name. table is what wings read. A rotor reads below and above: a table for each Mach
//column, one for a low speed section, in two halves that share the last row at or under no angle, so a read starts there
struct Airfoil {
    std::string name;
    AirfoilTable table;
    std::vector<double> mach;
    double split = 0.0;                 //deg, where the halves meet
    double zeroLift = 0.0;              //deg, the angle it has no lift at
    std::vector<AirfoilTable> below;
    std::vector<AirfoilTable> above;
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
