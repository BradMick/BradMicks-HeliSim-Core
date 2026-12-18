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

//One section a pack declares, found by its name
struct Airfoil {
    std::string name;
    AirfoilTable table;
};

void airfoilVariables(Heli& heli, const Config& config);
const AirfoilTable& airfoilGet(Heli& heli, const std::string& name, const std::string& askedFor = "?");

}

#endif
