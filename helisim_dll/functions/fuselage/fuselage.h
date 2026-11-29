#ifndef BMKHS_HELISIM_DLL_FUSELAGE_H
#define BMKHS_HELISIM_DLL_FUSELAGE_H

#include "functions/config/config.h"
#include "functions/math/math.h"

#include <array>
#include <string>
#include <vector>

namespace bmkhs {

struct Heli;

//One set of fuselage panels as its pack declares it - the top, the side or the front
struct FuselagePanelSet {
    std::string name;
    std::string facing;                             //lower case
    std::vector<std::array<double, 2>> dragCoefTable;
    std::vector<std::array<Vec3, 4>> panels;        //each its four corners, in the aircraft's axes, m
};

void fuselageVariables(Heli& heli, const Config& config);
void fuselageUpdate(Heli& heli);
void fuselageFront(Heli& heli);
void fuselageTop(Heli& heli);
void fuselageSide(Heli& heli);

//The set a pack named so, or none
const FuselagePanelSet* fuselagePanelSet(const Heli& heli, const std::string& name);

}

#endif
