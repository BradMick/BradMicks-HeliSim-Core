#ifndef BMKHS_HELISIM_DLL_FUSELAGE_H
#define BMKHS_HELISIM_DLL_FUSELAGE_H

#include "functions/aeroSurface/aeroSurface.h"
#include "functions/airfoil/airfoil.h"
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
    AirfoilTable coefTable;                         //{AoA, CL, CD, CM} - the top and side sets
    std::vector<std::array<double, 2>> dragCoefTable;   //{pressure altitude ft, CD} - the front set
    double numElements = 0.0;                       //the aircraft's, one entry for every set
    double chordLinePos = 0.0;
    //What of the main rotor's induced flow reaches it (rotorWakeTables) - the top set
    InterpGrid rotorWakeDown;
    InterpGrid rotorWakeAft;
    std::vector<std::array<Vec3, 4>> panels;        //each its four corners, in the aircraft's axes, m
    //The set acts as one: its summed area at its area-weighted center. None where it has no panels, or faces none of the six.
    std::vector<AeroElement> elements;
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
