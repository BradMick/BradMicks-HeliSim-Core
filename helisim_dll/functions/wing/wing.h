#ifndef BMKHS_HELISIM_DLL_WING_H
#define BMKHS_HELISIM_DLL_WING_H

#include "functions/aeroSurface/aeroSurface.h"
#include "functions/airfoil/airfoil.h"
#include "functions/config/config.h"
#include "functions/math/math.h"

#include <array>
#include <string>
#include <vector>

namespace bmkhs {

struct Heli;

//One lifting surface as its pack declares it - a wing, a fin, the stabilator. Each field carries the
//config's own property name.
struct Wing {
    std::string name;                           //the surface names itself; "wing <n>" when it does not
    std::string facing;                         //lower case
    std::string airfoil;
    double numElements = 0.0;                   //elements along the span
    double chordLinePos = 0.0;
    //Each its four corners, in the aircraft's axes, m: root leading edge, tip leading edge, tip
    //trailing edge, root trailing edge
    std::vector<std::array<Vec3, 4>> panels;
    //What of the main rotor's induced flow reaches it, by the wake's skew and the disc's tilt aft, deg. Empty: none
    InterpGrid rotorWakeDown;
    InterpGrid rotorWakeAft;
    double dynPressureRatio = 1.0;              //optional, 1.0 when not declared
    std::vector<AeroElement> elements;          //the panels as one element, once at init - the stabilator's every frame
    AirfoilTable airfoilTable;                  //the section, resolved once at init
    InterpGrid heliSimStabTable;                //the stabilator's incidence, deg, by collective and airspeed, m/s - declared in kt
};

void wingVariables(Heli& heli, const Config& config);
void wingUpdate(Heli& heli);
void wing(Heli& heli, int wingIndex, const Wing& wing);

}

#endif
