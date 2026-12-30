#ifndef BMKHS_HELISIM_DLL_DEBUG_H
#define BMKHS_HELISIM_DLL_DEBUG_H

#include "functions/math/math.h"

#include <string>

namespace bmkhs {

struct Heli;

//One force a generator made this frame, for the flight log's forces column - the SQF's bmkhs_dbgForces row.
//Model space: the force, N, and its arm from the center of mass, m.
struct ForceRow {
    std::string name;
    Vec3 force;
    Vec3 arm;
};

void debugFlightLog(Heli& heli);
std::string debugForces(const Heli& heli);

}

#endif
