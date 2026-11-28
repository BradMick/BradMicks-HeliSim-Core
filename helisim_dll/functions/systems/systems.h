#ifndef BMKHS_HELISIM_DLL_SYSTEMS_H
#define BMKHS_HELISIM_DLL_SYSTEMS_H

#include <string>

namespace bmkhs {

struct Heli;

//Only the circuit reading is here; the rest comes with the systems' own functions.
double systemCircuit(const Heli& heli, const std::string& circuit);

}

#endif
