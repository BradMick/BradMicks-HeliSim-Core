#ifndef BMKHS_HELISIM_DLL_DAMAGE_H
#define BMKHS_HELISIM_DLL_DAMAGE_H

#include <string>

namespace bmkhs {

struct Heli;

//Only the damage reading is here; the rest comes with the damage group's own functions.
double damageGet(const Heli& heli, const std::string& role, int index = -1);

}

#endif
