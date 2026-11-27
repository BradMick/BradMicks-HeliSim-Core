#ifndef BMKHS_HELISIM_DLL_UTIL_H
#define BMKHS_HELISIM_DLL_UTIL_H

#include <string>

namespace bmkhs {

struct Heli;

void utilConfigError(Heli& heli, const std::string& msg);

}

#endif
