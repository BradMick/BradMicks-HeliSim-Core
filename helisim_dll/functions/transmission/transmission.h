#ifndef BMKHS_HELISIM_DLL_TRANSMISSION_H
#define BMKHS_HELISIM_DLL_TRANSMISSION_H

#include "functions/config/config.h"

namespace bmkhs {

struct Heli;

void transmissionVariables(Heli& heli, const Config& config);
double transmissionLoss(const Heli& heli, double demand);
void transmissionUpdate(Heli& heli);

}

#endif
