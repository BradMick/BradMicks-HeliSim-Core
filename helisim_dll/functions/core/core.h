#ifndef BMKHS_HELISIM_DLL_CORE_H
#define BMKHS_HELISIM_DLL_CORE_H

#include <string>
#include <vector>

namespace bmkhs {

struct Config;

//One helicopter - what the SQF keeps as variables on the aircraft
struct Heli {
    bool initialised = false;
    bool configured  = false;
    bool useSystems  = false;

    std::vector<std::string> configErrors;      //each once, in the order found
    std::string configErrorsText;               //the same, one to a line - what coreConfigErrors hands out
};

Heli& coreHeli(int heli);

void coreInit(Heli& heli);
void coreConfig(Heli& heli, const Config& config);
void coreUpdate(Heli& heli, double deltaTime);

}

#endif
