#ifndef BMKHS_HELISIM_DLL_SYSTEMS_H
#define BMKHS_HELISIM_DLL_SYSTEMS_H

#include <string>
#include <unordered_map>

namespace bmkhs {

struct Heli;

//The aircraft's systems. Only what the engine and the idle gate read and write is here; the rest comes
//with the systems' own functions. systemsVariables seeds it.
struct Systems {
    bool systemsInitialised = false;

    //Electrical - cold and dark. Without systems the buses come on with everything else when the aircraft wakes.
    bool battBusOn = false;
    bool acBusOn = false;
    bool dcBusOn = false;

    bool apuOn = false;                 //the APU is running

    bool pneuAvail = true;              //bleed air, whatever is supplying it
    double priHydPsi = 0.0;
    double utilHydPsi = 0.0;

    bool rtrBrkStartLatch = false;      //the SQF's 0 and 1: a start begun with the rotor brake set
    bool engBleedAvail = false;         //a running engine is a bleed air source

    std::unordered_map<std::string, double> sysCircuits;    //what each circuit is carrying
};

void systemsVariables(Heli& heli);
double systemCircuit(const Heli& heli, const std::string& circuit);

}

#endif
