#ifndef BMKHS_HELISIM_DLL_TRIM_H
#define BMKHS_HELISIM_DLL_TRIM_H

namespace bmkhs {

struct Heli;

//The trim. Only force trim is here; beep trim comes with trimUpdate. trimVariables seeds it.
struct Trim {
    bool trimOn = true;                 //the trim switch as trimUpdate last saw it
};

void trimVariables(Heli& heli);
void trimForceHold(Heli& heli);
void trimForceRelease(Heli& heli);
void trimForceReset(Heli& heli);
void trimForceSet(Heli& heli);

}

#endif
