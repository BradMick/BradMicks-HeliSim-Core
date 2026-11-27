#ifndef BMKHS_HELISIM_DLL_STATE_H
#define BMKHS_HELISIM_DLL_STATE_H

namespace bmkhs {

struct Heli;

//The aircraft's own state. The rest of fn_stateVariables' values come with their functions.
struct State {
    double deltaTime = 0.0;     //frame time, s
};

void stateDeltaTime(Heli& heli, double deltaTime);

}

#endif
