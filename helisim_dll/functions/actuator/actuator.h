#ifndef BMKHS_HELISIM_DLL_ACTUATOR_H
#define BMKHS_HELISIM_DLL_ACTUATOR_H

#include "functions/config/config.h"
#include "functions/input/input.h"

namespace bmkhs {

struct Heli;

//One axis's mechanical lag: its input and output last frame
struct ActuatorLag {
    double prevLagInput = 0.0;
    double prevLagOutput = 0.0;
};

//The controls' actuators. actuatorVariables seeds them.
struct Actuator {
    bool hydBoost = false;              //HydraulicBoost declared
    ConfigArray hydBoostGate;
    bool hydBoostOn = true;             //the boost switch

    bool mechanicalControls = false;    //MechanicalControls declared
    double mechanicalLagCyclic = 0.0;   //the stick's lag, s
    double mechanicalLagPedals = 0.0;   //the pedals', s

    ActuatorLag lagPitch;
    ActuatorLag lagRoll;
    ActuatorLag lagYaw;
    ActuatorLag lagColl;
};

void actuatorVariables(Heli& heli, const Config& config);
double actuator(Heli& heli, ControlAxis inputAxis, double input, double lagVal);
double actuatorLag(Heli& heli, ControlAxis inputAxis, double input, double lagVal);
double actuatorGetLagCoefA(const Heli& heli, double lagVal);
double actuatorGetLagCoefB(const Heli& heli, double lagVal);

}

#endif
