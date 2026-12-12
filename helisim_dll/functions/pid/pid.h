#ifndef BMKHS_HELISIM_DLL_PID_H
#define BMKHS_HELISIM_DLL_PID_H

#include <optional>

namespace bmkhs {

//One PID loop - its gains and what it carries frame to frame. pidCreate makes it.
struct Pid {
    double kp = 0.0;
    double ki = 0.0;
    double kd = 0.0;
    double ki_clamp = 0.0;              //the most the integral holds, error-seconds
    double integral = 0.0;
    std::optional<double> prevError;    //none fresh from create or reset
    std::optional<double> derivFilt;    //the filtered derivative; none until the first run
    double dCoef = 0.3;                 //derivative low-pass, (0,1]: 1 is no filter, smaller is heavier
};

Pid pidCreate(double kp, double ki, double kd, double limit);
double pidRun(Pid& pid, double deltaTime, double desiredVal, double actualVal, bool integrate = true);
void pidReset(Pid& pid);

}

#endif
