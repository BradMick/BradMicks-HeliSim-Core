#ifndef BMKHS_HELISIM_DLL_TRIM_H
#define BMKHS_HELISIM_DLL_TRIM_H

#include "functions/math/math.h"

#include <array>
#include <optional>

namespace bmkhs {

struct Heli;

//The trim. Only force trim is here; beep trim comes with trimUpdate. trimVariables seeds it.
struct Trim {
    bool trimOn = true;                 //the trim switch as trimUpdate last saw it
};

//The controls the trim solve finds: {collective, cyclic pitch trim, cyclic roll trim, pedal trim}, the
//stick and pedals centred on their trim
using TrimControls = std::array<double, 4>;

//The flight model's forces at a trim's controls - model space: force, N; its moment about the center of mass, N m -
//and the engines' torque they take
struct TrimForces {
    Vec3 force;
    Vec3 moment;
    double torque = 0.0;                //the running engines' share of their 100% torque
};

//What the trim solve found
struct TrimSolution {
    TrimControls controls{};
    double torque = 0.0;                //the running engines' share of their 100% torque
    bool trimmed = false;               //balanced, no control at its stop
};

void trimVariables(Heli& heli);
void trimForceHold(Heli& heli);
void trimForceRelease(Heli& heli);
void trimForceReset(Heli& heli);
void trimForceSet(Heli& heli);
TrimForces trimForces(const Heli& heli, const TrimControls& controls);
TrimSolution trimSolve(const Heli& heli, std::optional<double> collective = std::nullopt);
void trimSeedRunning(Heli& heli);

}

#endif
