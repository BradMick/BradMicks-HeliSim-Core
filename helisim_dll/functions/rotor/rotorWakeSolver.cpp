/* ----------------------------------------------------------------------------
Function: rotorWakeSolver

Description:
    The air the main rotor's wake adds at a surface behind it:
        skew = atan (V / |Vc + vi|) + the disc's tilt aft
        down = vi x the surface's rotorWakeDown at that skew and tilt
        aft  = vi x its rotorWakeAft
    The form is the UH-60 engineering simulation's (NASA CR-166309, 5.1.3 and
    5.3.2). vi is the blades' own, so the wake follows the thrust.

Parameters:
    heli - The helicopter [Heli]
    down, aft - The surface's rotorWakeDown and rotorWakeAft [InterpGrid]

Returns:
    The air added, model space, m/s [Vec3]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <cmath>

#include "functions/rotor/rotor.hpp"

namespace bmkhs {

Vec3 rotorWakeSolver(const Heli& heli, const InterpGrid& down, const InterpGrid& aft) {
    if (down.rows.empty() && aft.rows.empty()) return {};

    std::size_t index = 0;
    while (index < heli.rotors.size() && heli.rotors[index].type != MAIN) ++index;
    //No thrust, no wake: stopped, or gone
    if (index >= heli.rotors.size() || heli.rotorRuntime[index].rtrThrust <= 0.0) return {};

    //The induced flow of the rotor as a whole
    const std::vector<double>& blades = heli.rotorState.rotorInducedFlow[index];
    double vi = 0.0;
    for (const double blade : blades) vi += blade;
    vi /= static_cast<double>(blades.size());

    const std::array<double, 3>& rotation = heli.rotors[index].rotation;
    const Vec3 fVec      = mathVectorRotate({0.0, 1.0, 0.0}, rotation[0], rotation[1], rotation[2]);
    const Vec3 uVec      = mathVectorRotate({0.0, 0.0, 1.0}, rotation[0], rotation[1], rotation[2]);
    const Vec3& velModel = heli.state.velModelSpace;
    const double V_climb = vectorDotProduct(velModel, uVec);
    const double V_fwd   = vectorDotProduct(velModel, fVec);

    //The flap is + tail up, the tilt + aft
    const double tilt = -deg(heli.rotorState.rotorFlap[index][0]);
    const double skew = atan2Deg(V_fwd, std::abs(V_climb + vi)) + tilt;

    return {0.0, -(vi * mathLinearInterp2D(aft, skew, tilt)), -(vi * mathLinearInterp2D(down, skew, tilt))};
}

}
