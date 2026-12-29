/* ----------------------------------------------------------------------------
Function: rotorGroundEffectSolver

Description:
    The share of the main rotor's induced flow the ground under it leaves:
        1 - strength * (R / 4z)^2 / (1 + (V / vi)^2)
    The shape is Cheeseman and Bennett's (ARC R&M 3021, 1955), z the hub's height
    over what is under the aircraft. How strong it is, is the pack's to fit. Their
    theory holds down to a hub height of 0.6 R, where it stops growing.

Parameters:
    heli       - The helicopter [Heli]
    rotorIndex - Which rotor [Number]
    rotor      - That rotor [Rotor]
    pos        - The hub, model space, m [Vec3]
    V_fwd      - The disc's speed in its own plane, m/s [Number]

Returns:
    The share, 1 out of ground effect [Number]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>

#include "functions/rotor/rotor.hpp"

namespace bmkhs {

double rotorGroundEffectSolver(Heli& heli, int rotorIndex, const Rotor& rotor, const Vec3& pos, double V_fwd) {
    if (rotor.groundEffect <= 0.0) return 1.0;

    const Sim& sim          = heli.sim;
    const double surfaceASL = sim.posASL.z - heli.state.radAlt;
    const double hubASL     = sim.posWorld.z + (vectorCrossProduct(sim.vectorDir, sim.vectorUp).z * pos.x)
                            + (sim.vectorDir.z * pos.y) + (sim.vectorUp.z * pos.z);
    const double hubHeight  = hubASL - surfaceASL;
    heli.simpleRotorRuntime[rotorIndex].hubHeight = std::max(hubHeight, 0.0);

    //The induced flow of the rotor as a whole, last frame's
    const std::vector<double>& blades = heli.rotorState.rotorInducedFlow[rotorIndex];
    double vi = 0.0;
    for (const double blade : blades) vi += blade;
    vi = std::max(vi / static_cast<double>(blades.size()), 1.0);

    const double reach = rotor.bladeLength / (4.0 * std::max(hubHeight, GND_EFF_HEIGHT_MIN * rotor.bladeLength));
    const double speed = V_fwd / vi;
    return std::max(1.0 - (rotor.groundEffect * (reach * reach) / (1.0 + (speed * speed))), GND_EFF_FLOW_MIN);
}

}
