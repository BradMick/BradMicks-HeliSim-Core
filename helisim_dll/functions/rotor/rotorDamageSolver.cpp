/* ----------------------------------------------------------------------------
Function: rotorDamageSolver

Description:
    What a rotor's damage leaves of it. The rotor is gone when its damageRole is
    (RTR_DMG_THRESH), and a tail rotor when the fin or the boom that carries it
    is. A main rotor's blades fail one at a time, as G-stress has them
    (BladeState, damageGStress):

        out of track  it lifts more or less than the others, by its track error
        tip cap gone  the same, and it lifts a little less
        pitch link    it flies at the bottom of the collective, with no cyclic
        separated     no blade: the pull of the ones left has nothing against it
                      and shakes the hub round

Parameters:
    heli, rotorIndex, rotor
    omega      - rad/s
    pos        - The hub, model space, m
    rVec, uVec - The mast's frame
    azimuth    - The first blade's, deg

Returns:
    Whether the rotor is gone, and each blade's own [RotorDamage]. Applies the pull of the missing blades. Publishes it, N -
    RotorRuntime.rtrImbalance
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/util/util.h"

#include <algorithm>
#include <string>

#include "functions/damage/gStress.hpp"
#include "functions/rotor/rotor.hpp"

namespace bmkhs {

RotorDamage rotorDamageSolver(Heli& heli, int rotorIndex, const Rotor& rotor, double omega, const Vec3& pos, const Vec3& rVec,
    const Vec3& uVec, double azimuth) {
    RotorRuntime& runtime = heli.rotorRuntime[rotorIndex];
    const bool tailGone   = std::any_of(heli.partsLost.begin(), heli.partsLost.end(),
        [](const std::string& part) { return part == "verticalFin" || part == "tailboom"; });

    RotorDamage damage;
    damage.destroyed = damageGet(heli, rotor.damageRole) > RTR_DMG_THRESH || (tailGone && rotor.type == TAIL);

    const double pull = rotor.bladeMass * (rotor.bladeRadius * BLADE_CG_FRACTION) * (omega * omega);
    Vec3 imbalance;
    for (int i = 0; i < rotor.numBlades; ++i) {
        const BladeState state = (static_cast<std::size_t>(i) < runtime.bladeState.size()) ? runtime.bladeState[i] : BladeState{};
        BladeDamage blade;
        if (state.failureMode == BLADE_OUT_OF_TRACK) blade.liftScale = 1.0 + state.trackError;
        if (state.failureMode == BLADE_TIP_CAP)      blade.liftScale = (1.0 + state.trackError) * BLADE_TIP_CAP_LIFT;
        blade.linked   = state.failureMode != BLADE_PC_LINK;
        blade.attached = state.failureMode != BLADE_SEPARATED;
        if (!blade.attached && !damage.destroyed) {
            imbalance = imbalance - (mathVectorRotateAroundAxis(rVec, uVec, azimuth + (i * 360.0 / rotor.numBlades)) * pull);
        }
        damage.blades.push_back(blade);
    }
    runtime.rtrImbalance = vectorMagnitude(imbalance);
    if (runtime.rtrImbalance > 0.0) {
        utilAddForce(heli, imbalance, pos);
        if (coreSettings().keepsForces()) {
            heli.dbgForces.push_back({std::string((rotor.type == TAIL) ? "tail" : "main") + std::to_string(rotorIndex) + " imbalance",
                imbalance, pos - heli.sim.centerOfMass});
        }
    }
    return damage;
}

}
