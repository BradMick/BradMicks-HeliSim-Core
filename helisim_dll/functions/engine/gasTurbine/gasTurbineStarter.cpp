/* ----------------------------------------------------------------------------
Function: gasTurbineStarter

Description:
    Air turbine or electric motor, per the engine's class Starter. Puts torque
    on the spool while engaged and supplied, and disengages at selfSustNg.

    It cranks for a START or for a held IGNITION OVERRIDE. The override is what
    motors the spool with no fuel, which is the cooling path the hot-start abort
    depends on.

Parameters:
    heli   - The helicopter [Heli]
    index  - Which engine [Number]
    engine - That engine's config [Engine]
    ng     - Spool speed at the top of the frame [Number]

Returns:
    Torque on the spool, normalised [Number]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/util/util.h"

#include <algorithm>

#include "functions/engine/engine.hpp"

namespace bmkhs {

double gasTurbineStarter(Heli& heli, int index, const Engine& engine, double ng) {
    EngineRuntime& runtime = heli.engineRuntime[index];

    const double sw = varNumber(heli, engineControl(static_cast<std::size_t>(index), "StartSwVal"));

    //An aircraft declaring no controls reads 0, so engState is what says a start is running.
    const bool starting         = sw > 0 || runtime.engState == EngState::starting;
    const bool ignitionOverride = sw < 0;

    //Self-sustaining ends the start - the starter cuts out and the engine is ON.
    if (ng >= engine.selfSustNg) {
        if (runtime.engState == EngState::starting) runtime.engState = EngState::on;
        return 0.0;
    }
    if (!starting && !ignitionOverride) return 0.0;
    //A tripped engine is locked out - the starter will not turn it until a repair resets it.
    if (runtime.engineOverspeed) return 0.0;
    if (runtime.engFailed) return 0.0;

    //No gate means always supplied; every gate declared has to be on.
    if (!utilGateOpen(heli, engine.starterGates)) return 0.0;

    //Full torque until its power limit takes over, then power / Ng - the limit derived from motoringNg in
    //engineVariables.
    return std::min(engine.starterTorque, engine.starterPower / std::max(ng, GT_NG_TORQUE_FLOOR));
}

}
