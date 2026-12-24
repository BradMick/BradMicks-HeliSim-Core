/* ----------------------------------------------------------------------------
Function: trimSeedRunning

Description:
    An aircraft placed running in the air starts with its controls in trim
    (trimSolve): the collective where it holds the aircraft up, held there until
    the pilot's collective meets it, and the cyclic and pedal trimmed, so a
    centred stick and pedals hold it. On the ground the controls start at rest.
    Where it was placed is the sim's to say (Sim.placedInAir): Core's own
    ground check reads a model origin above the skids as flying in DCS.

    A trim that takes more than the engines' continuous torque - the first tier
    of tqLimits[] - is not flown: the collective goes where the torque meets
    that limit, the cyclic and pedal are trimmed there, and the aircraft
    descends. That, and a speed or altitude it cannot be trimmed at, is said.

Parameters:
    heli - The helicopter [Heli]

Returns:
    The torque and each rotor's demand its controls take - what engineSeedLoad settles the
    engines at [TrimLoad]
---------------------------------------------------------------------------- */
#include "functions/trim/trim.h"

#include "functions/core/core.h"
#include "functions/core/core.hpp"
#include "functions/input/input.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

namespace bmkhs {

TrimLoad trimSeedRunning(Heli& heli) {
    if (!heli.sim.placedInAir) {
        const TrimForces forces = trimForces(heli, {heli.input.collectiveOutput, 0.0, 0.0, 0.0});
        heli.stabilatorPosition = forces.stabilatorPosition;
        return {forces.torque, forces.rotorTq};
    }

    //The continuous torque limit: the engines' lowest first tier
    double limit = std::numeric_limits<double>::infinity();
    for (const Engine& engine : heli.engines) {
        const auto& tiers = heli.isSingleEng ? engine.tqLimitsSe : engine.tqLimits;
        if (!tiers.empty()) limit = std::min(limit, tiers[0][0]);
    }

    TrimSolution solution = trimSolve(heli);
    std::string flyable;
    if (solution.torque > limit) {
        //The collective where the torque meets the limit, the cyclic and pedal as they were
        double low  = 0.0;
        double high = solution.controls[0];
        for (int i = 0; i < TRIM_SOLVE_BISECTIONS; ++i) {
            TrimControls at = solution.controls;
            at[0] = 0.5 * (low + high);
            if (trimForces(heli, at).torque > limit) high = at[0]; else low = at[0];
        }
        solution = trimSolve(heli, low);
        flyable  = "torque at its continuous limit, descending";
    } else if (!solution.trimmed) {
        flyable = "the controls as far as they go";
    }
    if (!flyable.empty()) {
        diagLog(heli, "[BMKHS] Unable to trim at " + std::to_string(std::lround(heli.state.vel3D * MPS_TO_KNOTS)) + " kt, "
            + std::to_string(std::lround(heli.environment.barAlt)) + " ft. Trimmed to a flyable state: " + flyable + ".");
    }

    const TrimControls& trim = solution.controls;
    Input& input = heli.input;
    Fmc& fmc     = heli.fmc;

    input.collectiveOutput              = trim[0];
    input.collectivePickup              = true;
    heli.actuator.lagColl.prevLagInput  = trim[0];
    heli.actuator.lagColl.prevLagOutput = trim[0];

    fmc.forceTrimPosPitch = trim[1];
    fmc.forceTrimPosRoll  = trim[2];
    fmc.forceTrimPosYaw   = trim[3];
    //Auto pedal's foot on the trim
    input.autoPedalPos  = trim[3];
    input.autoPedalTrim = trim[3];
    input.autoPedalFeed.reset();
    heli.stabilatorPosition = solution.stabilatorPosition;

    //This frame's flight. The mixing at the trim's collective comes with the FMC - not ported yet.
    inputToRotors(heli, false);

    return {solution.torque, solution.rotorTq};
}

}
