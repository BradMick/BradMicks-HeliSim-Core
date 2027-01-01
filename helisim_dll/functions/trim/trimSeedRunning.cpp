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
    of tqLimits[] - is not flown. The airspeed is raised along the nose,
    TRIM_SEED_KTS_STEP at a time, to the first that holds the aircraft level
    inside it. With none up to TRIM_SEED_KTS_MAX, or in a sim that has no way
    to be given a speed (DCS), it keeps its own: the collective goes where the
    torque meets the limit, the cyclic and pedal are trimmed there, and the
    aircraft descends. Each of those, and a speed or altitude it cannot be
    trimmed at, is said.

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
    RotorState settled = heli.rotorState;
    if (!heli.sim.placedInAir) {
        const TrimForces forces = trimForces(heli, {heli.input.collectiveOutput, 0.0, 0.0, 0.0}, &settled);
        heli.stabilatorPosition = forces.stabilatorPosition;
        heli.rotorState         = settled;
        return {forces.torque, forces.rotorTq};
    }

    //The continuous torque limit: the engines' lowest first tier
    double limit = std::numeric_limits<double>::infinity();
    for (const Engine& engine : heli.engines) {
        const auto& tiers = heli.isSingleEng ? engine.tqLimitsSe : engine.tqLimits;
        if (!tiers.empty()) limit = std::min(limit, tiers[0][0]);
    }

    TrimSolution solution = trimSolve(heli, settled);
    const std::string placed = std::to_string(std::lround(heli.state.vel3D * MPS_TO_KNOTS)) + " kt, "
        + std::to_string(std::lround(heli.environment.barAlt)) + " ft";
    //Too heavy to hold level here: the first airspeed along the nose that does. A sim that gives its own air, DCS, takes no speed.
    if (solution.torque > limit && !heli.sim.airGiven) {
        const Vec3 placedVel  = heli.state.velWorldSpaceNoWind;
        const Vec3 nose       = vectorNormalized(Vec3{heli.sim.vectorDir.x, heli.sim.vectorDir.y, 0.0});
        const double airspeed = vectorDotProduct(heli.state.velWorldSpace, nose);
        double kts            = std::max(std::floor(airspeed * MPS_TO_KNOTS / TRIM_SEED_KTS_STEP), 0.0) * TRIM_SEED_KTS_STEP;
        bool holds            = false;
        while (!holds && kts + TRIM_SEED_KTS_STEP <= TRIM_SEED_KTS_MAX) {
            kts += TRIM_SEED_KTS_STEP;
            trimSeedVelocity(heli, placedVel + nose * (kts * KNOTS_TO_MPS - airspeed));
            TrimSolution raised = trimSolve(heli, settled);
            holds = raised.torque <= limit && raised.trimmed;
            if (holds) solution = std::move(raised);
        }
        if (holds) {
            diagLog(heli, "[BMKHS] Too heavy to hold level at " + placed + ". Started level at " + std::to_string(std::lround(kts)) + " kt.");
        } else {
            trimSeedVelocity(heli, placedVel);
        }
    }
    std::string flyable;
    if (solution.torque > limit) {
        //The collective where the torque meets the limit, the cyclic and pedal as they were
        double low  = 0.0;
        double high = solution.controls[0];
        for (int i = 0; i < TRIM_SOLVE_BISECTIONS; ++i) {
            TrimControls at = solution.controls;
            at[0] = 0.5 * (low + high);
            if (trimForces(heli, at, &settled).torque > limit) high = at[0]; else low = at[0];
        }
        solution = trimSolve(heli, settled, low);
        flyable  = "torque at its continuous limit, descending";
    } else if (!solution.trimmed) {
        flyable = "the controls as far as they go";
    }
    if (!flyable.empty()) {
        diagLog(heli, "[BMKHS] Unable to trim at " + placed + ". Trimmed to a flyable state: " + flyable + ".");
    }

    const TrimControls& trim = solution.controls;
    //The rotors start settled at them
    trimForces(heli, trim, &settled);
    heli.rotorState = settled;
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

    //This frame's flight: the mixing at the trim's collective, as fmc sums it, and what the rotors get
    const ControlMixing mix = fmcControlMixing(heli, std::clamp(trim[0] + fmc.fmcAltHoldCollOut, 0.0, 1.0));
    fmc.mixPitchOut = mix[0];
    fmc.mixRollOut  = mix[1];
    fmc.mixYawOut   = mix[2];
    fmc.mixCollOut  = mix[3];
    inputToRotors(heli, false);
    //Mechanical controls start settled there
    if (heli.actuator.mechanicalControls) {
        heli.actuator.lagPitch = {trim[1], trim[1]};
        heli.actuator.lagRoll  = {trim[2], trim[2]};
        heli.actuator.lagYaw   = {input.fltCtrlYawOut, input.fltCtrlYawOut};
    }

    return {solution.torque, solution.rotorTq};
}

}
