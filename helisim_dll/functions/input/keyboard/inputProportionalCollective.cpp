/* ----------------------------------------------------------------------------
Function: inputProportionalCollective

Description:
    The keyboard's proportional collective: a held key asks for a climb or a
    descent of PROPCOLL_CLIMB and the lever is moved to give it, inside the
    engines' limits. Released, the aircraft levels off - slow, it holds its
    height; fast, the lever stays where it is. The states are PropCollState's.

    A limit that may be exceeded for PROPCOLL_WINDOW_MIN or more does not stop
    the lever until that time is used; the first that allows less does. Its time
    used, the lever comes back under it, and the time returns second for second.

    The torque trails the lever, so its limit is met on the torque the lever is
    heading for: the reading, by what the rotors ask of the engines now over what
    they asked PROPCOLL_TQ_LAG ago.

    The climb loop works in vertical acceleration, over what the main rotors'
    lift tables give for the lever at this weight, speed, rpm and air.

Parameters:
    heli      - The helicopter [Heli]
    deltaTime - Frame time, s [Number]

Returns:
    The lever, 0..1 [Number]
---------------------------------------------------------------------------- */
#include "functions/input/input.h"

#include "functions/core/core.h"

#include <algorithm>
#include <cmath>
#include <numbers>

#include "functions/core/core.hpp"
#include "functions/rotor/rotor.hpp"

namespace bmkhs {

double inputProportionalCollective(Heli& heli, double deltaTime) {
    Input& input = heli.input;

    const int key          = input.inputCollectiveKey;
    const double climb     = heli.state.velClimb;
    const bool onGround    = stateOnGround(heli);
    const double heightAgl = heli.sim.posASL.z - std::max(heli.sim.terrainHeightASL, 0.0);

    const PropCollState was = input.propCollState;
    double lever            = input.propCollLever;
    double climbPrev        = input.propCollClimbPrev;
    //Taking the lever, it starts from where it is. Its own, not collectiveOutput, which the mechanical lag trails.
    if (was == PropCollState::off || was == PropCollState::standby) {
        lever     = input.collectiveOutput;
        climbPrev = climb;
    }

    //Under this speed the height is held
    const bool slow = heli.state.gndSpeed < KNOTS_TO_MPS * (input.propCollSlow ? PROPCOLL_HOLD_OUT_KTS : PROPCOLL_HOLD_IN_KTS);
    input.propCollSlow = slow;

    //An engine on, its lever at FLY, is one driving the rotor
    const auto drives = [](const EngineRuntime& engine) {
        return engine.engState == EngState::on && engine.engPowerLeverState == EngPowerLeverState::fly;
    };
    const bool driving = std::any_of(heli.engineRuntime.begin(), heli.engineRuntime.end(), drives);

    /////////////////////////////////////////////////////////////////////////////////////////////
    // State                /////////////////////////////////////////////////////////////////////
    /////////////////////////////////////////////////////////////////////////////////////////////
    PropCollState state = PropCollState::level;
    if (onGround)                                             state = PropCollState::ground;
    else if (!driving)                                        state = (was == PropCollState::direct || lever <= 0.0) ? PropCollState::direct : PropCollState::lowering;
    else if (key > 0)                                         state = PropCollState::climb;
    else if (key < 0)                                         state = PropCollState::descend;
    else if (heli.fmc.altHoldActive)                          state = PropCollState::standby;
    else if (was == PropCollState::hold)                      state = slow ? PropCollState::hold : PropCollState::cruise;
    else if (was == PropCollState::cruise && !slow)           state = PropCollState::cruise;

    const auto loops = [](PropCollState s) {
        return s == PropCollState::climb || s == PropCollState::descend || s == PropCollState::level || s == PropCollState::hold;
    };
    //The climb asked for starts at the climb there is
    double cmd = loops(was) ? input.propCollCmd : climb;
    if (state != was) {
        //Where the lever was when the key went down: up never takes it lower, down never higher
        if (state == PropCollState::climb || state == PropCollState::descend) input.propCollPress = lever;
        if (state == PropCollState::level) input.propCollLevelTime = 0.0;
    }

    //Slow, off the ground or let go of the up key, until it has leveled: the height goes up with the aircraft until the climb stops, so what is held
    //is where it leveled, and it is never pulled down. Coming down ends it, so a landing is left alone
    if (state == PropCollState::ground || state == PropCollState::climb) input.propCollRising = true;
    if (state == PropCollState::descend || state == PropCollState::standby || !slow) input.propCollRising = false;
    if (input.propCollRising && state == PropCollState::level) {
        state = PropCollState::hold;
        //From the climb there is, not the one the key was still asking for
        cmd = std::min(cmd, std::max(climb, 0.0));
        input.propCollHeight = heightAgl;
    }
    if (input.propCollRising && state == PropCollState::hold) {
        input.propCollHeight = std::max(input.propCollHeight, heightAgl);
        if (cmd == 0.0 && std::abs(climb) < PROPCOLL_LEVEL_CLIMB && input.propCollHeight - heightAgl < PROPCOLL_LEVEL_CLIMB) input.propCollRising = false;
    }

    //Level: slow, the height is captured where the climb stops; fast, the lever stays there
    if (state == PropCollState::level) {
        input.propCollLevelTime += deltaTime;
        const bool settled = cmd == 0.0 && std::abs(climb) < PROPCOLL_LEVEL_CLIMB;
        if (slow) {
            if (settled) {
                state = PropCollState::hold;
                input.propCollHeight = heightAgl;
            }
        } else if (settled || input.propCollLevelTime > PROPCOLL_LEVEL_TIME) {
            state = PropCollState::cruise;
        }
    }

    /////////////////////////////////////////////////////////////////////////////////////////////
    // Vertical acceleration for the lever, m/s2 per unit   /////////////////////////////////////
    /////////////////////////////////////////////////////////////////////////////////////////////
    const Vec3& vel = heli.state.velModelSpace;
    //The blades' own, from last frame's solution - rotorBlade
    double lift = 0.0;
    for (std::size_t i = 0; i < heli.rotors.size(); ++i) {
        if (heli.rotors[i].type == MAIN) lift += heli.rotorRuntime[i].thrustPerDeg * (heli.rotors[i].collMax - heli.rotors[i].collMin);
    }
    const double accPerLever = std::max(lift / std::max(heli.mass.gwt, 1.0), PROPCOLL_ACC_MIN);

    /////////////////////////////////////////////////////////////////////////////////////////////
    // The lever            /////////////////////////////////////////////////////////////////////
    /////////////////////////////////////////////////////////////////////////////////////////////
    //Room to the engines' limits - inputPowerRoom
    const double room    = input.propCollRoom;
    const bool easing    = input.propCollEasing;
    double step          = 0.0;
    double bank          = input.propCollBank;
    const double stepMax = PROPCOLL_RATE_MAX * deltaTime;

    //The climb asked for, eased onto, and the lever that gives it
    if (loops(state)) {
        double want = 0.0;
        if (state == PropCollState::climb)   want = PROPCOLL_CLIMB;
        if (state == PropCollState::descend) want = -PROPCOLL_CLIMB;
        if (state == PropCollState::hold)    want = std::clamp((input.propCollHeight - heightAgl) * PROPCOLL_HOLD_GAIN, -PROPCOLL_CLIMB, PROPCOLL_CLIMB);
        const double cmdPrev = cmd;
        const double cmdStep = ((state == PropCollState::hold && input.propCollRising) ? PROPCOLL_RISING_ACC : PROPCOLL_CLIMB_ACC) * deltaTime;
        cmd += std::clamp(want - cmd, -cmdStep, cmdStep);
        step = ((PROPCOLL_KI * (cmd - climb) * deltaTime) + (PROPCOLL_KP * ((cmd - cmdPrev) - (climb - climbPrev)))) / accPerLever;

        const double toPress = input.propCollPress - lever;
        if (state == PropCollState::climb   && step < 0.0) step = std::max(step, std::min(toPress, 0.0));
        if (state == PropCollState::descend && step > 0.0) step = std::min(step, std::max(toPress, 0.0));
        step = std::clamp(step, -stepMax, stepMax);
    }

    //The keys move the lever
    if (state == PropCollState::ground || state == PropCollState::direct) step = key * PROPCOLL_KEY_RATE * deltaTime;

    //The lift the bank costs, up to standard rate's
    if (state == PropCollState::cruise) {
        const double standard = atan2Deg(std::max(vel.y, 0.0) * rad(PROPCOLL_TURN_RATE), GRAVITY);
        const double bankLift = (GRAVITY * ((1.0 / cosDeg(std::min(std::abs(heli.sim.bank), standard))) - 1.0)) / accPerLever;
        //Leveled in a bank, the lever has it already
        if (was != PropCollState::cruise) bank = bankLift;
        step = std::clamp(bankLift - bank, -stepMax, stepMax);
    }

    //Inside a band of a limit the lever rises slower, not at all on it, and comes down over it - slowly out of a window that has run out
    if (driving && state != PropCollState::standby && room < 1.0) {
        step = std::min(step, std::max(room * PROPCOLL_LIMIT_RATE, easing ? -PROPCOLL_WINDOW_EASE : -PROPCOLL_KEY_RATE) * deltaTime);
    }

    //No engine: down fast, easing onto the bottom
    if (state == PropCollState::lowering) {
        step = -std::min(std::max(lever * PROPCOLL_DROP_PER, PROPCOLL_DROP_MIN), PROPCOLL_DROP_MAX) * deltaTime;
    }

    const double leverNew = std::clamp(lever + step, 0.0, 1.0);
    //What the lever holds for the bank, taken back off as it rolls out
    input.propCollBank      = (state == PropCollState::cruise) ? std::max(bank + (leverNew - lever), 0.0) : 0.0;
    input.propCollState     = state;
    input.propCollLever     = leverNew;
    input.propCollCmd       = cmd;
    input.propCollClimbPrev = climb;

    return leverNew;
}

}
