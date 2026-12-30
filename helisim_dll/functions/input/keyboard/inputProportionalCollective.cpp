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

//Torque the rotors and the drivetrain's own drag ask of the engines, Nm at their shaft
static double tqDemand(const Heli& heli) {
    double tq = 0.0;
    for (const RotorRuntime& rotor : heli.rotorRuntime) tq += rotor.reqEngTorque;
    for (const Engine& engine : heli.engines) tq += engine.refTq * heli.drivetrainDrag;
    return tq;
}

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
        input.propCollTqLagged = tqDemand(heli);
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
    const Vec3& vel    = heli.state.velModelSpace;
    const double velXY = std::min(vectorMagnitude(Vec3{vel.x, vel.y, 0.0}), VEL_VNE);
    double lift        = 0.0;
    for (std::size_t i = 0; i < heli.rotors.size(); ++i) {
        const Rotor& rotor = heli.rotors[i];
        if (rotor.type != MAIN) continue;
        //Blade lift per unit of lever, less what the inflow it draws takes back
        const double radius = rotor.bladeRadius;
        const double tip    = (2.0 * std::numbers::pi) * ((heli.xmsnOutputRpm / rotor.gearRatio) / 60.0) * radius;
        if (tip <= 1.0) continue;
        const std::vector<double>& flows = heli.rotorState.rotorInducedFlow[i];
        double flow = 0.0;
        for (const double each : flows) flow += each / static_cast<double>(flows.size());
        const double through  = vel.z + flow;
        const double air      = std::max(std::sqrt((velXY * velXY) + (through * through)), 1.0);
        const double rho      = heli.environment.rho;
        const double blades   = 0.5 * rho * rotor.numBlades * rotor.bladeChord * radius * BLADE_LIFT_SLOPE;
        const double perRad   = blades * (((tip * tip) / 3.0) + ((velXY * velXY) / 2.0));
        const double perFlow  = blades * tip / 2.0;
        const double flowPerN = 1.0 / (2.0 * rho * std::numbers::pi * radius * radius * (air + (flow * through / air)));
        lift += rad(rotor.collMax - rotor.collMin) * perRad / std::max(1.0 + (perFlow * flowPerN), 1.0);
    }
    //What the rotors and the drivetrain ask now over what they asked PROPCOLL_TQ_LAG ago: where the gauge is going
    const double demand = tqDemand(heli);
    input.propCollTqLagged += (demand - input.propCollTqLagged) * (1.0 - std::exp(-deltaTime / PROPCOLL_TQ_LAG));
    const double ahead       = (input.propCollTqLagged > 0.0) ? demand / input.propCollTqLagged : 1.0;
    const double accPerLever = std::max(lift / std::max(heli.mass.gwt, 1.0), PROPCOLL_ACC_MIN);

    /////////////////////////////////////////////////////////////////////////////////////////////
    // Limits               /////////////////////////////////////////////////////////////////////
    /////////////////////////////////////////////////////////////////////////////////////////////
    //The least room to the limit that stops the lever, on any engine driving the rotor, in bands of it: 1 and over is clear of it, 0 is on it
    double room = 1.0;
    bool easing = false;
    const auto limited = [&](const std::vector<std::array<double, 3>>& tiers, double value, double band, std::vector<PropCollWindow>& clock, double heading = 1.0) {
        if (tiers.empty()) return;
        const std::size_t last = tiers.size() - 1;
        if (clock.size() < tiers.size()) clock.resize(tiers.size());

        //The time used in each tier, and the first tier that stops the lever
        std::size_t stop = tiers.size();
        for (std::size_t t = 0; t < tiers.size(); ++t) {
            const double limit     = tiers[t][0];
            const double seconds   = tiers[t][1];
            const double ceiling   = (t == last) ? 1e10 : tiers[t + 1][0];
            PropCollWindow& window = clock[t];
            if (value > limit) {
                if (value <= ceiling) window.used = std::min(window.used + deltaTime, seconds);
                window.spent = window.spent || window.used >= (seconds - PROPCOLL_WINDOW_LEAD);
            } else {
                window.used  = std::max(window.used - deltaTime, 0.0);
                window.spent = window.spent && window.used > 0.0;
            }
            if (stop > last && (window.spent || seconds < PROPCOLL_WINDOW_MIN)) stop = t;
        }
        stop = std::min(stop, last);

        double line          = tiers[stop][0];
        const double allowed = tiers[stop][1];
        const bool runOut    = allowed >= PROPCOLL_WINDOW_MIN && clock[stop].spent;
        if (runOut || (stop > 0 && allowed <= 0.0)) line *= 1.0 - PROPCOLL_WINDOW_UNDER;
        const double left = (1.0 - ((value * heading) / line)) / band;
        if (left < room) {
            room   = left;
            easing = runOut;
        }
    };
    if (input.propCollWindows.size() < heli.engines.size()) input.propCollWindows.resize(heli.engines.size());
    for (std::size_t i = 0; i < heli.engines.size() && i < heli.engineRuntime.size(); ++i) {
        const Engine& engine         = heli.engines[i];
        const EngineRuntime& runtime = heli.engineRuntime[i];
        if (!drives(runtime)) continue;
        auto& windows = input.propCollWindows[i];
        limited(heli.isSingleEng ? engine.tqLimitsSe  : engine.tqLimits,  runtime.engPctTq, PROPCOLL_TQ_BAND,  windows[0], ahead);
        limited(heli.isSingleEng ? engine.tgtLimitsSe : engine.tgtLimits, runtime.engTgt,   PROPCOLL_TGT_BAND, windows[1]);
        limited(engine.ngLimits, runtime.engPctNg, PROPCOLL_NG_BAND, windows[2]);
    }

    /////////////////////////////////////////////////////////////////////////////////////////////
    // The lever            /////////////////////////////////////////////////////////////////////
    /////////////////////////////////////////////////////////////////////////////////////////////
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
        const double cmdStep = PROPCOLL_CLIMB_ACC * deltaTime;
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
    input.propCollRoom      = room;

    return leverNew;
}

}
