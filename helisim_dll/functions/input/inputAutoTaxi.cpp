/* ----------------------------------------------------------------------------
Function: inputAutoTaxi

Description:
    Auto taxi - the keyboard's and the mouse's pitch on the wheels. On the wheels the key or the
    mouse is not the cyclic: it asks for a taxi speed and the cyclic is moved to hold it.

    Two regimes, on the highest engine torque, with a gap so the boundary cannot chatter:
        TAXI    - the forward key holds AUTOTAXI_SPD forward, the back key the same backward,
                  neither brings the aircraft to a stop. Parking brake set, the cyclic is neutral.
        TAKEOFF - neither key, the cyclic is neutral. The forward key holds the pitch floor
                  (autoTaxiPitchFloor) on the rate command's pitch loop. On all its wheels the
                  loop is proportional, so it cannot force the nose down against the gear; with a
                  wheel off the ground its integral gives the aircraft the trim to reach the floor.
                  The back key is aft cyclic.

    Aft cyclic is limited by the weight on the squat strut - it backs off as the gear unloads.
    The forward key held through lift-off in TAKEOFF is a rolling takeoff: the rate command takes
    the cyclic, and the loop as it stands, and blends the key from that hold into its rate by
    AUTOTAXI_BLEND_FT (CLIMB, inputWrite). Any other key held from the wheels stays here
    until it is released.

Parameters:
    heli      - The helicopter [Heli]
    deltaTime - Frame time [Number]
    key       - The pitch key or mouse travel, + forward [Number]

Returns:
    The cyclic, + forward [Number]
---------------------------------------------------------------------------- */
#include "functions/input/input.h"

#include "functions/core/core.h"
#include "functions/core/core.hpp"

#include <algorithm>
#include <cmath>

namespace bmkhs {

double inputAutoTaxi(Heli& heli, double deltaTime, double key) {
    Input& input = heli.input;
    Pid& pid     = input.pid_autoTaxi;
    //Taking the cyclic, the hand starts from where the stick is
    const bool taking = input.autoTaxiRegime != AutoTaxiRegime::taxi && input.autoTaxiRegime != AutoTaxiRegime::takeoff;
    double out        = taking ? input.cyclicFwdAft : input.autoTaxiOut;

    //Taxi or taking off
    double tq = 0.0;
    for (const EngineRuntime& runtime : heli.engineRuntime) tq = std::max(tq, runtime.engPctTq);
    if (input.autoTaxiRegime == AutoTaxiRegime::takeoff) {
        if (tq <= AUTOTAXI_TQ_TAXI) input.autoTaxiRegime = AutoTaxiRegime::taxi;
    } else {
        input.autoTaxiRegime = (tq >= AUTOTAXI_TQ_TAKEOFF) ? AutoTaxiRegime::takeoff : AutoTaxiRegime::taxi;
    }
    const bool takeoff = input.autoTaxiRegime == AutoTaxiRegime::takeoff;

    const double weight      = inputWeightOnWheels(heli);
    const std::string& brake = heli.suspension.brakeControl;
    const bool braked        = !brake.empty() && varTrue(heli, "bmkhs_" + brake + "On");

    //The key or mouse: forward, back or released
    const double dir = (std::abs(key) < RATECMD_DEADBAND) ? 0.0 : (key < 0.0) ? -1.0 : 1.0;

    double spd    = 0.0;
    double cyclic = 0.0;
    if (!takeoff && !braked) {
        spd = dir * AUTOTAXI_SPD;
        //Released, the aircraft is stopped on the speed alone - nothing wound up to roll it back
        if (dir == 0.0) pidReset(pid);
        cyclic = std::clamp(pidRun(pid, deltaTime, spd, heli.state.velModelSpaceNoWind.y), -AUTOTAXI_CYCLIC_MAX, AUTOTAXI_CYCLIC_MAX);
    } else {
        pidReset(pid);
    }
    //The forward key's hold in TAKEOFF is the rate command's pitch loop, on the pitch floor. Its integral runs only
    //with a wheel off the ground: on all its wheels the gear holds the nose, and nothing winds up against it.
    Pid& pidPitch   = input.rateCommandPitch.pid;
    const bool hold = takeoff && dir > 0.0;
    if (hold) {
        //+ nose down is the cyclic's sense
        const double rate = RATECMD_HOLD_GAIN * (heli.sim.pitch - input.autoTaxiPitchFloor);
        const std::vector<double>& compression = heli.suspension.wheelCompression;
        const bool lifted = std::any_of(compression.begin(), compression.end(), [](double c) { return c < 0.0; });
        cyclic = std::clamp(pidRun(pidPitch, deltaTime, rate, deg(heli.state.angVelModelSpace.x), lifted), -1.0, 1.0);
    } else {
        pidReset(pidPitch);
    }
    if (takeoff && dir < 0.0) cyclic = -1.0;

    //A key is 0 or 1 - it is the hand that makes a movement of it. The takeoff hold's loop moves the cyclic itself:
    //an ease inside it is a lag that undoes its damping. Aft backs off as the gear unloads.
    out = hold ? cyclic : utilSmooth(out, cyclic, deltaTime, AUTOTAXI_HAND_TIME);
    out = std::max(out, -weight);

    input.autoTaxiSpd = spd;
    input.autoTaxiOut = out;

    return out;
}

}