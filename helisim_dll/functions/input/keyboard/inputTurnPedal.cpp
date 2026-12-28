/* ----------------------------------------------------------------------------
Function: inputTurnPedal

Description:
    The pedal that holds a turn: where the yaw moment is zero with the aircraft
    turning at the rate given, the SAS off, at the present weight, air, speed,
    collective and cyclic. Found by running the flight model at a few pedals
    (trimForces), on a copy of the aircraft.

Parameters:
    heli - The helicopter [Heli]
    rate - Rate of yaw, deg/s, + right [Number]

Returns:
    The pedal, -1..1 + right: the stop, where no pedal holds that rate [Number]
---------------------------------------------------------------------------- */
#include "functions/input/input.h"

#include "functions/core/core.h"

#include <cmath>

namespace bmkhs {

double inputTurnPedal(const Heli& heli, double rate) {
    Heli turning = heli;
    turning.state.angVelModelSpace = Vec3{0.0, 0.0, rad(rate)};
    turning.fmc.fmcSasYawOut       = 0.0;

    const double coll  = heli.input.collectiveOutput;
    const double pitch = inputFromTrim(heli.input.cyclicFwdAft, heli.fmc.forceTrimPosPitch);
    const double roll  = inputFromTrim(heli.input.cyclicLeftRight, heli.fmc.forceTrimPosRoll);
    //The yaw moment with the pedal there
    const auto moment = [&](double pedal) { return trimForces(turning, {coll, pitch, roll, pedal}).moment.z; };

    double low    = -1.0;
    double high   = 1.0;
    double atLow  = moment(low);
    double atHigh = moment(high);
    double pedal  = (rate > 0.0) ? 1.0 : -1.0;
    if (atLow * atHigh < 0.0) {
        //False position, the end that stays halved so both close in
        int side = 0;
        for (int i = 1; i <= 8; ++i) {
            const double next = ((low * atHigh) - (high * atLow)) / (atHigh - atLow);
            const double step = std::abs(next - pedal);
            pedal = next;
            if (i > 1 && step < 0.005) break;
            const double at = moment(pedal);
            if (at * atHigh > 0.0) {
                high   = pedal;
                atHigh = at;
                if (side == 1) atLow *= 0.5;
                side = 1;
            } else {
                low   = pedal;
                atLow = at;
                if (side == -1) atHigh *= 0.5;
                side = -1;
            }
        }
    }
    return pedal;
}

}
