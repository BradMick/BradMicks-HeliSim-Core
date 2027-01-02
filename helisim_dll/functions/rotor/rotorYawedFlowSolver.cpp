/* ----------------------------------------------------------------------------
Function: rotorYawedFlowSolver

Description:
    A section's lift and drag with the air running out along the blade as well as
    across it. Only the air across makes lift, so the section reads a smaller
    angle the more the air is yawed: it stalls later and lifts more at its most,
    and short of the stall the lift does not change.

    NASA CR-166309, pages 5.1-23 to 5.1-28, simple sweep theory. Past the stall
    the angle read runs straight on to 180 deg, as it has it. It goes by the
    blade's own air, so it is every rotor's.

Parameters:
    airfoil - Its section
    aoa     - Its angle across the blade, deg
    lag     - How far its stall lags that, deg (rotorDynamicStallSolver)
    mach    - Of the air across
    cosYaw  - The air across over all of it in the blade's plane

Returns:
    The coefficients, on the air across, and the angle the lift is read for [YawedCoefs]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>
#include <cmath>

#include "functions/rotor/rotor.hpp"

namespace bmkhs {

//The angle from no lift a section is read at, deg, how fast it goes with its own, and the angles that holds between
struct YawedAngle {
    double angle = 0.0, slope = 1.0, low = 0.0, high = 0.0;
};

static YawedAngle yawedAngle(double angle, double share) {
    const double edge = std::min(YAWED_STALL / share, YAWED_EDGE_MAX);
    if (std::abs(angle) <= edge) return {angle * share, share, -edge, edge};
    const double slope = (180.0 - (edge * share)) / (180.0 - edge);
    const double read  = (edge * share) + (slope * (std::abs(angle) - edge));
    return (angle > 0.0) ? YawedAngle{read, slope, edge, 360.0} : YawedAngle{-read, slope, -360.0, -edge};
}

YawedCoefs rotorYawedFlowSolver(const Airfoil& airfoil, double aoa, double lag, double mach, double cosYaw) {
    const double zero     = airfoil.zeroLift;
    const double squared  = cosYaw * cosYaw;
    const YawedAngle lift = yawedAngle(aoa - zero, squared);
    const YawedAngle drag = yawedAngle(aoa - zero, cosYaw);
    const AirfoilCoefs atLift = airfoilCoefs(airfoil, lift.angle + zero - lag, mach);
    const AirfoilCoefs atDrag = airfoilCoefs(airfoil, drag.angle + zero - lag, mach);

    YawedCoefs yawed;
    yawed.coefs.lift      = atLift.lift / squared;
    yawed.coefs.drag      = atDrag.drag / cosYaw;
    yawed.coefs.liftSlope = atLift.liftSlope * lift.slope / squared;
    yawed.coefs.dragSlope = atDrag.dragSlope * drag.slope / cosYaw;
    //The angles, its own, that both readings hold between
    const auto own        = [&](double row, const YawedAngle& read) { return aoa + ((row + lag - zero - read.angle) / read.slope); };
    yawed.coefs.low       = std::max({own(atLift.low, lift), own(atDrag.low, drag), lift.low + zero, drag.low + zero});
    yawed.coefs.high      = std::min({own(atLift.high, lift), own(atDrag.high, drag), lift.high + zero, drag.high + zero});
    yawed.liftAngle       = lift.angle;
    yawed.liftAngleSlope  = lift.slope;
    return yawed;
}

}
