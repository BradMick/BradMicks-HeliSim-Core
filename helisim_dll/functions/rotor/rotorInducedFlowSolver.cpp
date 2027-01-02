/* ----------------------------------------------------------------------------
Function: rotorInducedFlowSolver

Description:
    One blade element's induced velocity, by momentum theory over its share of the disc:
        vi * sqrt (V^2 + (Vc + vi)^2) = T / (2 rho A)
    One Newton step a frame from the last frame's, the lift's own fall with vi
    in the slope, so it needs no iterations and no relaxation.

    The airfoil is read at the angle last frame's inflow leaves. The new inflow
    moves the angle, and the coefficients along their slopes; only past a row of
    the table is it read again.

Parameters:
    inducedFlow  - Last frame's, m/s. Set to this one's
    theta        - Blade pitch there, deg
    V_climb      - The disc's speed along the mast, m/s, + up
    V_fwd        - Its speed in its own plane, m/s
    bladeVel     - The blade point's own speed along the mast from flapping,
                   the forward speed at its flap angle and the aircraft's
                   turning, m/s, + up. It is no part of the disc's climb
    v            - The air's speed along the blade's travel there, m/s, - from
                   behind: inboard on the retreating side
    k            - Lift for a lift coefficient of 1 over 2 rho A
    airfoil      - Its section
    mach         - The blade point's
    ground       - The share of it the ground leaves (rotorGroundEffectSolver)
    lag          - How far the section's stall lags its angle, deg: it is read
                   that much behind, and its lift goes on rising from there
                   (rotorDynamicStallSolver)
    cosYaw       - The air across the blade over all of it in the blade's plane (rotorYawedFlowSolver)

Returns:
    The induced flow through the disc and the section's coefficients at the angle it leaves [InducedFlow]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>
#include <cmath>

namespace bmkhs {

//The tables run from -180 to 180 deg
static double wrapped(double aoa) {
    return (aoa > 180.0) ? aoa - 360.0 : (aoa < -180.0) ? aoa + 360.0 : aoa;
}

//What the lift read lag deg behind is multiplied by: on the line from no lift through it. angle is from no lift
static double carried(double angle, double lag) {
    return (lag == 0.0 || std::abs(angle - lag) < 0.1) ? 1.0 : angle / (angle - lag);
}

InducedFlow rotorInducedFlowSolver(double& inducedFlow, double theta, double V_climb, double V_fwd, double bladeVel, double v,
    double k, const Airfoil& airfoil, double mach, double ground, double lag, double cosYaw) {
    const double vi       = inducedFlow;
    const double s        = V_climb + (ground * vi);
    const double w        = std::max(std::sqrt((V_fwd * V_fwd) + (s * s)), 1.0);
    const double aoa      = wrapped(theta - atan2Deg(s + bladeVel, v));
    YawedCoefs yawed      = rotorYawedFlowSolver(airfoil, aoa, lag, mach, cosYaw);
    AirfoilCoefs& coefs   = yawed.coefs;

    //With the air from behind, the section's lift is down
    const double up       = ((v < 0.0) ? -coefs.lift : coefs.lift) * carried(yawed.liftAngle, lag);
    //Lift slope, 0.1 per deg
    const double slope    = 5.73 / std::max(std::abs(v), 1.0);
    inducedFlow = vi - (((vi * w) - (k * (up + (slope * bladeVel)))) / (w + (vi * s * ground / w) + (k * slope * ground)));

    const double flow     = ground * inducedFlow;
    const double aoaNew   = wrapped(theta - atan2Deg(V_climb + flow + bladeVel, v));
    if (aoaNew < coefs.low || aoaNew >= coefs.high) {
        yawed = rotorYawedFlowSolver(airfoil, aoaNew, lag, mach, cosYaw);
    } else {
        coefs.lift      += coefs.liftSlope * (aoaNew - aoa);
        coefs.drag      += coefs.dragSlope * (aoaNew - aoa);
        yawed.liftAngle += yawed.liftAngleSlope * (aoaNew - aoa);
    }
    coefs.lift *= carried(yawed.liftAngle, lag);
    return {flow, coefs};
}

}
