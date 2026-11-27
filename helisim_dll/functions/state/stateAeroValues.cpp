/* ----------------------------------------------------------------------------
Function: stateAeroValues

Description:
    The helicopter's sideslip: as an angle of the airflow, and as the lateral
    g the trim ball shows.

    Reference:
    https://www.mathworks.com/help/aeroblks/incidencesideslipairspeed.html
    https://trace.tennessee.edu/cgi/viewcontent.cgi?referer=&httpsredir=1&article=5851&context=utk_gradthes

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>

#include "functions/core/core.hpp"

namespace bmkhs {

void stateAeroValues(Heli& heli) {
    State& state = heli.state;

    const Vec3 totVel = state.velModelSpace;

    //Beta (sideslip): airflow angle in the yaw plane (lateral vs total velocity).
    const double beta_deg = (vectorMagnitude(totVel) == 0.0) ? 0.0 : asinDeg(totVel.x / vectorMagnitude(totVel));
    //Beta (sideslip): lateral specific force in G - the trim ball.
    const double beta_g_raw  = std::clamp(state.bodyAccel.x / GRAVITY, -1.0, 1.0);
    const double deltaTime   = state.deltaTime;
    const double alpha       = (deltaTime > 0.0 && deltaTime < 1.0) ? 1.0 - std::exp(-deltaTime / BETA_G_TAU) : 1.0;
    const double beta_g_prev = state.aero_beta_g_prev;
    const double beta_g      = beta_g_prev + ((beta_g_raw - beta_g_prev) * alpha);

    state.aero_beta_deg    = beta_deg;
    state.aero_beta_g      = beta_g;
    state.aero_beta_g_prev = beta_g;
}

}
