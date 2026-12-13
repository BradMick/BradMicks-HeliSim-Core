/* ----------------------------------------------------------------------------
Function: dcsSetCurrentStateBodyAxis

Description:
    ed_fm_set_current_state_body_axis: the aircraft's motion in its body axes,
    before the frame. Core takes its pitch and bank - BIS_fnc_getPitchBank's
    in Arma; the rest Core works out from the world state (frameMotion).

Parameters:
    ax..az            - Acceleration, m/s2 [Number]
    vx..vz            - Velocity, m/s [Number]
    windVx..Vz        - The wind, m/s [Number]
    omegadotx..z      - Angular acceleration, rad/s2 [Number]
    omegax..z         - Angular velocity, rad/s [Number]
    yaw, pitch, roll  - rad [Number]
    angleOfAttack     - rad [Number]
    angleOfSlide      - rad [Number]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/dcs/dcs.h"

void dcsSetCurrentStateBodyAxis(double ax, double ay, double az, double vx, double vy, double vz,
    double windVx, double windVy, double windVz, double omegadotx, double omegadoty, double omegadotz,
    double omegax, double omegay, double omegaz, double yaw, double pitch, double roll,
    double angleOfAttack, double angleOfSlide) {
    bmkhs::Dcs& dcs = bmkhs::dcsEntry();
    dcs.pitch       = pitch;
    dcs.roll        = roll;
}
