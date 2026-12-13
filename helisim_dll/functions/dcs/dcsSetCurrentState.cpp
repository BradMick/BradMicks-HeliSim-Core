/* ----------------------------------------------------------------------------
Function: dcsSetCurrentState

Description:
    ed_fm_set_current_state: the aircraft's motion in DCS's world axes, before
    the frame. Its forward and up are its body x and y axes, turned by its
    orientation.

Parameters:
    ax..az           - Acceleration, m/s2 [Number]
    vx..vz           - Velocity, m/s [Number]
    px..pz           - The center of the body's position, m [Number]
    omegadotx..z     - Angular acceleration, rad/s2 [Number]
    omegax..z        - Angular velocity, rad/s [Number]
    quaternionX..W   - Orientation [Number]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/dcs/dcs.h"

void dcsSetCurrentState(double ax, double ay, double az, double vx, double vy, double vz, double px, double py, double pz,
    double omegadotx, double omegadoty, double omegadotz, double omegax, double omegay, double omegaz,
    double quaternionX, double quaternionY, double quaternionZ, double quaternionW) {
    bmkhs::Dcs& dcs     = bmkhs::dcsEntry();
    dcs.position        = bmkhs::Vec3{px, py, pz};
    dcs.velocity        = bmkhs::Vec3{vx, vy, vz};
    dcs.angularVelocity = bmkhs::Vec3{omegax, omegay, omegaz};

    const bmkhs::Vec3 q{quaternionX, quaternionY, quaternionZ};
    dcs.forward = bmkhs::mathQuaternionRotate({1.0, 0.0, 0.0}, q, quaternionW);
    dcs.up      = bmkhs::mathQuaternionRotate({0.0, 1.0, 0.0}, q, quaternionW);
}
