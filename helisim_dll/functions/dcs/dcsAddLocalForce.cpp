/* ----------------------------------------------------------------------------
Function: dcsAddLocalForce

Description:
    ed_fm_add_local_force: the frame's force, at the center of mass DCS gave,
    in DCS's body axes.

Parameters:
    force - Filled: N [Array]
    pos   - Filled: where it acts, m [Array]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/dcs/dcs.h"

void dcsAddLocalForce(double force[3], double pos[3]) {
    const bmkhs::Dcs& dcs = bmkhs::dcsEntry();
    force[0] = dcs.force.x;
    force[1] = dcs.force.y;
    force[2] = dcs.force.z;
    pos[0]   = dcs.centerOfMass.x;
    pos[1]   = dcs.centerOfMass.y;
    pos[2]   = dcs.centerOfMass.z;
}
