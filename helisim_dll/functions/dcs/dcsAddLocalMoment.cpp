/* ----------------------------------------------------------------------------
Function: dcsAddLocalMoment

Description:
    ed_fm_add_local_moment: the frame's moment about the center of mass, in
    DCS's body axes.

Parameters:
    moment - Filled: N m [Array]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/dcs/dcs.h"

void dcsAddLocalMoment(double moment[3]) {
    const bmkhs::Dcs& dcs = bmkhs::dcsEntry();
    moment[0] = dcs.moment.x;
    moment[1] = dcs.moment.y;
    moment[2] = dcs.moment.z;
}
