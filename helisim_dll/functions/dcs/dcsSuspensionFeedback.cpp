/* ----------------------------------------------------------------------------
Function: dcsSuspensionFeedback

Description:
    ed_fm_suspension_feedback: a gear's state. DCS's suspension holds the
    aircraft on the ground; a gear carrying force is the aircraft touching it,
    Arma's isTouchingGround.

Parameters:
    idx         - The gear [Number]
    actingForce - The force on it, N [Array]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/dcs/dcs.h"

void dcsSuspensionFeedback(int idx, const double actingForce[3]) {
    if (!actingForce) return;

    const bmkhs::Vec3 force{actingForce[0], actingForce[1], actingForce[2]};
    if (bmkhs::vectorMagnitude(force) > 0.0) bmkhs::dcsEntry().contact = true;
}
