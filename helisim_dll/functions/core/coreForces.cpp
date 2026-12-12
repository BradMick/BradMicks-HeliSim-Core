/* ----------------------------------------------------------------------------
Function: coreForces

Description:
    The frame's forces for the caller to apply: the force at the center of
    mass and its moment about it, as utilAddForce gathered them. In Core's
    model axes; a game's own axes are the entry's (frameFromCore).

    As an impulse each is times the frame time Core flew the frame with -
    stateDeltaTime's, held to 0.1 s - as the SQF's are before Arma's addForce
    and addTorque. Otherwise each is plain, for DCS and Unity.

Parameters:
    heli    - The caller's number for the aircraft [Number]
    force   - Filled with the force: N, or N s as an impulse [3 Numbers]
    moment  - Filled with the moment: N m, or N m s as an impulse [3 Numbers]
    impulse - Times the frame time [Boolean]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/core/core.h"

void coreForces(int heli, double force[3], double moment[3], bool impulse) {
    const bmkhs::Heli& helicopter = bmkhs::coreHeli(heli);

    //The frame time on - an impulse - or plain
    const double scale = impulse ? helicopter.state.deltaTime : 1.0;

    force[0]  = helicopter.force.x * scale;
    force[1]  = helicopter.force.y * scale;
    force[2]  = helicopter.force.z * scale;
    moment[0] = helicopter.moment.x * scale;
    moment[1] = helicopter.moment.y * scale;
    moment[2] = helicopter.moment.z * scale;
}
