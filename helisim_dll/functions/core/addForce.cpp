/* ----------------------------------------------------------------------------
Function: addForce

Description:
    Stands in for Arma's addForce, which the SQF calls where a force is made.
    The DLL calls no sim: the force is kept on the helicopter for the caller
    to take and apply. coreUpdate empties the list at the start of each frame.

    The force is as it is, in newtons. The SQF multiplies each by the frame
    time before Arma's addForce; here that is done where a sim wants it, as
    the forces are handed out.

Parameters:
    heli     - The helicopter [Heli]
    force    - The force, in the aircraft's axes, N [Vec3]
    position - Where on the aircraft it acts, in the aircraft's axes, m [Vec3]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

namespace bmkhs {

void addForce(Heli& heli, const Vec3& force, const Vec3& position) {
    heli.forces.push_back(Force{force, position});
}

}
