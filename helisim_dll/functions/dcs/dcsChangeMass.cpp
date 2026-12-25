/* ----------------------------------------------------------------------------
Function: dcsChangeMass

Description:
    ed_fm_change_mass: what the fuel and the guns' rounds add to DCS's mass, and take from it as they
    go. DCS calls it after each frame until there is nothing more to say. A
    load that has moved is taken off where it was, then put on where it is.
    Nothing is said until the pack has placed the tanks.

Parameters:
    mass    - Filled: kg, + added [Number]
    pos     - Filled: where, body axes, m [Array]
    inertia - Filled: its own, kg m2 - none, a point [Array]

Returns:
    There was something to say [Boolean]
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/dcs/dcs.h"

bool dcsChangeMass(double& mass, double pos[3], double inertia[3]) {
    bmkhs::Dcs& dcs = bmkhs::dcsEntry();
    if (dcs.startPending) return false;

    const auto say = [&](double change, const bmkhs::Vec3& at) {
        mass   = change;
        pos[0] = at.x;
        pos[1] = at.y;
        pos[2] = at.z;
        inertia[0] = inertia[1] = inertia[2] = 0.0;
        return true;
    };
    for (bmkhs::DcsLoad* load : dcs.loads()) {
        const bmkhs::Vec3 moved = load->position - load->toldPosition;
        if (load->told > 0.0 && (moved.x != 0.0 || moved.y != 0.0 || moved.z != 0.0)) {
            const double told = load->told;
            load->told = 0.0;
            return say(-told, load->toldPosition);
        }
        if (load->mass != load->told) {
            const double change = load->mass - load->told;
            load->told         = load->mass;
            load->toldPosition = load->position;
            return say(change, load->position);
        }
    }
    return false;
}
