/* ----------------------------------------------------------------------------
Function: massGiven

Description:
    The aircraft's weight and balance, where the sim owns them - DCS. It
    totals the load itself and reports the mass and the centre of mass, and
    they are taken as they are, so the model flies the weight the sim moves.

    Not in the SQF: Arma leaves the mass to Core, which totals it and sets it.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

namespace bmkhs {

void massGiven(Heli& heli) {
    heli.mass.gwt = heli.sim.mass;
    heli.mass.cg  = heli.sim.centerOfMass.y;
}

}
