/* ----------------------------------------------------------------------------
Function: dcsSetCurrentMassState

Description:
    ed_fm_set_current_mass_state: the aircraft's mass, before the frame. DCS
    owns the mass (3.5); its moments of inertia are DCS's rigid body's.

Parameters:
    mass             - kg [Number]
    centerOfMassX..Z - Body axes, m [Number]
    momentOfInertiaX..Z - kg m2 [Number]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/dcs/dcs.h"

void dcsSetCurrentMassState(double mass, double centerOfMassX, double centerOfMassY, double centerOfMassZ,
    double momentOfInertiaX, double momentOfInertiaY, double momentOfInertiaZ) {
    bmkhs::Dcs& dcs  = bmkhs::dcsEntry();
    dcs.massGiven    = true;
    dcs.mass         = mass;
    dcs.centerOfMass = bmkhs::Vec3{centerOfMassX, centerOfMassY, centerOfMassZ};
}
