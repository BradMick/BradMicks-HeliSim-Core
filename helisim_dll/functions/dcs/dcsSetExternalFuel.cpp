/* ----------------------------------------------------------------------------
Function: dcsSetExternalFuel

Description:
    ed_fm_set_external_fuel: the fuel in a tank on a station, when it is loaded,
    reloaded or taken off. DCS's mass has the empty tank only. One such tank is
    carried: the first station to give fuel, until it gives none.

Parameters:
    station - DCS's number for it [Number]
    fuel    - kg [Number]
    x, y, z - The station, body axes, m [Number]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/dcs/dcs.h"

#include <cmath>

void dcsSetExternalFuel(int station, double fuel, double x, double y, double z) {
    if (station < 0 || !std::isfinite(fuel) || fuel < 0.0 || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) return;
    bmkhs::Dcs& dcs = bmkhs::dcsEntry();
    if (dcs.externalStation >= 0 && station != dcs.externalStation) return;
    if (fuel == 0.0 && dcs.externalStation < 0) return;

    dcs.externalStation   = fuel > 0.0 ? station : -1;
    dcs.externalFuel.mass = fuel;
    if (!dcs.externalPlaced) dcs.externalFuel.position = bmkhs::Vec3{x, y, z};
}
