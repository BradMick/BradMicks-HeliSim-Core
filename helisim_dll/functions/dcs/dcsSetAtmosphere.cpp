/* ----------------------------------------------------------------------------
Function: dcsSetAtmosphere

Description:
    ed_fm_set_atmosphere: the air at the aircraft, before the frame. Core flies
    on DCS's air (3.7).

Parameters:
    h           - Altitude above sea level, m [Number]
    t           - Temperature, K [Number]
    a           - Speed of sound, m/s [Number]
    ro          - Density, kg/m3 [Number]
    p           - Pressure, Pa [Number]
    windX..Z    - The wind, its turbulence in it, world axes, m/s [Number]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/dcs/dcs.h"

void dcsSetAtmosphere(double h, double t, double a, double ro, double p, double windX, double windY, double windZ) {
    bmkhs::Dcs& dcs    = bmkhs::dcsEntry();
    dcs.airGiven       = true;
    dcs.airTemperature = t;
    dcs.airPressure    = p;
    dcs.airDensity     = ro;
    dcs.airWind        = bmkhs::Vec3{windX, windY, windZ};
}
