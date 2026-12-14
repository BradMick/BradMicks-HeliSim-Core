/* ----------------------------------------------------------------------------
Function: dcsStart

Description:
    DCS starts the aircraft - ed_fm_cold_start, ed_fm_hot_start or
    ed_fm_hot_start_in_air. It is a new aircraft, as a vehicle just placed in
    Arma: coreInit and coreConfig run on its first frame, once DCS has given
    its state. The engine starts as DCS places it - off cold, running hot -
    and the binds go back to the keys, as the SQF's GetIn does. Where DCS
    places it, on the ground or in the air, is the start's own. The flight
    log starts off.

Parameters:
    config   - The pack's declarations, its main .hpp file [String]
    engineOn - The engine running [Boolean]
    inAir    - Placed in the air [Boolean]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/core/core.h"
#include "functions/dcs/dcs.h"

namespace bmkhs {

void dcsStart(const char* config, bool engineOn, bool inAir) {
    coreHeli(DCS_HELI) = Heli{};

    Dcs& dcs         = dcsEntry();
    dcs.config       = config ? config : "";
    dcs.startPending = true;
    dcs.engineOn     = engineOn;
    dcs.placedInAir  = inAir;
    dcs.binds        = DcsBinds{};
    coreSettings().flightLog = false;
}

}

void dcsColdStart(const char* config) {
    bmkhs::dcsStart(config, false, false);
}

void dcsHotStart(const char* config) {
    bmkhs::dcsStart(config, true, false);
}

void dcsHotStartInAir(const char* config) {
    bmkhs::dcsStart(config, true, true);
}
