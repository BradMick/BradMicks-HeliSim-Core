/* ----------------------------------------------------------------------------
Function: dcsSetRounds

Description:
    The rounds left in the gun on a station, as the cockpit reads them of DCS.

Parameters:
    station - DCS's number for it, 0 up [Number]
    rounds  - Left; 0 where it carries no gun [Number]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/dcs/dcs.h"

#include <algorithm>
#include <cmath>

void dcsSetRounds(int station, double rounds) {
    if (station < 0 || station >= bmkhs::DCS_STATIONS || !std::isfinite(rounds)) return;
    bmkhs::dcsEntry().rounds[station] = std::max(0.0, rounds);
}