/* ----------------------------------------------------------------------------
Function: coreLog

Description:
    The lines diagLog has kept for a helicopter since the last call, for the
    caller to put in its own log - the DLL has none. Stands in for the RPT
    the SQF writes with diag_log.

Parameters:
    heli - The caller's number for the aircraft [Number]

Returns:
    The lines, one to a line; empty when there are none. Good until the next
    call for the same helicopter.
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/core/core.h"

const char* coreLog(int heli) {
    bmkhs::Heli& helicopter = bmkhs::coreHeli(heli);

    helicopter.logText.clear();
    for (const std::string& line : helicopter.log) {
        if (!helicopter.logText.empty()) helicopter.logText += '\n';
        helicopter.logText += line;
    }
    helicopter.log.clear();
    return helicopter.logText.c_str();
}
