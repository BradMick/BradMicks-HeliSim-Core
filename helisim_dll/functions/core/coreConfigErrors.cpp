/* ----------------------------------------------------------------------------
Function: coreConfigErrors

Description:
    The config errors found for a helicopter, for the caller to put in its own
    log - the DLL has none. Stands in for the RPT and the on-screen line the
    SQF writes.

Parameters:
    heli - The caller's number for the aircraft [Number]

Returns:
    The errors, one to a line; empty when there are none. Good until the next
    call for the same helicopter.
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/core/core.h"

const char* coreConfigErrors(int heli) {
    bmkhs::Heli& helicopter = bmkhs::coreHeli(heli);

    helicopter.configErrorsText.clear();
    for (const std::string& error : helicopter.configErrors) {
        if (!helicopter.configErrorsText.empty()) helicopter.configErrorsText += '\n';
        helicopter.configErrorsText += error;
    }
    return helicopter.configErrorsText.c_str();
}
