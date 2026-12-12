/* ----------------------------------------------------------------------------
Function: diagLog

Description:
    Stands in for Arma's diag_log, which the SQF writes the RPT with. The DLL
    has no log of its own: the line is kept on the helicopter for the caller
    to read with coreLog.

Parameters:
    heli - The helicopter [Heli]
    text - The line [String]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

namespace bmkhs {

void diagLog(Heli& heli, const std::string& text) {
    heli.log.push_back(text);
}

}
