/* ----------------------------------------------------------------------------
Function: utilConfigError

Description:
    A config error - kept on the helicopter and written to its log, once each,
    for the caller to read with coreConfigErrors and coreLog.

Parameters:
    heli - The helicopter [Heli]
    msg  - The error [String]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/util/util.h"

#include "functions/core/core.h"

#include <algorithm>

namespace bmkhs {

void utilConfigError(Heli& heli, const std::string& msg) {
    if (std::find(heli.configErrors.begin(), heli.configErrors.end(), msg) != heli.configErrors.end()) return;
    heli.configErrors.push_back(msg);
    diagLog(heli, msg);
}

}
