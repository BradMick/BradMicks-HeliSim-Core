/* ----------------------------------------------------------------------------
Function: utilNotify

Description:
    Raises an event for the aircraft pack: Core says what happened, and the
    entry hands it to the pack, which decides what it looks and sounds like.

Parameters:
    heli  - The helicopter [Heli]
    event - Event name, e.g. "holdModeDisengaged" [String]
    data  - What goes with it [Array]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

namespace bmkhs {

void utilNotify(Heli& heli, const std::string& event, std::vector<VarValue> data) {
    heli.events.push_back({event, std::move(data)});
}

}