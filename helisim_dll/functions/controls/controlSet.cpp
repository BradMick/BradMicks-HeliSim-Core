/* ----------------------------------------------------------------------------
Function: controlSet, controlStep

Description:
    Moves a control by name: controlSet to a position, controlStep from where
    it is now. Past the last position a rotary wraps and anything else stops
    (control); below the first, any control stays, as the SQF's does.

Parameters:
    heli - The helicopter [Heli]
    name - The control's variableName, without bmkhs_ [String]
    pos  - Position index [Number]
    step - Positions to move, + or - [Number]

Returns:
    It moved [Boolean]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

namespace bmkhs {

bool controlSet(Heli& heli, std::string_view name, int pos) {
    if (!heli.initialised) return false;
    return control(heli, controlIndex(heli, name), pos);
}

bool controlStep(Heli& heli, std::string_view name, int step) {
    const int index = controlIndex(heli, name);
    if (!heli.initialised || index < 0) return false;
    return control(heli, index, controlPosition(heli, heli.controls.ctrlList[index]) + step);
}

}
