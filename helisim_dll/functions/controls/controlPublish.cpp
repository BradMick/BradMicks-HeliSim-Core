/* ----------------------------------------------------------------------------
Function: controlPublish

Description:
    The only writer of a control's variables: Idx its position, Val that
    position's value, On whether that is not 0, and a flag to a position.
    Raises controlMoved, for the pack's animation and sound.

Parameters:
    heli    - The helicopter [Heli]
    ctl     - The control [Control]
    idx     - The position [Number]
    prevIdx - Where it came from [Number]
    moved   - It moved; false when seeding [Boolean]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

namespace bmkhs {

void controlPublish(Heli& heli, const Control& ctl, int idx, int prevIdx, bool moved) {
    if (idx < 0 || idx >= static_cast<int>(ctl.positions.size())) return;
    const ControlPosition& position = ctl.positions[idx];

    varSet(heli, ctl.idxVar, static_cast<double>(idx));
    varSet(heli, ctl.valVar, position.value);
    varSet(heli, ctl.onVar, position.value != 0.0);
    //So a gate can name a switch position as a plain variable: bmkhs_airSource_Apu
    for (std::size_t p = 0; p < ctl.positions.size(); ++p) {
        varSet(heli, ctl.positions[p].flagVar, static_cast<int>(p) == idx);
    }

    if (moved) {
        utilNotify(heli, "controlMoved", {ctl.variableName, static_cast<double>(idx), static_cast<double>(prevIdx),
            position.value, position.name});
    }
}

}
