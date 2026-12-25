/* ----------------------------------------------------------------------------
Function: control, controlIndex, controlPosition

Description:
    control moves one control to one position, if its interlocks let it. A
    position that springs back is held for one whole solve (controlsRelease):
    the walk samples values, and a press and release between two frames would
    wake nothing.

Parameters:
    heli   - The helicopter [Heli]
    index  - Which, in ctrlList [Number]
    target - The position, or -1 to check again where it already is [Number]
    name   - A control's variableName, without bmkhs_ [String]

Returns:
    control         - It moved [Boolean]
    controlIndex    - Where it is in ctrlList, or -1 [Number]
    controlPosition - The position it sits in [Number]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>

namespace bmkhs {

int controlIndex(const Heli& heli, std::string_view name) {
    const auto found = heli.controls.ctrlIndex.find(std::string(name));
    return found != heli.controls.ctrlIndex.end() ? found->second : -1;
}

int controlPosition(const Heli& heli, const Control& ctl) {
    const int idx = static_cast<int>(varNumber(heli, ctl.idxVar, ctl.rest));
    return std::clamp(idx, 0, static_cast<int>(ctl.positions.size()) - 1);
}

bool control(Heli& heli, int index, int target) {
    if (index < 0 || index >= static_cast<int>(heli.controls.ctrlList.size())) return false;
    Control& ctl    = heli.controls.ctrlList[index];
    const int count = static_cast<int>(ctl.positions.size());
    const int cur   = controlPosition(heli, ctl);

    //A rotary steps round from the last position to the first; everything else stops at its ends.
    int want = (target < 0) ? cur : target;
    want     = ctl.wraps ? want % count : std::min(want, count - 1);

    //The interlock stops the throw, not the state: a control inhibited where it is stays there.
    if (!controlAllowed(heli, index, want)) return false;

    const bool moved = want != cur;
    if (moved) controlPublish(heli, ctl, want, cur);

    //Holding again on an unmoved repeat is what keeps a held key thrown.
    ctl.held = ctl.positions[want].springsBack ? want : -1;
    return moved;
}

}
