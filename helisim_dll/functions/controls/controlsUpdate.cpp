/* ----------------------------------------------------------------------------
Function: controlsUpdate

Description:
    The controls' frame, before the systems' walk. Core is not a switch's only
    writer: a fire handle may force one every frame. Where a control's On does
    not agree with its position, something else wrote it, and the control moves
    to match.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

namespace bmkhs {

void controlsUpdate(Heli& heli) {
    for (Control& ctl : heli.controls.ctrlList) {
        //A continuous control's Val is its axis, not a position's, so it would never agree.
        if (ctl.steps <= 0.0) continue;

        const int idx    = controlPosition(heli, ctl);
        const bool mine  = ctl.positions[idx].value != 0.0;
        const bool extOn = varTrue(heli, ctl.onVar, mine);
        if (extOn == mine) continue;

        //Rest where rest satisfies it, so a three-position switch forced off lands at centre
        int want = -1;
        if ((ctl.positions[ctl.rest].value != 0.0) == extOn) {
            want = ctl.rest;
        } else {
            for (std::size_t p = 0; p < ctl.positions.size() && want < 0; ++p) {
                if ((ctl.positions[p].value != 0.0) == extOn) want = static_cast<int>(p);
            }
        }

        if (want >= 0) {
            //A forced move is not a throw: no interlock stops it and it does not spring.
            ctl.held = -1;
            controlPublish(heli, ctl, want, idx);
        } else {
            //No declared position matches. The outside value stands, and the next throw puts them back in step.
            varSet(heli, ctl.gateWhyVar, std::string("extern"));
        }
    }
}

}
