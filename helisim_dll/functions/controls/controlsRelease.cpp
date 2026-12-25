/* ----------------------------------------------------------------------------
Function: controlsRelease

Description:
    Springs back the controls held at a spring-back position, after the walk
    has read them: a momentary press lasts exactly one whole walk.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

namespace bmkhs {

void controlsRelease(Heli& heli) {
    for (Control& ctl : heli.controls.ctrlList) {
        if (ctl.held < 0) continue;
        ctl.held = -1;

        const int cur = controlPosition(heli, ctl);
        if (cur != ctl.rest) controlPublish(heli, ctl, ctl.rest, cur);
    }
}

}
