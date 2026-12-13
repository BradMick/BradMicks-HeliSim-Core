/* ----------------------------------------------------------------------------
Function: inputCenterTrimMode

Description:
    Centre trim mode, at force trim release: a control left off centre is
    locked out until it is centred again.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/input/input.h"

#include "functions/core/core.h"
#include "functions/core/core.hpp"

namespace bmkhs {

void inputCenterTrimMode(Heli& heli) {
    if (!heli.sim.currentPilotIsPlayer) return;

    const Settings& settings = coreSettings();
    Input& input             = heli.input;

    const double cyclicFwdAft    = input.cyclicFwdAft;
    const double cyclicLeftRight = input.cyclicLeftRight;
    const double pedalLeftRight  = input.pedalLeftRight;

    if (settings.cyclicCenterTrimMode) {
        if (cyclicFwdAft > CENTER_TRIM_VAL || cyclicFwdAft < -CENTER_TRIM_VAL) {
            input.flightControlLockOut = true;
        }

        if (cyclicLeftRight > CENTER_TRIM_VAL || cyclicLeftRight < -CENTER_TRIM_VAL) {
            input.flightControlLockOut = true;
        }
    }

    //Not the feet - auto pedal, unless HOTAS pedals are in use
    if (settings.pedalCenterTrimMode && !(settings.autoPedal && input.pedalScheme != PedalScheme::hotas)) {
        if (pedalLeftRight > CENTER_TRIM_VAL || pedalLeftRight < -CENTER_TRIM_VAL) {
            input.flightControlLockOut = true;
        }
    }
}

}
