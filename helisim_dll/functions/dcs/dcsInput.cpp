/* ----------------------------------------------------------------------------
Function: dcsInput

Description:
    Hands the binds to Core for the frame: each axis from the scheme that has
    it, as inputRead reads the last used.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/dcs/dcs.h"

#include "functions/core/core.h"

namespace bmkhs {

void dcsInput(Heli& heli) {
    const DcsBinds& binds = dcsEntry().binds;

    const double pitch = (binds.pitchScheme == CyclicScheme::kb)
        ? binds.kbCyclicForward - binds.kbCyclicBackward : binds.hotasPitch;
    const double roll  = (binds.rollScheme == CyclicScheme::kb)
        ? binds.kbCyclicLeft - binds.kbCyclicRight : binds.hotasRoll;
    const double pedal = (binds.pedalScheme == PedalScheme::kbGamepad)
        ? binds.kbPedalRight - binds.kbPedalLeft : binds.hotasPedal;

    coreInput(heli, pitch, binds.pitchScheme, roll, binds.rollScheme, pedal, binds.pedalScheme,
        binds.keyboardCollective, binds.kbCollectiveUp, binds.kbCollectiveDn, binds.hotasCollective);
}

}
