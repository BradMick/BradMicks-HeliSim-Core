/* ----------------------------------------------------------------------------
Function: inputGiven

Description:
    The pilot's controls as the sim read them itself, in inputRead's place: Arma's
    fn_inputRead, which knows its menus, map, freelook and Zeus.

Parameters:
    heli - The helicopter [Heli]

Returns:
    This machine's player is flying it [Boolean]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/input/input.h"

namespace bmkhs {

bool inputGiven(Heli& heli) {
    const Sim& sim = heli.sim;
    if (!sim.piloted) return false;

    Input& input = heli.input;
    input.pitchScheme          = static_cast<CyclicScheme>(sim.pitchScheme);
    input.rollScheme           = static_cast<CyclicScheme>(sim.rollScheme);
    input.pedalScheme          = static_cast<PedalScheme>(sim.pedalScheme);
    input.keyboardCollective   = sim.keyboardCollective;
    input.inputPitch           = sim.inputPitch;
    input.inputRoll            = sim.inputRoll;
    input.inputPedal           = sim.inputPedal;
    input.inputPedalBind       = sim.inputPedalBind;
    input.inputCollective      = sim.inputCollective;
    input.inputCollectiveMoved = sim.inputCollectiveMoved;
    input.inputCollectiveKey   = sim.inputCollectiveKey;
    return true;
}

}
