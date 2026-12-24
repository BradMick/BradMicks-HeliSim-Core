/* ----------------------------------------------------------------------------
Function: inputNonAnalogHandler

Description:
    A key or button bind pressed or released, by the name Core's CfgUserActions
    gives it: the keyboard's cyclic and collective, and the keyboard's or
    gamepad's pedals. Pressed or released, inputScheme gives the keys the axis.

Parameters:
    heli  - The helicopter [Heli]
    name  - The bind's name [String]
    value - Pressed [Boolean]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/core/core.h"
#include "functions/input/input.h"

namespace bmkhs {

void inputNonAnalogHandler(Heli& heli, std::string_view name, bool value) {
    //Gate on HeliSim being initialised, not on an airframe class - Core is airframe-agnostic
    if (!heli.initialised) return;

    Input& input = heli.input;
    struct Bind { std::string_view name; double& out; ControlAxis axis; };
    const Bind binds[] = {
        {"bmkhs_kbPitchForward",      input.pitchBinds.keys.plus,       ControlAxis::pitch},
        {"bmkhs_kbPitchBackward",     input.pitchBinds.keys.minus,      ControlAxis::pitch},
        {"bmkhs_kbRollLeft",          input.rollBinds.keys.plus,        ControlAxis::roll},
        {"bmkhs_kbRollRight",         input.rollBinds.keys.minus,       ControlAxis::roll},
        {"bmkhs_kbGamepadPedalLeft",  input.pedalBinds.keys.minus,      ControlAxis::yaw},
        {"bmkhs_kbGamepadPedalRight", input.pedalBinds.keys.plus,       ControlAxis::yaw},
        {"bmkhs_kbCollectiveUp",      input.collectiveBinds.keys.plus,  ControlAxis::collective},
        {"bmkhs_kbCollectiveDn",      input.collectiveBinds.keys.minus, ControlAxis::collective},
    };
    for (const Bind& bind : binds) {
        if (bind.name != name) continue;
        bind.out = value ? 1.0 : 0.0;
        inputScheme(heli, bind.axis, InputSource::keys);
        return;
    }
}

}

void inputNonAnalogHandler(int heli, const char* name, bool value) {
    bmkhs::inputNonAnalogHandler(bmkhs::coreHeli(heli), name ? name : "", value);
}
