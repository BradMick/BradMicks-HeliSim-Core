/* ----------------------------------------------------------------------------
Function: inputAnalogHandler

Description:
    An analog bind's new value, by the name Core's CfgUserActions gives it: the
    stick, the pedals, the collective lever and the mouse, each way its own
    bind. inputScheme decides whether it takes the axis.

    A flight director target's value is a fraction, 0..1, of its declared range,
    so an axis and a cockpit knob are the same input. Freelook on the mouse is the sim's.

Parameters:
    heli  - The helicopter [Heli]
    name  - The bind's name [String]
    value - 0..1 [Number]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/core/core.h"
#include "functions/input/input.h"

#include <algorithm>
#include <cmath>

namespace bmkhs {

void inputAnalogHandler(Heli& heli, std::string_view name, double value) {
    //Gate on HeliSim being initialised, not on an airframe class - Core is airframe-agnostic
    if (!heli.initialised || !std::isfinite(value)) return;

    //Flight director targets
    for (const auto& [bind, target] : {std::pair{"bmkhs_fdRaltTarget", "ralt"}, std::pair{"bmkhs_fdAltTarget", "alt"}, std::pair{"bmkhs_fdAltpTarget", "altp"},
                                       std::pair{"bmkhs_fdIasTarget", "ias"}, std::pair{"bmkhs_fdHdgTarget", "hdg"}}) {
        if (name != bind) continue;
        if (!heli.fmc.flightDirector) return;
        const auto declared = heli.fmc.flightDirector->targets.find(target);
        if (declared == heli.fmc.flightDirector->targets.end()) return;
        fmcFdTarget(heli, target, mathLinearInterp(InterpPair{{{0.0, declared->second.min}, {1.0, declared->second.max}}}, value)[1]);
        return;
    }

    Input& input = heli.input;
    struct Bind { std::string_view name; double& out; ControlAxis axis; InputSource source; };
    const Bind binds[] = {
        {"bmkhs_hotasGamepadPitchForward",  input.pitchBinds.hotas.plus,       ControlAxis::pitch,      InputSource::hotas},
        {"bmkhs_hotasGamepadPitchBackward", input.pitchBinds.hotas.minus,      ControlAxis::pitch,      InputSource::hotas},
        {"bmkhs_hotasGamepadRollLeft",      input.rollBinds.hotas.plus,        ControlAxis::roll,       InputSource::hotas},
        {"bmkhs_hotasGamepadRollRight",     input.rollBinds.hotas.minus,       ControlAxis::roll,       InputSource::hotas},
        {"bmkhs_hotasPedalLeft",            input.pedalBinds.hotas.minus,      ControlAxis::yaw,        InputSource::hotas},
        {"bmkhs_hotasPedalRight",           input.pedalBinds.hotas.plus,       ControlAxis::yaw,        InputSource::hotas},
        {"bmkhs_mousePitchForward",         input.pitchBinds.mouse.plus,       ControlAxis::pitch,      InputSource::mouse},
        {"bmkhs_mousePitchBackward",        input.pitchBinds.mouse.minus,      ControlAxis::pitch,      InputSource::mouse},
        {"bmkhs_mouseRollLeft",             input.rollBinds.mouse.plus,        ControlAxis::roll,       InputSource::mouse},
        {"bmkhs_mouseRollRight",            input.rollBinds.mouse.minus,       ControlAxis::roll,       InputSource::mouse},
        {"bmkhs_mousePedalLeft",            input.pedalBinds.mouse.minus,      ControlAxis::yaw,        InputSource::mouse},
        {"bmkhs_mousePedalRight",           input.pedalBinds.mouse.plus,       ControlAxis::yaw,        InputSource::mouse},
        {"bmkhs_collectiveUp",              input.collectiveBinds.hotas.plus,  ControlAxis::collective, InputSource::hotas},
        {"bmkhs_collectiveDn",              input.collectiveBinds.hotas.minus, ControlAxis::collective, InputSource::hotas},
    };
    for (const Bind& bind : binds) {
        if (bind.name != name) continue;
        bind.out = std::clamp(value, 0.0, 1.0);
        inputScheme(heli, bind.axis, bind.source);
        return;
    }
}

}

void inputAnalogHandler(int heli, const char* name, double value) {
    bmkhs::inputAnalogHandler(bmkhs::coreHeli(heli), name ? name : "", value);
}
