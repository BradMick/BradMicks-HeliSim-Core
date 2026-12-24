/* ----------------------------------------------------------------------------
Function: inputScheme

Description:
    The hand-off: which control scheme has an axis. The keys take it on a press
    or a release. A stick, pedal, lever or mouse takes it once it has moved
    INPUT_TAKE_TRAVEL from where it rested when another scheme last took the
    axis; until then nothing changes, so a jittering axis takes nothing. The
    scheme that has the axis keeps it, however little it moves.

    Called by the bind handlers with the bind's new value already in place.

Parameters:
    heli   - The helicopter [Heli]
    axis   - Pitch, roll, yaw for the pedals, or collective [ControlAxis]
    source - The scheme used [InputSource]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/input/input.h"

#include "functions/core/core.h"
#include "functions/core/core.hpp"

#include <cmath>

namespace bmkhs {

namespace {

CyclicScheme cyclicScheme(InputSource source) {
    return (source == InputSource::keys) ? CyclicScheme::kb
        : (source == InputSource::hotas) ? CyclicScheme::hotasGamepad : CyclicScheme::mouse;
}

PedalScheme pedalScheme(InputSource source) {
    return (source == InputSource::keys) ? PedalScheme::kbGamepad
        : (source == InputSource::hotas) ? PedalScheme::hotas : PedalScheme::mouse;
}

}

void inputScheme(Heli& heli, ControlAxis axis, InputSource source) {
    Input& input = heli.input;
    ControlBinds& binds = (axis == ControlAxis::pitch) ? input.pitchBinds
        : (axis == ControlAxis::roll) ? input.rollBinds
        : (axis == ControlAxis::yaw) ? input.pedalBinds : input.collectiveBinds;

    if (source != InputSource::keys) {
        const bool has = (axis == ControlAxis::pitch) ? input.pitchScheme == cyclicScheme(source)
            : (axis == ControlAxis::roll) ? input.rollScheme == cyclicScheme(source)
            : (axis == ControlAxis::yaw) ? input.pedalScheme == pedalScheme(source) : !input.keyboardCollective;
        if (has) return;
        const bool hotas = source == InputSource::hotas;
        const double moved = hotas ? binds.hotas.position() - binds.hotasRest : binds.mouse.position() - binds.mouseRest;
        if (std::abs(moved) < INPUT_TAKE_TRAVEL) return;
    }

    //It takes the axis. The others rest where they are now.
    if (source != InputSource::hotas) binds.hotasRest = binds.hotas.position();
    if (source != InputSource::mouse) binds.mouseRest = binds.mouse.position();
    switch (axis) {
        case ControlAxis::pitch:      input.pitchScheme        = cyclicScheme(source); break;
        case ControlAxis::roll:       input.rollScheme         = cyclicScheme(source); break;
        case ControlAxis::yaw:        input.pedalScheme        = pedalScheme(source); break;
        case ControlAxis::collective: input.keyboardCollective = source == InputSource::keys; break;
    }
}

}
