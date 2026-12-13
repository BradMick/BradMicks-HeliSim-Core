/* ----------------------------------------------------------------------------
Function: coreInput

Description:
    The pilot's controls this frame, as the sim's binds give them - what the
    SQF's keybind handlers, inputAnalogHandler and inputNonAnalogHandler, keep
    on the aircraft. Each axis comes with the scheme that has it, as the last
    used scheme has the axis in the SQF.

Parameters:
    heli               - The helicopter [Heli]
    pitch              - Forward less backward, -1..1 [Number]
    pitchScheme        - Its scheme [CyclicScheme]
    roll               - Left less right, -1..1 [Number]
    rollScheme         - Its scheme [CyclicScheme]
    pedal              - Right less left, -1..1 [Number]
    pedalScheme        - Its scheme [PedalScheme]
    keyboardCollective - The keys have the collective; false, the lever [Boolean]
    collectiveUp       - The raise key held [Boolean]
    collectiveDn       - The lower key held [Boolean]
    collectiveAxis     - The lever, 0..1 [Number]

Returns:
    Nothing. The export takes each scheme by its name, "kb", "hotasGamepad" or
    "mouse", and "kbGamepad", "hotas" or "mouse" for the pedals, and returns
    false, with nothing taken, for any other.
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/core/core.h"

#include <optional>
#include <string_view>

namespace bmkhs {

void coreInput(Heli& heli, double pitch, CyclicScheme pitchScheme, double roll, CyclicScheme rollScheme, double pedal,
    PedalScheme pedalScheme, bool keyboardCollective, bool collectiveUp, bool collectiveDn, double collectiveAxis) {
    //Gate on HeliSim being initialised, as the handlers do
    if (!heli.initialised) return;

    Input& input = heli.input;
    input.pitchAxis          = pitch;
    input.pitchScheme        = pitchScheme;
    input.rollAxis           = roll;
    input.rollScheme         = rollScheme;
    input.pedalAxis          = pedal;
    input.pedalScheme        = pedalScheme;
    input.keyboardCollective = keyboardCollective;
    input.kbCollectiveUp     = collectiveUp;
    input.kbCollectiveDn     = collectiveDn;
    input.collectiveAxis     = collectiveAxis;
}

}

namespace {

std::optional<bmkhs::CyclicScheme> toCyclicScheme(const char* name) {
    const std::string_view scheme = name ? name : "";
    if (scheme == "kb")           return bmkhs::CyclicScheme::kb;
    if (scheme == "hotasGamepad") return bmkhs::CyclicScheme::hotasGamepad;
    if (scheme == "mouse")        return bmkhs::CyclicScheme::mouse;
    return std::nullopt;
}

std::optional<bmkhs::PedalScheme> toPedalScheme(const char* name) {
    const std::string_view scheme = name ? name : "";
    if (scheme == "kbGamepad") return bmkhs::PedalScheme::kbGamepad;
    if (scheme == "hotas")     return bmkhs::PedalScheme::hotas;
    if (scheme == "mouse")     return bmkhs::PedalScheme::mouse;
    return std::nullopt;
}

}

bool coreInput(int heli, double pitch, const char* pitchScheme, double roll, const char* rollScheme, double pedal,
    const char* pedalScheme, bool keyboardCollective, bool collectiveUp, bool collectiveDn, double collectiveAxis) {
    const std::optional<bmkhs::CyclicScheme> pitchIn = toCyclicScheme(pitchScheme);
    const std::optional<bmkhs::CyclicScheme> rollIn  = toCyclicScheme(rollScheme);
    const std::optional<bmkhs::PedalScheme> pedalIn  = toPedalScheme(pedalScheme);
    if (!pitchIn || !rollIn || !pedalIn) return false;

    bmkhs::coreInput(bmkhs::coreHeli(heli), pitch, *pitchIn, roll, *rollIn, pedal, *pedalIn, keyboardCollective,
        collectiveUp, collectiveDn, collectiveAxis);
    return true;
}
