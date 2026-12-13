/* ----------------------------------------------------------------------------
Function: coreInput

Description:
    The pilot's controls this frame, as the sim's binds give them - what the
    SQF's keybind handlers, inputAnalogHandler and inputNonAnalogHandler, keep
    on the aircraft. Each axis comes with the scheme that has it, as the last
    used scheme has the axis in the SQF.

Parameters:
    heli               - The caller's number for the aircraft [Number]
    pitch              - Forward less backward, -1..1 [Number]
    pitchScheme        - "kb", "hotasGamepad" or "mouse" [String]
    roll               - Left less right, -1..1 [Number]
    rollScheme         - "kb", "hotasGamepad" or "mouse" [String]
    pedal              - Right less left, -1..1 [Number]
    pedalScheme        - "kbGamepad", "hotas" or "mouse" [String]
    keyboardCollective - The keys have the collective; false, the lever [Boolean]
    collectiveUp       - The raise key held [Boolean]
    collectiveDn       - The lower key held [Boolean]
    collectiveAxis     - The lever, 0..1 [Number]

Returns:
    false, with nothing taken, when a scheme is not one of those [Boolean]
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/core/core.h"

#include <optional>
#include <string_view>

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

    bmkhs::Heli& helicopter = bmkhs::coreHeli(heli);
    //Gate on HeliSim being initialised, as the handlers do
    if (!helicopter.initialised) return true;

    bmkhs::Input& input = helicopter.input;
    input.pitchAxis          = pitch;
    input.pitchScheme        = *pitchIn;
    input.rollAxis           = roll;
    input.rollScheme         = *rollIn;
    input.pedalAxis          = pedal;
    input.pedalScheme        = *pedalIn;
    input.keyboardCollective = keyboardCollective;
    input.kbCollectiveUp     = collectiveUp;
    input.kbCollectiveDn     = collectiveDn;
    input.collectiveAxis     = collectiveAxis;
    return true;
}
