/* ----------------------------------------------------------------------------
Function: dcsSetCommand

Description:
    ed_fm_set_command: a bind, passed to Core's own handler for it by the name
    Core's CfgUserActions gives it in Arma. An axis goes to inputAnalogHandler,
    as its two ways, and a control key to inputNonAnalogHandler. Which of them
    has the control is Core's to decide (inputScheme), not this entry's. The
    flight control actions go to inputControlHandle, Engines Start and Stop are
    the player's engine switch, Arma's engineOn, and Flight Log switches Core's
    Enable Flight Log setting.

    Core takes no bind until it is up, on a start's first frame. What DCS gives
    of the controls before that is kept, and given to it then (dcsSimulate).

Parameters:
    heli    - The helicopter [Heli]
    command - The command, as DcsCommand numbers it [Number]
    value   - An axis -1..1; a key 1 pressed, 0 released [Number]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/core/core.h"
#include "functions/dcs/dcs.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace bmkhs {

namespace {

//Core's flight control actions, by the names its CfgUserActions gives them in Arma: every one there, so an aircraft has the same controls in both
constexpr std::pair<DcsCommand, const char*> DCS_ACTIONS[] = {
    {DcsCommand::forceTrim,       "bmkhs_forceTrim"},
    {DcsCommand::forceTrimPanic,  "bmkhs_forceTrimPanic"},
    {DcsCommand::stickyInterrupt, "bmkhs_stickyInterrupt"},
    {DcsCommand::holdAltitude,    "bmkhs_holdModeAltitude"},
    {DcsCommand::holdAttitude,    "bmkhs_holdModeAttitude"},
    {DcsCommand::holdsOff,        "bmkhs_holdModesOff"},
    {DcsCommand::beepTrimForward, "bmkhs_beepTrimForward"},
    {DcsCommand::beepTrimBack,    "bmkhs_beepTrimBackward"},
    {DcsCommand::beepTrimLeft,    "bmkhs_beepTrimLeft"},
    {DcsCommand::beepTrimRight,   "bmkhs_beepTrimRight"},
    {DcsCommand::altBeepUp,       "bmkhs_altBeepUp"},
    {DcsCommand::altBeepDown,     "bmkhs_altBeepDn"},
    {DcsCommand::parkingBrake,    "bmkhs_parkingBrake"},
    {DcsCommand::tailWheelLock,   "bmkhs_tailWheelLock"},
    {DcsCommand::fdRalt,          "bmkhs_fdRalt"},
    {DcsCommand::fdAlt,           "bmkhs_fdAlt"},
    {DcsCommand::fdAltp,          "bmkhs_fdAltp"},
    {DcsCommand::fdIas,           "bmkhs_fdIas"},
    {DcsCommand::fdHdg,           "bmkhs_fdHdg"},
    {DcsCommand::fdNav,           "bmkhs_fdNav"},
    {DcsCommand::fdHvr,           "bmkhs_fdHvr"},
    {DcsCommand::fdRaltUp,        "bmkhs_fdRaltUp"},
    {DcsCommand::fdRaltDown,      "bmkhs_fdRaltDn"},
    {DcsCommand::fdRaltSync,      "bmkhs_fdRaltSync"},
    {DcsCommand::fdAltUp,         "bmkhs_fdAltUp"},
    {DcsCommand::fdAltDown,       "bmkhs_fdAltDn"},
    {DcsCommand::fdAltSync,       "bmkhs_fdAltSync"},
    {DcsCommand::fdAltpUp,        "bmkhs_fdAltpUp"},
    {DcsCommand::fdAltpDown,      "bmkhs_fdAltpDn"},
    {DcsCommand::fdAltpSync,      "bmkhs_fdAltpSync"},
    {DcsCommand::fdIasUp,         "bmkhs_fdIasUp"},
    {DcsCommand::fdIasDown,       "bmkhs_fdIasDn"},
    {DcsCommand::fdIasSync,       "bmkhs_fdIasSync"},
    {DcsCommand::fdHdgUp,         "bmkhs_fdHdgUp"},
    {DcsCommand::fdHdgDown,       "bmkhs_fdHdgDn"},
    {DcsCommand::fdHdgSync,       "bmkhs_fdHdgSync"},
};

//An axis's two ways, each Core's own bind: `plus` takes the axis's + side, `minus` its - side
void axis(Heli& heli, const char* plus, const char* minus, double value) {
    inputAnalogHandler(heli, plus, std::max(value, 0.0));
    inputAnalogHandler(heli, minus, std::max(-value, 0.0));
}

//The controls. Any other command is ignored
void control(Heli& heli, DcsCommand command, double value) {
    const bool pressed = value > 0.5;
    switch (command) {
        //Axes, in DCS's senses
        case DcsCommand::axisPitch:      axis(heli, "bmkhs_hotasGamepadPitchBackward", "bmkhs_hotasGamepadPitchForward", value); break;
        case DcsCommand::axisRoll:       axis(heli, "bmkhs_hotasGamepadRollRight", "bmkhs_hotasGamepadRollLeft", value); break;
        case DcsCommand::axisRudder:     axis(heli, "bmkhs_hotasPedalRight", "bmkhs_hotasPedalLeft", value); break;
        case DcsCommand::axisCollective: axis(heli, "bmkhs_collectiveDn", "bmkhs_collectiveUp", value); break;
        //The flight director's targets, 0..1 across their range
        case DcsCommand::fdRaltTarget:   inputAnalogHandler(heli, "bmkhs_fdRaltTarget", 0.5 * (value + 1.0)); break;
        case DcsCommand::fdAltTarget:    inputAnalogHandler(heli, "bmkhs_fdAltTarget", 0.5 * (value + 1.0)); break;
        case DcsCommand::fdAltpTarget:   inputAnalogHandler(heli, "bmkhs_fdAltpTarget", 0.5 * (value + 1.0)); break;
        case DcsCommand::fdIasTarget:    inputAnalogHandler(heli, "bmkhs_fdIasTarget", 0.5 * (value + 1.0)); break;
        case DcsCommand::fdHdgTarget:    inputAnalogHandler(heli, "bmkhs_fdHdgTarget", 0.5 * (value + 1.0)); break;
        //Keys
        case DcsCommand::cyclicForward:  inputNonAnalogHandler(heli, "bmkhs_kbPitchForward", pressed); break;
        case DcsCommand::cyclicBackward: inputNonAnalogHandler(heli, "bmkhs_kbPitchBackward", pressed); break;
        case DcsCommand::cyclicLeft:     inputNonAnalogHandler(heli, "bmkhs_kbRollLeft", pressed); break;
        case DcsCommand::cyclicRight:    inputNonAnalogHandler(heli, "bmkhs_kbRollRight", pressed); break;
        case DcsCommand::pedalLeft:      inputNonAnalogHandler(heli, "bmkhs_kbGamepadPedalLeft", pressed); break;
        case DcsCommand::pedalRight:     inputNonAnalogHandler(heli, "bmkhs_kbGamepadPedalRight", pressed); break;
        case DcsCommand::collectiveUp:   inputNonAnalogHandler(heli, "bmkhs_kbCollectiveUp", pressed); break;
        case DcsCommand::collectiveDown: inputNonAnalogHandler(heli, "bmkhs_kbCollectiveDn", pressed); break;
        default: break;
    }
}

}

void dcsSetCommand(Heli& heli, int command, double value) {
    if (!std::isfinite(value)) return;

    Dcs& dcs           = dcsEntry();
    const bool pressed = value > 0.5;

    for (const auto& [action, name] : DCS_ACTIONS) {
        if (static_cast<int>(action) != command) continue;
        inputControlHandle(heli, name, pressed);
        return;
    }

    switch (static_cast<DcsCommand>(command)) {
        //The engine switch
        case DcsCommand::enginesStart:
            if (pressed) dcs.engineOn = true;
            break;
        case DcsCommand::enginesStop:
            if (pressed) dcs.engineOn = false;
            break;
        //Core's Enable Flight Log setting, a press each way
        case DcsCommand::flightLog:
            if (pressed) {
                Settings& settings = coreSettings();
                settings.flightLog = !settings.flightLog;
            }
            break;
        default:
            if (dcs.startPending) dcs.pending.push_back({command, value});
            else control(heli, static_cast<DcsCommand>(command), value);
            break;
    }
}

}

void dcsSetCommand(int command, float value) {
    bmkhs::dcsSetCommand(bmkhs::coreHeli(bmkhs::DCS_HELI), command, value);
}
