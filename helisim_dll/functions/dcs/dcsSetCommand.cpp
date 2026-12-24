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

namespace bmkhs {

namespace {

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

    switch (static_cast<DcsCommand>(command)) {
        //Flight control actions, by Core's action names
        case DcsCommand::forceTrim:
            inputControlHandle(heli, "bmkhs_forceTrim", pressed);
            break;
        case DcsCommand::forceTrimPanic:
            inputControlHandle(heli, "bmkhs_forceTrimPanic", pressed);
            break;
        case DcsCommand::stickyInterrupt:
            inputControlHandle(heli, "bmkhs_stickyInterrupt", pressed);
            break;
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
