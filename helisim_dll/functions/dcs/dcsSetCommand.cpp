/* ----------------------------------------------------------------------------
Function: dcsSetCommand

Description:
    ed_fm_set_command: a bind, as Core's own handlers take one in Arma
    (inputAnalogHandler, inputNonAnalogHandler, inputControlHandle). Moving an
    axis gives the HOTAS its axis, and a key gives it to the keys - the last
    used has it. The flight control actions go to inputControlHandle,
    Engines Start and Stop are the player's engine switch, Arma's engineOn,
    and Flight Log switches Core's Enable Flight Log setting.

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

#include <cmath>

namespace bmkhs {

void dcsSetCommand(Heli& heli, int command, double value) {
    if (!std::isfinite(value)) return;

    Dcs& dcs          = dcsEntry();
    DcsBinds& binds   = dcs.binds;
    const bool pressed = value > 0.5;
    const double key   = pressed ? 1.0 : 0.0;

    switch (static_cast<DcsCommand>(command)) {
        //Axes, into Core's senses. A move gives the axis to the HOTAS.
        case DcsCommand::axisPitch:
            if (-value != binds.hotasPitch) binds.pitchScheme = CyclicScheme::hotasGamepad;
            binds.hotasPitch = -value;
            break;
        case DcsCommand::axisRoll:
            if (-value != binds.hotasRoll) binds.rollScheme = CyclicScheme::hotasGamepad;
            binds.hotasRoll = -value;
            break;
        case DcsCommand::axisRudder:
            if (value != binds.hotasPedal) binds.pedalScheme = PedalScheme::hotas;
            binds.hotasPedal = value;
            break;
        case DcsCommand::axisCollective: {
            const double lever = (1.0 - value) / 2.0;
            if (lever != binds.hotasCollective) binds.keyboardCollective = false;
            binds.hotasCollective = lever;
            break;
        }
        //Keys. Pressed or released, the axis is the keys'.
        case DcsCommand::cyclicForward:
            binds.kbCyclicForward = key;
            binds.pitchScheme     = CyclicScheme::kb;
            break;
        case DcsCommand::cyclicBackward:
            binds.kbCyclicBackward = key;
            binds.pitchScheme      = CyclicScheme::kb;
            break;
        case DcsCommand::cyclicLeft:
            binds.kbCyclicLeft = key;
            binds.rollScheme   = CyclicScheme::kb;
            break;
        case DcsCommand::cyclicRight:
            binds.kbCyclicRight = key;
            binds.rollScheme    = CyclicScheme::kb;
            break;
        case DcsCommand::pedalLeft:
            binds.kbPedalLeft = key;
            binds.pedalScheme = PedalScheme::kbGamepad;
            break;
        case DcsCommand::pedalRight:
            binds.kbPedalRight = key;
            binds.pedalScheme  = PedalScheme::kbGamepad;
            break;
        case DcsCommand::collectiveUp:
            binds.kbCollectiveUp     = pressed;
            binds.keyboardCollective = true;
            break;
        case DcsCommand::collectiveDown:
            binds.kbCollectiveDn     = pressed;
            binds.keyboardCollective = true;
            break;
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
                diagLog(heli, settings.flightLog ? "[BMKHS] Flight log on" : "[BMKHS] Flight log off");
            }
            break;
        default:
            break;
    }
}

}

void dcsSetCommand(int command, float value) {
    bmkhs::dcsSetCommand(bmkhs::coreHeli(bmkhs::DCS_HELI), command, value);
}
