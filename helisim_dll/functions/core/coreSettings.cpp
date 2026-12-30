/* ----------------------------------------------------------------------------
Function: coreSettings

Description:
    Core's settings, started at the defaults fn_eventPreInit gives them.

Parameters:
    None

Returns:
    The settings
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include "functions/core/core.hpp"

namespace bmkhs {

Settings& coreSettings() {
    static Settings settings{
        .helisimEnvironment = EUROPE_SUMMER,
        .rotorModel = 0,
        .liftDifferential = true,
        .windDisabled = false,
        .cyclicCenterTrimMode = false,
        .pedalCenterTrimMode = false,
        .springlessCyclic = false,
        .springlessPedals = false,
        .keyboardStickyPitch = false,
        .keyboardStickyRoll = false,
        .keyboardGamepadStickyYaw = false,
        .autoPedal = true,
        .proportionalCollective = true,
        .mouseSense = 1.0,
        .flightLog = false
    };
    return settings;
}

}
