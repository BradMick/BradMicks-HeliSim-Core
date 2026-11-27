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
    static Settings settings{.helisimEnvironment = EUROPE_SUMMER, .windDisabled = false};
    return settings;
}

}
