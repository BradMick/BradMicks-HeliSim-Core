/* ----------------------------------------------------------------------------
Function: coreSetSetting

Description:
    Sets one of Core's settings, by the name Arma's has (fn_eventPreInit).
    Names match without regard to case. Each name is one line of the table
    below. Settings are the player's: they hold for every aircraft, and from
    one start to the next.

Parameters:
    heli  - The caller's number for the aircraft, whose log takes a name Core
            does not have [Number]
    name  - The setting's name, bmkhs_... [String]
    value - 1 on, 0 off [Number]

Returns:
    Nothing. A name Core does not set here is logged once
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/config/config.h"
#include "functions/core/core.h"

#include <algorithm>
#include <string>

namespace bmkhs {

namespace {

struct Switch {
    const char* name;
    bool Settings::*field;
};

const Switch SWITCHES[] = {
    {"bmkhs_cyclicCenterTrimMode", &Settings::cyclicCenterTrimMode},
    {"bmkhs_pedalCenterTrimMode",  &Settings::pedalCenterTrimMode},
    {"bmkhs_proportionalCollective", &Settings::proportionalCollective},
};

}

}

void coreSetSetting(int heli, const char* name, double value) {
    using namespace bmkhs;
    const std::string asked = name ? name : "";

    for (const Switch& setting : SWITCHES) {
        if (!configSameName(setting.name, asked)) continue;
        coreSettings().*setting.field = value > 0.5;
        return;
    }

    Heli& helicopter = coreHeli(heli);
    std::vector<std::string>& unknown = helicopter.unknownNames;
    if (std::find(unknown.begin(), unknown.end(), asked) == unknown.end()) {
        unknown.push_back(asked);
        diagLog(helicopter, "[BMKHS] coreSetSetting: " + asked + " is not a setting Core takes here. It is not set.");
    }
}
