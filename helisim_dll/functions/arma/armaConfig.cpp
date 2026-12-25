/* ----------------------------------------------------------------------------
Function: armaConfig, armaSettings

Description:
    armaConfig starts an aircraft: its declarations, which fn_dllConfigText writes
    out of the game's config as a pack writes them, and the state it stands in.
    armaSettings takes Core's settings, in fn_dllUpdate's order.

Parameters:
    id             - The SQF's number for the aircraft [Number]
    state          - fn_dllState's [Array]
    boundingCenter - The model's [Array]
    sunrise,sunset - Hours; negative for none [Number]
    declarations   - class BMKHS_HeliSim [String]
    settings       - Core's settings [Array]

Returns:
    Empty, or what is wrong [String]
---------------------------------------------------------------------------- */
#include "functions/arma/arma.h"
#include "functions/config/config.h"
#include "functions/core/core.h"

#include "functions/core/core.hpp"

namespace bmkhs {

std::string armaConfig(int id, const std::vector<double>& state, const std::vector<double>& boundingCenter,
    double sunrise, double sunset, const std::string& declarations) {
    Config file;
    std::string error;
    if (!configParse(declarations, {}, file, error)) return "The declarations cannot be read: " + error;
    const Config* declared = configClass(file, "BMKHS_HeliSim");
    if (!declared || boundingCenter.size() != 3) return "The aircraft declares no class BMKHS_HeliSim.";

    Heli& heli = coreHeli(id);
    heli       = Heli{};
    heli.frame.armaBoundingCenter = Vec3{boundingCenter[0], boundingCenter[1], boundingCenter[2]};
    if (!armaState(heli, state)) return "The state is not what this DLL reads.";

    Mission& mission = coreMission();
    mission.sunrise  = sunrise;
    mission.sunset   = sunset;
    //Arma keeps the DLL loaded into the next mission: the last one's weather is not its
    if (mission.missionTime < weather.envWeatherT) weather = Weather{.envWeatherT = -ENV_WEATHER_PERIOD};

    coreInit(heli);
    coreConfig(heli, *declared);
    return "";
}

std::string armaSettings(const std::vector<double>& settings) {
    if (settings.size() != 11) return "The settings are not what this DLL reads.";
    Settings& core = coreSettings();
    core.helisimEnvironment       = static_cast<int>(settings[0]);
    core.windDisabled             = settings[1] > 0.5;
    core.cyclicCenterTrimMode     = settings[2] > 0.5;
    core.pedalCenterTrimMode      = settings[3] > 0.5;
    core.springlessCyclic         = settings[4] > 0.5;
    core.springlessPedals         = settings[5] > 0.5;
    core.keyboardStickyPitch      = settings[6] > 0.5;
    core.keyboardStickyRoll       = settings[7] > 0.5;
    core.keyboardGamepadStickyYaw = settings[8] > 0.5;
    core.autoPedal                = settings[9] > 0.5;
    core.mouseSense               = settings[10];
    return "";
}

}
