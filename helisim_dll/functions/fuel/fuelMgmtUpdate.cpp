/* ----------------------------------------------------------------------------
Function: fuelMgmtUpdate

Description:
    Updates fuel management state: the CHECK sub-mode's burn calculations.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "functions/core/core.hpp"
#include "functions/fuel/fuel.hpp"

namespace bmkhs {

void fuelMgmtUpdate(Heli& heli) {
    if (!varTrue(heli, "bmkhs_checkRunning")) return;
    const double startTime = varNumber(heli, "bmkhs_checkStartTime");
    if (startTime <= 0.0) return;

    const Mission& mission     = coreMission();
    const double totalFuelMass = varNumber(heli, "bmkhs_totFuelMass");
    const double elapsed       = mission.missionTime - startTime;
    const double burnedKg      = varNumber(heli, "bmkhs_checkStartFuel", totalFuelMass) - totalFuelMass;
    const double targetSec     = std::max(varNumber(heli, "bmkhs_checkMinutes", 15.0), 0.0) * 60;
    if (targetSec <= 0.0 || elapsed < targetSec) return;

    //Average burn rate over the check, lb/hr
    const double burnRate     = (burnedKg * KG_TO_LBS) / (targetSec / 3600);
    const double burnoutHours = (burnRate > 0.0) ? (totalFuelMass * KG_TO_LBS) / burnRate : 0.0;
    const auto zulu = [](double hours) {
        const double day = std::fmod(hours, static_cast<double>(FUEL_HOURS_PER_DAY));
        const double h   = std::floor(day);
        char text[32];
        std::snprintf(text, sizeof(text), "%d:%02dL", static_cast<int>(h), static_cast<int>(std::floor((day - h) * 60)));
        return std::string(text);
    };

    varSet(heli, "bmkhs_checkRunning", false);
    varSet(heli, "bmkhs_checkDone", true);
    //Core reports the check finished; whether that warrants an advisory depends on what the crew is looking at.
    if (!varTrue(heli, "bmkhs_checkActivePlt") && !varTrue(heli, "bmkhs_checkActiveCpg")) varSet(heli, "bmkhs_checkPendingAdvisory", true);
    utilNotify(heli, "fuelCheckComplete");
    varSet(heli, "bmkhs_checkBurnRate", burnRate);
    varSet(heli, "bmkhs_checkBurnoutZulu", zulu(mission.dayTime + burnoutHours));
    varSet(heli, "bmkhs_checkVfrZulu", zulu(mission.dayTime + burnoutHours - FUEL_CHECK_VFR_RESERVE_HR));
    varSet(heli, "bmkhs_checkIfrZulu", zulu(mission.dayTime + burnoutHours - FUEL_CHECK_IFR_RESERVE_HR));
}

}
