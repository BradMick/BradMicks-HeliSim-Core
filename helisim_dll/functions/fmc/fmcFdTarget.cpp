/* ----------------------------------------------------------------------------
Function: fmcFdTarget

Description:
    Sets a flight director target - clamped to its declared range, or wrapped
    where it wraps, and snapped to its step.

Parameters:
    heli   - The helicopter [Heli]
    target - "ralt", "alt", "altp", "ias" or "hdg" [String]
    value  - m, m/s or deg [Number]
    snap   - Snap to the step [Boolean]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/fmc/fmc.h"

#include "functions/core/core.h"

#include <cmath>

namespace bmkhs {

void fmcFdTarget(Heli& heli, std::string_view target, double value, bool snap) {
    if (!heli.fmc.flightDirector) return;
    const auto found = heli.fmc.flightDirector->targets.find(target);
    if (found == heli.fmc.flightDirector->targets.end()) return;
    const FdTarget& t = found->second;

    if (snap) value = std::round(value / t.step) * t.step;
    if (t.wraps) {
        const double span = t.max - t.min;
        value = t.min + std::fmod(std::fmod(value - t.min, span) + span, span);
    } else {
        value = std::min(std::max(value, t.min), t.max);
    }

    varSet(heli, "bmkhs_fdTgt_" + std::string(target), value);
}

}