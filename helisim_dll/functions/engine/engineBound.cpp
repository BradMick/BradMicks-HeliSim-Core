/* ----------------------------------------------------------------------------
Function: engineBound

Description:
    The engine and damage groups' own fields that have a name (BoundVar).

Parameters:
    None

Returns:
    The list [Array]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

namespace bmkhs {

std::span<const BoundVar> engineBound() {
    static const BoundVar bound[] = {
        {"bmkhs_engFirstFrame", true,
            [](const Heli& h) { return VarValue(h.engFirstFrame); }, [](Heli& h, const VarValue& v) { h.engFirstFrame = varAsTrue(v); }},
        {"bmkhs_shiftLocked", false,
            [](const Heli& h) { return VarValue(h.damage.shiftLocked); }, [](Heli& h, const VarValue& v) { h.damage.shiftLocked = varAsTrue(v); }},
        {"bmkhs_rtrLockDmg", 0.0,
            [](const Heli& h) { return VarValue(h.damage.rtrLockDmg); }, [](Heli& h, const VarValue& v) { h.damage.rtrLockDmg = varAsNumber(v); }},
        {"bmkhs_isSingleEng", false,
            [](const Heli& h) { return VarValue(h.isSingleEng); }, [](Heli& h, const VarValue& v) { h.isSingleEng = varAsTrue(v); }},
        {"bmkhs_gFatigue", false,
            [](const Heli& h) { return VarValue(h.damage.gFatigue); }, [](Heli& h, const VarValue& v) { h.damage.gFatigue = varAsNumber(v); }},
        //As many as are declared: nobody writes it
        {"bmkhs_numEngines", false,
            [](const Heli& h) { return VarValue(static_cast<double>(h.engines.size())); }, [](Heli&, const VarValue&) {}},
    };
    return bound;
}

}
