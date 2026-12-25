/* ----------------------------------------------------------------------------
Function: systemsBound

Description:
    The systems' variables that are Core's own fields, by the names a pack
    uses.

Parameters:
    None

Returns:
    The list [Array]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

namespace bmkhs {

std::span<const BoundVar> systemsBound() {
    static const BoundVar bound[] = {
        {"bmkhs_battBusOn", true, [](const Heli& h) -> VarValue { return h.systems.battBusOn; },
            [](Heli& h, const VarValue& v) { h.systems.battBusOn = varAsTrue(v); }},
        {"bmkhs_acBusOn", true, [](const Heli& h) -> VarValue { return h.systems.acBusOn; },
            [](Heli& h, const VarValue& v) { h.systems.acBusOn = varAsTrue(v); }},
        {"bmkhs_dcBusOn", true, [](const Heli& h) -> VarValue { return h.systems.dcBusOn; },
            [](Heli& h, const VarValue& v) { h.systems.dcBusOn = varAsTrue(v); }},
        {"bmkhs_apuOn", true, [](const Heli& h) -> VarValue { return h.systems.apuOn; },
            [](Heli& h, const VarValue& v) { h.systems.apuOn = varAsTrue(v); }},
        {"bmkhs_pneuAvail", true, [](const Heli& h) -> VarValue { return h.systems.pneuAvail; },
            [](Heli& h, const VarValue& v) { h.systems.pneuAvail = varAsTrue(v); }},
        {"bmkhs_priHydPsi", true, [](const Heli& h) -> VarValue { return h.systems.priHydPsi; },
            [](Heli& h, const VarValue& v) { h.systems.priHydPsi = varAsNumber(v); }},
        {"bmkhs_utilHydPsi", true, [](const Heli& h) -> VarValue { return h.systems.utilHydPsi; },
            [](Heli& h, const VarValue& v) { h.systems.utilHydPsi = varAsNumber(v); }},
        {"bmkhs_engBleedAvail", true, [](const Heli& h) -> VarValue { return h.systems.engBleedAvail; },
            [](Heli& h, const VarValue& v) { h.systems.engBleedAvail = varAsTrue(v); }},
        {"bmkhs_rtrBrkStartLatch", true, [](const Heli& h) -> VarValue { return h.systems.rtrBrkStartLatch ? 1.0 : 0.0; },
            [](Heli& h, const VarValue& v) { h.systems.rtrBrkStartLatch = varAsTrue(v); }},
        {"bmkhs_fltCtrlsSupplied", true, [](const Heli& h) -> VarValue { return h.fltCtrlsSupplied; },
            [](Heli& h, const VarValue& v) { h.fltCtrlsSupplied = varAsTrue(v); }},
        {"bmkhs_tailRtrSupplied", true, [](const Heli& h) -> VarValue { return h.tailRtrSupplied; },
            [](Heli& h, const VarValue& v) { h.tailRtrSupplied = varAsTrue(v); }},
        {"bmkhs_tailRtrDriven", true, [](const Heli& h) -> VarValue { return h.tailRtrDriven; },
            [](Heli& h, const VarValue& v) { h.tailRtrDriven = varAsTrue(v); }},
        {"bmkhs_rotorBrakeVal", true, [](const Heli& h) -> VarValue { return h.rotorBrakeVal; },
            [](Heli& h, const VarValue& v) { h.rotorBrakeVal = varAsNumber(v); }},
    };
    return bound;
}

}
