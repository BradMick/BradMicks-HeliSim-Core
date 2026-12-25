/* ----------------------------------------------------------------------------
Function: damageCarried

Description:
    What the damage group carries to the next Core or machine to fly the
    aircraft: the engines' latches, limit clocks and slipping drives, the lost
    structure and each blade's state. Fatigue and the rotor lock are bound names
    (engineBound), which travel without being listed.

Parameters:
    None

Returns:
    The list [Array]
---------------------------------------------------------------------------- */
#include "functions/net/carry.h"

namespace bmkhs {

namespace {

//The tail parts, as gStress names them. In, each comes as a 1 or a 0 in this order (fn_dllSwitch)
constexpr const char* TAIL_PARTS[] = {"stabilator", "verticalFin", "tailboom"};

const Carried CARRIED[] = {
    {"bmkhs_engFuelAvail",      [](Carrier& c, Heli& h) { c.engines(h, &EngineRuntime::engFuelAvail); }},
    {"bmkhs_engFailed",         [](Carrier& c, Heli& h) { c.engines(h, &EngineRuntime::engFailed); }},
    {"bmkhs_engChips",          [](Carrier& c, Heli& h) { c.engines(h, &EngineRuntime::engChips); }},
    {"bmkhs_lowOilPsiFailure",  [](Carrier& c, Heli& h) { c.engines(h, &EngineRuntime::lowOilPsiFailure); }},
    {"bmkhs_engOilHealth",      [](Carrier& c, Heli& h) { c.engines(h, &EngineRuntime::engOilHealth); }},
    {"bmkhs_engClutchSlip",     [](Carrier& c, Heli& h) { c.engines(h, &EngineRuntime::engClutchSlip); }},
    {"bmkhs_engSlipT",          [](Carrier& c, Heli& h) { c.engines(h, &EngineRuntime::engSlipT); }},
    {"bmkhs_engSlipWait",       [](Carrier& c, Heli& h) { c.engines(h, &EngineRuntime::engSlipWait); }},
    {"bmkhs_engSlipDepth",      [](Carrier& c, Heli& h) { c.engines(h, &EngineRuntime::engSlipDepth); }},
    {"bmkhs_engStarvedSince",   [](Carrier& c, Heli& h) { c.engines(h, &EngineRuntime::engStarvedSince); }},
    {"bmkhs_engTqTimer",        [](Carrier& c, Heli& h) { c.engines(h, &EngineRuntime::engTqTimer); }},
    {"bmkhs_engLimitTimers",    [](Carrier& c, Heli& h) {
        c.open();
        for (EngineRuntime& runtime : h.engineRuntime) {
            c.open();
            for (double& left : runtime.engLimitTimers) c(left);
            c.close();
        }
        c.close();
    }},
    {"bmkhs_engFailureResult",  [](Carrier& c, Heli& h) { c(h.damage.engFailureResult); }},
    {"bmkhs_bladeState",        [](Carrier& c, Heli& h) {
        c.open();
        for (SimpleRotorRuntime& rotor : h.simpleRotorRuntime) {
            c.open();
            for (BladeState& blade : rotor.bladeState) {
                c.open();
                c(blade.failureMode);
                c(blade.trackError);
                c.close();
            }
            c.close();
        }
        c.close();
    }},
    {"bmkhs_partsLost",         [](Carrier& c, Heli& h) {
        c.open();
        if (c.out) {
            for (const std::string& part : h.partsLost) c.out->put(part.c_str());
        } else {
            h.partsLost.clear();
            for (const char* part : TAIL_PARTS) if (c.read() > 0.5) h.partsLost.push_back(part);
        }
        c.close();
    }},
};

}

std::span<const Carried> damageCarried() {
    return CARRIED;
}

}
