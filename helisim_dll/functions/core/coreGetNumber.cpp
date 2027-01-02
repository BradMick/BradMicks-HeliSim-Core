/* ----------------------------------------------------------------------------
Function: coreGetNumber

Description:
    A value Core publishes, by its published name - what a pack reads in Arma
    with getVariable, in the same units and senses (AIRCRAFT_GUIDE). Names
    match without regard to case. An array's element is by index; a single
    value's index is 0. Each name is one line of the table below.

Parameters:
    heli  - The caller's number for the aircraft [Number]
    name  - The published name, bmkhs_... [String]
    index - The element, for an array; 0 otherwise [Number]

Returns:
    The value; 0 for a name Core does not publish here, logged once, or an
    index out of range [Number]
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/config/config.h"
#include "functions/core/core.h"

#include <algorithm>
#include <string>

namespace bmkhs {

namespace {

//A value, or false when the index is out of range
using Reader = bool (*)(const Heli& heli, int index, double& value);

struct Published {
    const char* name;
    Reader read;
};

bool single(int index, double source, double& value) {
    if (index != 0) return false;
    value = source;
    return true;
}

bool perEngine(const Heli& heli, int index, double EngineRuntime::*field, double& value) {
    if (index < 0 || index >= static_cast<int>(heli.engineRuntime.size())) return false;
    value = heli.engineRuntime[index].*field;
    return true;
}

const Published PUBLISHED[] = {
    //Nr, 1.0 = 100%
    {"bmkhs_rtrRpm", [](const Heli& h, int i, double& v) { return single(i, h.state.rtrRpm, v); }},
    //Each rotor's first blade, deg clockwise from above
    {"bmkhs_rtrAzimuth", [](const Heli& h, int i, double& v) {
        if (i < 0 || i >= static_cast<int>(h.rotorRuntime.size())) return false;
        v = h.rotorRuntime[i].rtrAzimuth;
        return true;
    }},
    //What the rotors get: pitch + forward, roll + left, yaw + right pedal, each -1..1; collective 0..1
    {"bmkhs_fltCtrlPitchOut", [](const Heli& h, int i, double& v) { return single(i, h.input.fltCtrlPitchOut, v); }},
    {"bmkhs_fltCtrlRollOut",  [](const Heli& h, int i, double& v) { return single(i, h.input.fltCtrlRollOut, v); }},
    //The cyclic going to the rotor, {pitch, roll}, from where it is rigged neutral: a rotor head's
    {"bmkhs_cyclicShown", [](const Heli& h, int i, double& v) {
        if (i < 0 || i > 1) return false;
        v = inputFromNeutral((i == 0) ? h.input.fltCtrlPitchOut : h.input.fltCtrlRollOut, h.cyclicNeutral[i]);
        return true;
    }},
    {"bmkhs_fltCtrlYawOut",   [](const Heli& h, int i, double& v) { return single(i, h.input.fltCtrlYawOut, v); }},
    {"bmkhs_fltCtrlCollOut",  [](const Heli& h, int i, double& v) { return single(i, h.input.fltCtrlCollOut, v); }},
    //Each engine's Ng and Np, 1.0 = 100%; torque, 1.0 = 100% (refTq); TGT, deg C
    {"bmkhs_engPctNg", [](const Heli& h, int i, double& v) { return perEngine(h, i, &EngineRuntime::engPctNg, v); }},
    {"bmkhs_engPctNp", [](const Heli& h, int i, double& v) { return perEngine(h, i, &EngineRuntime::engPctNp, v); }},
    {"bmkhs_engPctTq", [](const Heli& h, int i, double& v) { return perEngine(h, i, &EngineRuntime::engPctTq, v); }},
    {"bmkhs_engTgt",   [](const Heli& h, int i, double& v) { return perEngine(h, i, &EngineRuntime::engTgt, v); }},
    //The trim ball: lateral g, + = acceleration right, so the ball hangs left
    {"bmkhs_aero_beta_g", [](const Heli& h, int i, double& v) { return single(i, h.state.aero_beta_g, v); }},
    //The buses, 1 while on
    {"bmkhs_flightLog", [](const Heli&, int i, double& v) { return single(i, coreSettings().flightLog ? 1.0 : 0.0, v); }},
    {"bmkhs_altHoldActive", [](const Heli& h, int i, double& v) { return single(i, h.fmc.altHoldActive ? 1.0 : 0.0, v); }},
    {"bmkhs_attHoldActive", [](const Heli& h, int i, double& v) { return single(i, h.fmc.attHoldActive ? 1.0 : 0.0, v); }},
    //As AttSubMode numbers them
    {"bmkhs_attHoldSubMode", [](const Heli& h, int i, double& v) { return single(i, static_cast<double>(h.fmc.attHoldSubMode), v); }},
    {"bmkhs_hdgHoldActive", [](const Heli& h, int i, double& v) { return single(i, h.fmc.hdgHoldActive ? 1.0 : 0.0, v); }},
    {"bmkhs_dcBusOn", [](const Heli& h, int i, double& v) { return single(i, h.systems.dcBusOn ? 1.0 : 0.0, v); }},
    {"bmkhs_acBusOn", [](const Heli& h, int i, double& v) { return single(i, h.systems.acBusOn ? 1.0 : 0.0, v); }},
};

}

}

double coreGetNumber(int heli, const char* name, int index) {
    using namespace bmkhs;
    Heli& helicopter = coreHeli(heli);
    const std::string asked = name ? name : "";

    for (const Published& published : PUBLISHED) {
        if (!configSameName(published.name, asked)) continue;
        double value = 0.0;
        return published.read(helicopter, index, value) ? value : 0.0;
    }

    std::vector<std::string>& unknown = helicopter.unknownNames;
    if (std::find(unknown.begin(), unknown.end(), asked) == unknown.end()) {
        unknown.push_back(asked);
        diagLog(helicopter, "[BMKHS] coreGetNumber: " + asked + " is not a value Core publishes here. It reads 0.");
    }
    return 0.0;
}
