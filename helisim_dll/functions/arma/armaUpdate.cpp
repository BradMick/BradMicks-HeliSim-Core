/* ----------------------------------------------------------------------------
Function: armaUpdate, armaNames

Description:
    armaUpdate flies one frame and answers with an array for parseSimpleArray:
      [rigid body, force, moment, rain rate, log, values]
    rigid body - [posASL, velocity, dir, up, angular velocity], world space, to
                 place the aircraft by; empty where Arma's physics has it
    force      - Model space, N s at the center of mass, and its moment, N m s,
                 right-handed. For Arma's physics
    values     - What the SQF that is left reads of Core, one to each of
                 armaNames' variables

Parameters:
    id    - The SQF's number for the aircraft [Number]
    state - fn_dllState's, the frame time first [Array]

Returns:
    The answer; empty where the state is not what this reads [String]
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/arma/arma.h"
#include "functions/arma/armaWriter.h"
#include "functions/core/core.h"

namespace bmkhs {

namespace {

template <typename Field>
void engines(Writer& w, const Heli& heli, Field field) {
    w.open();
    for (const EngineRuntime& runtime : heli.engineRuntime) w.put(field(runtime));
    w.close();
}

struct Published {
    const char* name;
    void (*write)(Writer& w, const Heli& h);
};

const Published PUBLISHED[] = {
    //State
    {"bmkhs_velModelSpace",       [](Writer& w, const Heli& h) { w.put(h.state.velModelSpace); }},
    {"bmkhs_velModelSpaceNoWind", [](Writer& w, const Heli& h) { w.put(h.state.velModelSpaceNoWind); }},
    {"bmkhs_vel2D",               [](Writer& w, const Heli& h) { w.put(h.state.vel2D); }},
    {"bmkhs_vel3D",               [](Writer& w, const Heli& h) { w.put(h.state.vel3D); }},
    {"bmkhs_gndSpeed",            [](Writer& w, const Heli& h) { w.put(h.state.gndSpeed); }},
    {"bmkhs_velClimb",            [](Writer& w, const Heli& h) { w.put(h.state.velClimb); }},
    {"bmkhs_angVelModelSpace",    [](Writer& w, const Heli& h) { w.put(h.state.angVelModelSpace); }},
    {"bmkhs_angAccModelSpace",    [](Writer& w, const Heli& h) { w.put(h.state.angAccModelSpace); }},
    {"bmkhs_loadFactor",          [](Writer& w, const Heli& h) { w.put(h.state.loadFactor); }},
    {"bmkhs_radAlt",              [](Writer& w, const Heli& h) { w.put(h.state.radAlt); }},
    {"bmkhs_aero_beta_deg",       [](Writer& w, const Heli& h) { w.put(h.state.aero_beta_deg); }},
    {"bmkhs_aero_beta_g",         [](Writer& w, const Heli& h) { w.put(h.state.aero_beta_g); }},
    {"bmkhs_rtrRpm",              [](Writer& w, const Heli& h) { w.put(h.state.rtrRpm); }},
    {"bmkhs_xmsnOutputRpm",       [](Writer& w, const Heli& h) { w.put(h.xmsnOutputRpm); }},
    {"bmkhs_rigidBodyActive",     [](Writer& w, const Heli& h) { w.put(h.rigidBody.rigidBodyActive); }},
    //The air
    {"bmkhs_barAlt",            [](Writer& w, const Heli& h) { w.put(h.environment.barAlt); }},
    {"bmkhs_fat",               [](Writer& w, const Heli& h) { w.put(h.environment.fat); }},
    {"bmkhs_pressure",          [](Writer& w, const Heli& h) { w.put(h.environment.pressure); }},
    {"bmkhs_rho",               [](Writer& w, const Heli& h) { w.put(h.environment.rho); }},
    {"bmkhs_dewPoint",          [](Writer& w, const Heli& h) { w.put(h.environment.dewPoint); }},
    {"bmkhs_rainCooling",       [](Writer& w, const Heli& h) { w.put(h.environment.rainCooling); }},
    {"bmkhs_velGustWorldSpace", [](Writer& w, const Heli& h) { w.put(h.environment.velGustWorldSpace); }},
    //The controls
    {"bmkhs_cyclicFwdAft",         [](Writer& w, const Heli& h) { w.put(h.input.cyclicFwdAft); }},
    {"bmkhs_cyclicLeftRight",      [](Writer& w, const Heli& h) { w.put(h.input.cyclicLeftRight); }},
    {"bmkhs_pedalLeftRight",       [](Writer& w, const Heli& h) { w.put(h.input.pedalLeftRight); }},
    {"bmkhs_collectiveOutput",     [](Writer& w, const Heli& h) { w.put(h.input.collectiveOutput); }},
    {"bmkhs_fltCtrlPitchOut",      [](Writer& w, const Heli& h) { w.put(h.input.fltCtrlPitchOut); }},
    {"bmkhs_fltCtrlRollOut",       [](Writer& w, const Heli& h) { w.put(h.input.fltCtrlRollOut); }},
    {"bmkhs_fltCtrlYawOut",        [](Writer& w, const Heli& h) { w.put(h.input.fltCtrlYawOut); }},
    {"bmkhs_fltCtrlCollOut",       [](Writer& w, const Heli& h) { w.put(h.input.fltCtrlCollOut); }},
    {"bmkhs_forceTrimPosPitch",    [](Writer& w, const Heli& h) { w.put(h.fmc.forceTrimPosPitch); }},
    {"bmkhs_forceTrimPosRoll",     [](Writer& w, const Heli& h) { w.put(h.fmc.forceTrimPosRoll); }},
    {"bmkhs_forceTrimPosYaw",      [](Writer& w, const Heli& h) { w.put(h.fmc.forceTrimPosYaw); }},
    {"bmkhs_forceTrimInterupted",  [](Writer& w, const Heli& h) { w.put(h.fmc.forceTrimInterupted); }},
    {"bmkhs_flightControlLockOut", [](Writer& w, const Heli& h) { w.put(h.input.flightControlLockOut); }},
    {"bmkhs_autoPedalRegime",      [](Writer& w, const Heli& h) { w.put(regimeName(h.input.autoPedalRegime)); }},
    {"bmkhs_autoPedalHdgSet",      [](Writer& w, const Heli& h) { w.put(h.input.autoPedalHdgSet); }},
    {"bmkhs_autoPedalHdg",         [](Writer& w, const Heli& h) { w.put(h.input.autoPedalHdg); }},
    {"bmkhs_autoPedalPos",         [](Writer& w, const Heli& h) { w.put(h.input.autoPedalPos); }},
    {"bmkhs_rateCommandPitchOn",   [](Writer& w, const Heli& h) { w.put(h.input.rateCommandPitch.on); }},
    {"bmkhs_rateCommandPitchRest", [](Writer& w, const Heli& h) { w.put(h.input.rateCommandPitch.rest); }},
    {"bmkhs_rateCommandPitchRef",  [](Writer& w, const Heli& h) { w.put(h.input.rateCommandPitch.ref); }},
    {"bmkhs_rateCommandPitchRate", [](Writer& w, const Heli& h) { w.put(h.input.rateCommandPitch.rate); }},
    {"bmkhs_rateCommandRollOn",    [](Writer& w, const Heli& h) { w.put(h.input.rateCommandRoll.on); }},
    {"bmkhs_rateCommandRollRest",  [](Writer& w, const Heli& h) { w.put(h.input.rateCommandRoll.rest); }},
    {"bmkhs_rateCommandRollRef",   [](Writer& w, const Heli& h) { w.put(h.input.rateCommandRoll.ref); }},
    {"bmkhs_rateCommandRollRate",  [](Writer& w, const Heli& h) { w.put(h.input.rateCommandRoll.rate); }},
    {"bmkhs_rateCommandYawOn",     [](Writer& w, const Heli& h) { w.put(h.input.rateCommandYaw.on); }},
    {"bmkhs_rateCommandYawRate",   [](Writer& w, const Heli& h) { w.put(h.input.rateCommandYaw.rate); }},
    //The engines and rotors
    {"bmkhs_engState",           [](Writer& w, const Heli& h) { engines(w, h, [](const EngineRuntime& e) { return stateName(e.engState); }); }},
    {"bmkhs_engPowerLeverState", [](Writer& w, const Heli& h) { engines(w, h, [](const EngineRuntime& e) { return leverName(e.engPowerLeverState); }); }},
    {"bmkhs_engPctNg",           [](Writer& w, const Heli& h) { engines(w, h, [](const EngineRuntime& e) { return e.engPctNg; }); }},
    {"bmkhs_engPctNp",           [](Writer& w, const Heli& h) { engines(w, h, [](const EngineRuntime& e) { return e.engPctNp; }); }},
    {"bmkhs_engPctTq",           [](Writer& w, const Heli& h) { engines(w, h, [](const EngineRuntime& e) { return e.engPctTq; }); }},
    {"bmkhs_engTgt",             [](Writer& w, const Heli& h) { engines(w, h, [](const EngineRuntime& e) { return e.engTgt; }); }},
    {"bmkhs_engOilPsi",          [](Writer& w, const Heli& h) { engines(w, h, [](const EngineRuntime& e) { return e.engOilPsi; }); }},
    {"bmkhs_engOilPsiLow",       [](Writer& w, const Heli& h) { engines(w, h, [](const EngineRuntime& e) { return e.engOilPsiLow; }); }},
    {"bmkhs_engFuelFlow",        [](Writer& w, const Heli& h) { engines(w, h, [](const EngineRuntime& e) { return e.engFuelFlow; }); }},
    {"bmkhs_engineOverspeed",    [](Writer& w, const Heli& h) { engines(w, h, [](const EngineRuntime& e) { return e.engineOverspeed; }); }},
    {"bmkhs_isSingleEng",        [](Writer& w, const Heli& h) { w.put(h.isSingleEng); }},
    {"bmkhs_rtrImbalance",       [](Writer& w, const Heli& h) {
        w.open();
        for (const SimpleRotorRuntime& runtime : h.simpleRotorRuntime) w.put(runtime.rtrImbalance);
        w.close();
    }},
};

}

std::string armaNames() {
    Writer w;
    w.open();
    for (const Published& published : PUBLISHED) w.put(published.name);
    w.close();
    return w.text;
}

std::string armaUpdate(int id, const std::vector<double>& state) {
    Heli& heli = coreHeli(id);
    if (!heli.configured || state.empty()) return "";
    if (!armaState(heli, std::vector<double>(state.begin() + 1, state.end()))) return "";
    coreUpdate(heli, state[0]);

    Writer w;
    w.text.reserve(3072);
    w.open();

    double posASL[3], velocity[3], dir[3], up[3], angularVelocity[3];
    w.open();
    if (coreRigidBody(id, posASL, velocity, dir, up, angularVelocity)) {
        for (const auto* v : {posASL, velocity, dir, up, angularVelocity}) w.put(v);
    }
    w.close();
    double force[3], moment[3];
    coreForces(id, force, moment, true);
    w.put(force);
    w.put(moment);
    w.put(weather.envRainRate);
    w.put(std::string_view(coreLog(id)));

    w.open();
    for (const Published& published : PUBLISHED) published.write(w, heli);
    w.close();

    w.close();
    return w.text;
}

}
