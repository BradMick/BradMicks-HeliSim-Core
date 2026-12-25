/* ----------------------------------------------------------------------------
Function: armaCarryNames, armaCarryOut, armaCarryIn

Description:
    What an aircraft carries from one Core to the other when the player switches
    between the SQF and this DLL in flight: the engines' and rotors' running state,
    the controls, the trims and every loop's memory, so nothing starts afresh.

    CARRIED is the one list, read and written alike. Each entry is the SQF's variable
    and where it is here. Out, the engines' states are the SQF's words; in, their
    place in the enum (fn_dllSwitch).

Parameters:
    id    - The SQF's number for the aircraft [Number]
    state - In: every variable's numbers in armaCarryNames' order, then every
            loop's [Array]

Returns:
    armaCarryNames - The variables [String]
    armaCarryOut   - [values, loops] for parseSimpleArray [String]
    armaCarryIn    - Empty, or what is wrong [String]
---------------------------------------------------------------------------- */
#include "functions/arma/arma.h"
#include "functions/arma/armaWriter.h"
#include "functions/core/core.h"

#include <optional>

namespace bmkhs {

namespace {

//Goes through the list one way or the other: writes each value, or reads it
struct Carrier {
    Writer* out = nullptr;
    const std::vector<double>* in = nullptr;
    std::size_t at = 0;

    double read() { return at < in->size() ? (*in)[at++] : (++at, 0.0); }
    void open()  { if (out) out->open(); }
    void close() { if (out) out->close(); }

    void operator()(double& v) { if (out) out->put(v); else v = read(); }
    void operator()(bool& v)   { if (out) out->put(v); else v = read() > 0.5; }
    void operator()(Vec3& v) {
        if (out) out->put(v);
        else { v.x = read(); v.y = read(); v.z = read(); }
    }
    //A map position: in, its whole meters and the rest, as armaState has one
    void position(Vec3& v) {
        if (out) { out->put(v); return; }
        Vec3 whole;
        Vec3 rest;
        (*this)(whole);
        (*this)(rest);
        v = whole + rest;
    }
    void operator()(EngState& v)           { if (out) out->put(stateName(v));  else v = static_cast<EngState>(static_cast<int>(read())); }
    void operator()(EngPowerLeverState& v) { if (out) out->put(leverName(v));  else v = static_cast<EngPowerLeverState>(static_cast<int>(read())); }
    void operator()(AutoPedalRegime& v)    { if (out) out->put(regimeName(v)); else v = static_cast<AutoPedalRegime>(static_cast<int>(read())); }
    void operator()(std::optional<double>& v) {
        bool known   = v.has_value();
        double value = v.value_or(0.0);
        (*this)(known);
        (*this)(value);
        if (in) v = known ? std::optional<double>(value) : std::nullopt;
    }
    void operator()(Pid& pid) {
        open();
        (*this)(pid.integral);
        (*this)(pid.prevError);
        (*this)(pid.derivFilt);
        close();
    }
    template <typename T>
    void engines(Heli& h, T EngineRuntime::*field) {
        open();
        for (EngineRuntime& runtime : h.engineRuntime) (*this)(runtime.*field);
        close();
    }
    template <typename T>
    void rotors(Heli& h, T SimpleRotorRuntime::*field) {
        open();
        for (SimpleRotorRuntime& runtime : h.simpleRotorRuntime) (*this)(runtime.*field);
        close();
    }
};

struct Carried {
    const char* name;
    void (*carry)(Carrier& c, Heli& h);
};

const Carried CARRIED[] = {
    //The engines
    {"bmkhs_engState",           [](Carrier& c, Heli& h) { c.engines(h, &EngineRuntime::engState); }},
    {"bmkhs_engPowerLeverState", [](Carrier& c, Heli& h) { c.engines(h, &EngineRuntime::engPowerLeverState); }},
    {"bmkhs_engPrevLever",       [](Carrier& c, Heli& h) { c.engines(h, &EngineRuntime::engPrevLever); }},
    {"bmkhs_engineOverspeed",    [](Carrier& c, Heli& h) { c.engines(h, &EngineRuntime::engineOverspeed); }},
    {"bmkhs_engOilPsiLow",       [](Carrier& c, Heli& h) { c.engines(h, &EngineRuntime::engOilPsiLow); }},
    {"bmkhs_engIdleSince",       [](Carrier& c, Heli& h) { c.engines(h, &EngineRuntime::engIdleSince); }},
    {"bmkhs_engFuelFlow",        [](Carrier& c, Heli& h) { c.engines(h, &EngineRuntime::engFuelFlow); }},
    {"bmkhs_engPctNg",           [](Carrier& c, Heli& h) { c.engines(h, &EngineRuntime::engPctNg); }},
    {"bmkhs_engNp",              [](Carrier& c, Heli& h) { c.engines(h, &EngineRuntime::engNp); }},
    {"bmkhs_engPctNp",           [](Carrier& c, Heli& h) { c.engines(h, &EngineRuntime::engPctNp); }},
    {"bmkhs_engClutch",          [](Carrier& c, Heli& h) { c.engines(h, &EngineRuntime::engClutch); }},
    {"bmkhs_engFreewheelGrip",   [](Carrier& c, Heli& h) { c.engines(h, &EngineRuntime::engFreewheelGrip); }},
    {"bmkhs_engPctTq",           [](Carrier& c, Heli& h) { c.engines(h, &EngineRuntime::engPctTq); }},
    {"bmkhs_engTgt",             [](Carrier& c, Heli& h) { c.engines(h, &EngineRuntime::engTgt); }},
    {"bmkhs_engOilPsi",          [](Carrier& c, Heli& h) { c.engines(h, &EngineRuntime::engOilPsi); }},
    {"bmkhs_engOutputTq",        [](Carrier& c, Heli& h) { c.engines(h, &EngineRuntime::engOutputTq); }},
    {"bmkhs_engResidualHeat",    [](Carrier& c, Heli& h) { c.engines(h, &EngineRuntime::engResidualHeat); }},
    {"bmkhs_engLeverSched",      [](Carrier& c, Heli& h) { c.engines(h, &EngineRuntime::engLeverSched); }},
    {"bmkhs_engNpRef",           [](Carrier& c, Heli& h) { c.engines(h, &EngineRuntime::engNpRef); }},
    {"bmkhs_engLimFuel",         [](Carrier& c, Heli& h) { c.engines(h, &EngineRuntime::engLimFuel); }},
    {"bmkhs_engNgPrev",          [](Carrier& c, Heli& h) { c.engines(h, &EngineRuntime::engNgPrev); }},
    {"bmkhs_engNgRate",          [](Carrier& c, Heli& h) { c.engines(h, &EngineRuntime::engNgRate); }},
    {"bmkhs_engMinFuel",         [](Carrier& c, Heli& h) { c.engines(h, &EngineRuntime::engMinFuel); }},
    //The drivetrain and the rotors
    {"bmkhs_rtrRpm",              [](Carrier& c, Heli& h) { c(h.state.rtrRpm); }},
    {"bmkhs_xmsnOutputRpm",       [](Carrier& c, Heli& h) { c(h.xmsnOutputRpm); }},
    {"bmkhs_xmsnDeltaRpm",        [](Carrier& c, Heli& h) { c(h.xmsnDeltaRpm); }},
    {"bmkhs_reqEngTorque",        [](Carrier& c, Heli& h) { c.rotors(h, &SimpleRotorRuntime::reqEngTorque); }},
    {"bmkhs_reqEngTorqueInstant", [](Carrier& c, Heli& h) { c.rotors(h, &SimpleRotorRuntime::reqEngTorqueInstant); }},
    {"bmkhs_rtrThrust",           [](Carrier& c, Heli& h) { c.rotors(h, &SimpleRotorRuntime::rtrThrust); }},
    {"bmkhs_rtrMoi",              [](Carrier& c, Heli& h) { c.rotors(h, &SimpleRotorRuntime::rtrMoi); }},
    {"bmkhs_rtrAzimuth",          [](Carrier& c, Heli& h) { c.rotors(h, &SimpleRotorRuntime::rtrAzimuth); }},
    //Core's rigid body where it has the aircraft. Arma's own speed has a frame of gravity on it and no lift
    {"bmkhs_rigidBodyActive", [](Carrier& c, Heli& h) { c(h.rigidBody.rigidBodyActive); }},
    {"bmkhs_rigidBodyPos",    [](Carrier& c, Heli& h) { c.position(h.rigidBody.rigidBodyPos); }},
    {"bmkhs_rigidBodyVel",    [](Carrier& c, Heli& h) { c(h.rigidBody.rigidBodyVel); }},
    {"bmkhs_rigidBodyDir",    [](Carrier& c, Heli& h) { c(h.rigidBody.rigidBodyDir); }},
    {"bmkhs_rigidBodyUp",     [](Carrier& c, Heli& h) { c(h.rigidBody.rigidBodyUp); }},
    {"bmkhs_rigidBodyAngVel", [](Carrier& c, Heli& h) { c(h.rigidBody.rigidBodyAngVel); }},
    //The motion last frame, which the accelerations are worked out from
    {"bmkhs_velWorldSpaceNoWind_prev", [](Carrier& c, Heli& h) { c(h.state.velWorldSpaceNoWind_prev); }},
    {"bmkhs_worldAccelFiltered",       [](Carrier& c, Heli& h) { c(h.state.worldAccelFiltered); }},
    {"bmkhs_angVelModelSpace",         [](Carrier& c, Heli& h) { c(h.state.angVelModelSpace); }},
    {"bmkhs_velX_prev",                [](Carrier& c, Heli& h) { c(h.state.velX_prev); }},
    {"bmkhs_velY_prev",                [](Carrier& c, Heli& h) { c(h.state.velY_prev); }},
    {"bmkhs_velZ_prev",                [](Carrier& c, Heli& h) { c(h.state.velZ_prev); }},
    {"bmkhs_accelX",                   [](Carrier& c, Heli& h) { c(h.state.accelX); }},
    {"bmkhs_accelY",                   [](Carrier& c, Heli& h) { c(h.state.accelY); }},
    {"bmkhs_accelZ",                   [](Carrier& c, Heli& h) { c(h.state.accelZ); }},
    {"bmkhs_aero_beta_g",              [](Carrier& c, Heli& h) { c(h.state.aero_beta_g); }},
    {"bmkhs_aero_beta_g_prev",         [](Carrier& c, Heli& h) { c(h.state.aero_beta_g_prev); }},
    //The wind as it is eased
    {"bmkhs_envAgl",     [](Carrier& c, Heli& h) { c(h.environment.envAgl); }},
    {"bmkhs_windSteady", [](Carrier& c, Heli& h) { c(h.environment.windSteady); }},
    {"bmkhs_gustState",  [](Carrier& c, Heli& h) { c(h.environment.gustState); }},
    //The controls
    {"bmkhs_cyclicFwdAft",          [](Carrier& c, Heli& h) { c(h.input.cyclicFwdAft); }},
    {"bmkhs_cyclicLeftRight",       [](Carrier& c, Heli& h) { c(h.input.cyclicLeftRight); }},
    {"bmkhs_pedalLeftRight",        [](Carrier& c, Heli& h) { c(h.input.pedalLeftRight); }},
    {"bmkhs_collectiveOutput",      [](Carrier& c, Heli& h) { c(h.input.collectiveOutput); }},
    {"bmkhs_collectivePickup",      [](Carrier& c, Heli& h) { c(h.input.collectivePickup); }},
    {"bmkhs_flightControlLockOut",  [](Carrier& c, Heli& h) { c(h.input.flightControlLockOut); }},
    {"bmkhs_forceTrimInterupted",   [](Carrier& c, Heli& h) { c(h.fmc.forceTrimInterupted); }},
    {"bmkhs_forceTrimPosPitch",     [](Carrier& c, Heli& h) { c(h.fmc.forceTrimPosPitch); }},
    {"bmkhs_forceTrimPosRoll",      [](Carrier& c, Heli& h) { c(h.fmc.forceTrimPosRoll); }},
    {"bmkhs_forceTrimPosYaw",       [](Carrier& c, Heli& h) { c(h.fmc.forceTrimPosYaw); }},
    {"bmkhs_prevLagInputPitch",     [](Carrier& c, Heli& h) { c(h.actuator.lagPitch.prevLagInput); }},
    {"bmkhs_prevLagOutputPitch",    [](Carrier& c, Heli& h) { c(h.actuator.lagPitch.prevLagOutput); }},
    {"bmkhs_prevLagInputRoll",      [](Carrier& c, Heli& h) { c(h.actuator.lagRoll.prevLagInput); }},
    {"bmkhs_prevLagOutputRoll",     [](Carrier& c, Heli& h) { c(h.actuator.lagRoll.prevLagOutput); }},
    {"bmkhs_prevLagInputYaw",       [](Carrier& c, Heli& h) { c(h.actuator.lagYaw.prevLagInput); }},
    {"bmkhs_prevLagOutputYaw",      [](Carrier& c, Heli& h) { c(h.actuator.lagYaw.prevLagOutput); }},
    {"bmkhs_prevLagInputColl",      [](Carrier& c, Heli& h) { c(h.actuator.lagColl.prevLagInput); }},
    {"bmkhs_prevLagOutputColl",     [](Carrier& c, Heli& h) { c(h.actuator.lagColl.prevLagOutput); }},
    {"bmkhs_rateCommandPitchOn",      [](Carrier& c, Heli& h) { c(h.input.rateCommandPitch.on); }},
    {"bmkhs_rateCommandPitchRest",    [](Carrier& c, Heli& h) { c(h.input.rateCommandPitch.rest); }},
    {"bmkhs_rateCommandPitchRef",     [](Carrier& c, Heli& h) { c(h.input.rateCommandPitch.ref); }},
    {"bmkhs_rateCommandPitchHeld",    [](Carrier& c, Heli& h) { c(h.input.rateCommandPitch.held); }},
    {"bmkhs_rateCommandPitchRate",    [](Carrier& c, Heli& h) { c(h.input.rateCommandPitch.rate); }},
    {"bmkhs_rateCommandPitchSettled", [](Carrier& c, Heli& h) { c(h.input.rateCommandPitch.settled); }},
    {"bmkhs_rateCommandRollOn",       [](Carrier& c, Heli& h) { c(h.input.rateCommandRoll.on); }},
    {"bmkhs_rateCommandRollRest",     [](Carrier& c, Heli& h) { c(h.input.rateCommandRoll.rest); }},
    {"bmkhs_rateCommandRollRef",      [](Carrier& c, Heli& h) { c(h.input.rateCommandRoll.ref); }},
    {"bmkhs_rateCommandRollHeld",     [](Carrier& c, Heli& h) { c(h.input.rateCommandRoll.held); }},
    {"bmkhs_rateCommandRollRate",     [](Carrier& c, Heli& h) { c(h.input.rateCommandRoll.rate); }},
    {"bmkhs_rateCommandRollSettled",  [](Carrier& c, Heli& h) { c(h.input.rateCommandRoll.settled); }},
    {"bmkhs_rateCommandYawOn",        [](Carrier& c, Heli& h) { c(h.input.rateCommandYaw.on); }},
    {"bmkhs_rateCommandYawRef",       [](Carrier& c, Heli& h) { c(h.input.rateCommandYaw.ref); }},
    {"bmkhs_rateCommandYawHeld",      [](Carrier& c, Heli& h) { c(h.input.rateCommandYaw.held); }},
    {"bmkhs_rateCommandYawRate",      [](Carrier& c, Heli& h) { c(h.input.rateCommandYaw.rate); }},
    {"bmkhs_rateCommandYawSettled",   [](Carrier& c, Heli& h) { c(h.input.rateCommandYaw.settled); }},
    {"bmkhs_autoPedalRegime",   [](Carrier& c, Heli& h) { c(h.input.autoPedalRegime); }},
    {"bmkhs_autoPedalHdg",      [](Carrier& c, Heli& h) { c(h.input.autoPedalHdg); }},
    {"bmkhs_autoPedalHdgSet",   [](Carrier& c, Heli& h) { c(h.input.autoPedalHdgSet); }},
    {"bmkhs_autoPedalPos",      [](Carrier& c, Heli& h) { c(h.input.autoPedalPos); }},
    {"bmkhs_autoPedalTrim",     [](Carrier& c, Heli& h) { c(h.input.autoPedalTrim); }},
    {"bmkhs_autoPedalEaseTime", [](Carrier& c, Heli& h) { c(h.input.autoPedalEaseTime); }},
    {"bmkhs_autoPedalRawPrev",  [](Carrier& c, Heli& h) { c(h.input.autoPedalRawPrev); }},
    {"bmkhs_autoPedalSprung",   [](Carrier& c, Heli& h) { c(h.input.autoPedalSprung); }},
    {"bmkhs_autoPedalClimb",    [](Carrier& c, Heli& h) { c(h.input.autoPedalClimb); }},
    {"bmkhs_autoPedalKeyTime",  [](Carrier& c, Heli& h) { c(h.input.autoPedalKeyTime); }},
    {"bmkhs_autoPedalTapDeg",   [](Carrier& c, Heli& h) { c(h.input.autoPedalTapDeg); }},
};

void carryAll(Carrier& c, Heli& h) {
    c.open();
    for (const Carried& carried : CARRIED) carried.carry(c, h);
    c.close();
    //The loops, in fn_dllSwitch's order
    c.open();
    for (EngineRuntime& runtime : h.engineRuntime) c(runtime.pid_engine);
    c(h.input.rateCommandPitch.pid);
    c(h.input.rateCommandRoll.pid);
    c(h.input.rateCommandYaw.pid);
    c(h.fmc.pid_autoPedalHdg);
    c(h.fmc.pid_autoPedalNtt);
    c(h.fmc.pid_autoPedalAero);
    c.close();
}

}

std::string armaCarryNames() {
    Writer w;
    w.open();
    for (const Carried& carried : CARRIED) w.put(carried.name);
    w.close();
    return w.text;
}

std::string armaCarryOut(int id) {
    Writer w;
    Carrier c{.out = &w};
    w.open();
    carryAll(c, coreHeli(id));
    w.close();
    return w.text;
}

std::string armaCarryIn(int id, const std::vector<double>& state) {
    Heli& heli = coreHeli(id);
    if (!heli.configured) return "The aircraft is not configured here.";
    Carrier c{.in = &state};
    carryAll(c, heli);
    if (c.at != state.size()) return "The SQF hands over " + std::to_string(state.size()) + " numbers, this DLL reads " + std::to_string(c.at) + ".";
    //It has been flying: not its first frame, whatever its engine is doing
    heli.engFirstFrame = false;
    heli.input.autoPedalFeed.reset();
    return "";
}

}
