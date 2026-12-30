/* ----------------------------------------------------------------------------
Function: armaUpdate, armaPublished

Description:
    armaUpdate flies one frame and answers with an array for parseSimpleArray:
      [rigid body, force, moment, rain rate, log, wheels, weight, fuel, animations, after]
    rigid body - [posASL, velocity, dir, up, angular velocity], world space, to
                 place the aircraft by; empty where Arma's physics has it
    force      - Model space, N s at the center of mass, and its moment, N m s,
                 right-handed. For Arma's physics
    wheels     - [position, dir, up] where they hold the aircraft, [0] where they
                 only stop it, else empty
    weight     - [mass, center of mass], empty where Core has not worked it out
    fuel       - Arma's fuel fraction, -1 to leave it
    animations - Each wheel's [stroke, swivel], where one is to move; the stroke -1 where never set
    after      - armaAfter's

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

//A row of numbers for each rotor
template <std::size_t N>
void rows(Writer& w, const std::vector<std::array<double, N>>& rotors) {
    w.open();
    for (const std::array<double, N>& rotor : rotors) {
        w.open();
        for (const double v : rotor) w.put(v);
        w.close();
    }
    w.close();
}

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
    {"bmkhs_accelX",                       [](Writer& w, const Heli& h) { w.put(h.state.accelX); }},
    {"bmkhs_accelY",                       [](Writer& w, const Heli& h) { w.put(h.state.accelY); }},
    {"bmkhs_velWorldSpaceNoWind",          [](Writer& w, const Heli& h) { w.put(h.state.velWorldSpaceNoWind); }},
    {"bmkhs_velWorldSpaceFiltered",        [](Writer& w, const Heli& h) { w.put(h.state.velWorldSpaceFiltered); }},
    {"bmkhs_velWorldSpaceNoWindFiltered",  [](Writer& w, const Heli& h) { w.put(h.state.velWorldSpaceNoWindFiltered); }},
    {"bmkhs_velModelSpaceNoWindFiltered",  [](Writer& w, const Heli& h) { w.put(h.state.velModelSpaceNoWindFiltered); }},
    {"bmkhs_windSpeed",                    [](Writer& w, const Heli& h) { w.put(h.environment.windSpeed); }},
    {"bmkhs_windDirFrom",                  [](Writer& w, const Heli& h) { w.put(h.environment.windDirFrom); }},
    {"bmkhs_gwt",                          [](Writer& w, const Heli& h) { w.put(h.mass.gwt); }},
    {"bmkhs_cg",                           [](Writer& w, const Heli& h) { w.put(h.mass.cg); }},
    {"bmkhs_rigidBodyPos",                 [](Writer& w, const Heli& h) { w.put(h.rigidBody.rigidBodyPos); }},
    {"bmkhs_stabilatorPosition",           [](Writer& w, const Heli& h) { w.put(h.stabilatorPosition); }},
    {"bmkhs_attHoldDesiredPos",            [](Writer& w, const Heli& h) { w.put(h.fmc.attHoldDesiredPos); }},
    {"bmkhs_fmcSasPitchOut",               [](Writer& w, const Heli& h) { w.put(h.fmc.fmcSasPitchOut); }},
    {"bmkhs_fmcSasRollOut",                [](Writer& w, const Heli& h) { w.put(h.fmc.fmcSasRollOut); }},
    {"bmkhs_fmcSasYawOut",                 [](Writer& w, const Heli& h) { w.put(h.fmc.fmcSasYawOut); }},
    {"bmkhs_fmcAttHoldCycPitchOut",        [](Writer& w, const Heli& h) { w.put(h.fmc.fmcAttHoldCycPitchOut); }},
    {"bmkhs_fmcAttHoldCycRollOut",         [](Writer& w, const Heli& h) { w.put(h.fmc.fmcAttHoldCycRollOut); }},
    {"bmkhs_fmcHdgHoldPedalYawOut",        [](Writer& w, const Heli& h) { w.put(h.fmc.fmcHdgHoldPedalYawOut); }},
    {"bmkhs_fmcAltHoldCollOut",            [](Writer& w, const Heli& h) { w.put(h.fmc.fmcAltHoldCollOut); }},
    {"bmkhs_mixPitchOut",                  [](Writer& w, const Heli& h) { w.put(h.fmc.mixPitchOut); }},
    {"bmkhs_mixRollOut",                   [](Writer& w, const Heli& h) { w.put(h.fmc.mixRollOut); }},
    {"bmkhs_mixYawOut",                    [](Writer& w, const Heli& h) { w.put(h.fmc.mixYawOut); }},
    {"bmkhs_autoTaxiSpd",                  [](Writer& w, const Heli& h) { w.put(h.input.autoTaxiSpd); }},
    {"bmkhs_autoTaxiOut",                  [](Writer& w, const Heli& h) { w.put(h.input.autoTaxiOut); }},
    {"bmkhs_autoTaxiRollOut",              [](Writer& w, const Heli& h) { w.put(h.input.autoTaxiRollOut); }},
    {"bmkhs_autoTaxiRegime",               [](Writer& w, const Heli& h) {
        constexpr const char* WORDS[] = {"off", "taxi", "takeoff", "climb"};
        w.put(WORDS[static_cast<std::size_t>(h.input.autoTaxiRegime)]);
    }},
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
    {"bmkhs_propCollState",      [](Writer& w, const Heli& h) { w.put(propCollStateName(h.input.propCollState)); }},
    {"bmkhs_propCollCmd",        [](Writer& w, const Heli& h) { w.put(h.input.propCollCmd); }},
    {"bmkhs_propCollRoom",       [](Writer& w, const Heli& h) { w.put(h.input.propCollRoom); }},
    {"bmkhs_frameSteps",         [](Writer& w, const Heli& h) { w.put(static_cast<double>(h.state.frameSteps)); }},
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
    //Where the BET rotor has its blades - fn_rotorBladeAngles
    {"bmkhs_dllForces",          [](Writer& w, const Heli& h) { w.put(std::string_view(coreSettings().keepsForces() ? debugForces(h) : std::string())); }},
    {"bmkhs_rotorCone",          [](Writer& w, const Heli& h) {
        w.open();
        for (const double cone : h.rotorState.rotorCone) w.put(cone);
        w.close();
    }},
    {"bmkhs_rotorFlap",          [](Writer& w, const Heli& h) { rows(w, h.rotorState.rotorFlap); }},
    {"bmkhs_rotorFeather",       [](Writer& w, const Heli& h) { rows(w, h.rotorState.rotorFeather); }},
    {"bmkhs_rtrImbalance",       [](Writer& w, const Heli& h) {
        w.open();
        for (const RotorRuntime& runtime : h.rotorRuntime) w.put(runtime.rtrImbalance);
        w.close();
    }},
};

}

std::span<const Published> armaPublished() {
    return PUBLISHED;
}

std::string armaUpdate(int id, const std::vector<double>& state) {
    Heli& heli = coreHeli(id);
    if (!heli.configured || state.empty()) return "";
    if (!armaState(heli, std::vector<double>(state.begin() + 1, state.end()))) return "";
    std::vector<std::array<double, 2>> animated;
    for (const Wheel& wheel : heli.suspension.wheels) animated.push_back({wheel.strokeAnimated, wheel.castorAnimated});
    coreUpdate(heli, state[0]);

    Writer w;
    w.text.reserve(6144);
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
    if (heli.suspension.suspWritten && heli.suspension.suspHeldPose) {
        w.put(heli.suspension.suspHeldPose->posWorld);
        w.put(heli.suspension.suspHeldPose->vectorDir);
        w.put(heli.suspension.suspHeldPose->vectorUp);
    } else if (heli.suspension.suspStop) {
        w.put(0.0);
    }
    w.close();
    w.open();
    if (heli.massWritten) {
        w.put(heli.mass.gwt);
        w.put(heli.sim.centerOfMass);
        heli.massWritten = false;
    }
    w.close();
    w.put(heli.fuelWrite.value_or(-1.0));
    heli.fuelWrite.reset();
    w.open();
    bool moved = false;
    for (std::size_t i = 0; i < animated.size(); ++i) {
        const Wheel& wheel = heli.suspension.wheels[i];
        moved = moved || wheel.strokeAnimated != animated[i][0] || wheel.castorAnimated != animated[i][1];
    }
    if (moved) {
        for (const Wheel& wheel : heli.suspension.wheels) {
            w.open();
            w.put(wheel.strokeAnimated);
            w.put(wheel.castorAnimated);
            w.close();
        }
    }
    w.close();

    armaAfter(w, id);
    w.close();
    return w.text;
}

}