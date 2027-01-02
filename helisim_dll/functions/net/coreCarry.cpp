/* ----------------------------------------------------------------------------
Function: coreCarried

Description:
    The running state of the groups with no list of their own: the engines, the
    drivetrain and the rotors, the rigid body, the motion, the wind, the controls
    and the trims. Each entry is the SQF's variable and where it is here.

Returns:
    The list
---------------------------------------------------------------------------- */
#include "functions/net/carry.h"

namespace bmkhs {

namespace {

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
    {"bmkhs_reqEngTorque",        [](Carrier& c, Heli& h) { c.rotors(h, &RotorRuntime::reqEngTorque); }},
    {"bmkhs_reqEngTorqueInstant", [](Carrier& c, Heli& h) { c.rotors(h, &RotorRuntime::reqEngTorqueInstant); }},
    {"bmkhs_rtrThrust",           [](Carrier& c, Heli& h) { c.rotors(h, &RotorRuntime::rtrThrust); }},
    {"bmkhs_rtrMoi",              [](Carrier& c, Heli& h) { c.rotors(h, &RotorRuntime::rtrMoi); }},
    {"bmkhs_rtrAzimuth",          [](Carrier& c, Heli& h) { c.rotors(h, &RotorRuntime::rtrAzimuth); }},
    //The blade element rotor
    {"bmkhs_rotorCone",         [](Carrier& c, Heli& h) { c.each(h.rotorState.rotorCone); }},
    {"bmkhs_rotorConeRate",     [](Carrier& c, Heli& h) { c.each(h.rotorState.rotorConeRate); }},
    {"bmkhs_rotorFlap",         [](Carrier& c, Heli& h) {
        c.open();
        for (std::array<double, 4>& flap : h.rotorState.rotorFlap) {
            c.open();
            for (double& v : flap) c(v);
            c.close();
        }
        c.close();
    }},
    {"bmkhs_rotorInducedFlow",  [](Carrier& c, Heli& h) { c.blades(h.rotorState.rotorInducedFlow); }},
    {"bmkhs_rotorElementFlow",  [](Carrier& c, Heli& h) { c.blades(h.rotorState.rotorElementFlow); }},
    {"bmkhs_rotorFlapMoment",   [](Carrier& c, Heli& h) { c.blades(h.rotorState.rotorFlapMoment); }},
    {"bmkhs_rotorBladeAzimuth", [](Carrier& c, Heli& h) { c.blades(h.rotorState.rotorBladeAzimuth); }},
    //Core's rigid body where it has the aircraft. Arma's own speed has a frame of gravity on it and no lift
    {"bmkhs_rigidBodyActive", [](Carrier& c, Heli& h) { c(h.rigidBody.rigidBodyActive); }},
    {"bmkhs_rigidBodyPos",    [](Carrier& c, Heli& h) { c.position(h.rigidBody.rigidBodyPos); }},
    {"bmkhs_rigidBodyVel",    [](Carrier& c, Heli& h) { c(h.rigidBody.rigidBodyVel); }},
    {"bmkhs_rigidBodyDir",    [](Carrier& c, Heli& h) { c(h.rigidBody.rigidBodyDir); }},
    {"bmkhs_rigidBodyUp",     [](Carrier& c, Heli& h) { c(h.rigidBody.rigidBodyUp); }},
    {"bmkhs_rigidBodyAngVel", [](Carrier& c, Heli& h) { c(h.rigidBody.rigidBodyAngVel); }},
    //The motion last frame, which the accelerations are worked out from
    {"bmkhs_velWorldSpaceNoWind_prev", [](Carrier& c, Heli& h) { c(h.state.velWorldSpaceNoWind_prev); }},
    {"bmkhs_bodyAccel",                [](Carrier& c, Heli& h) { c(h.state.bodyAccel); }},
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


}

std::span<const Carried> coreCarried() {
    return CARRIED;
}

}