/* ----------------------------------------------------------------------------
Function: engineSeedRunning

Description:
    An aircraft placed running - a mission's flying start, a sim's hot start -
    starts running, not from rest. In order, each step on the last one's result:

        controls  each at the position it declares as running; in the air the
                  parking brake is released
        engines   ON at FLY, and the drivetrain at governed speed
        systems   solved once, so the buses and the hydraulics are up
        level     in the air, the fall before Core's first frame taken out
        controls  in trim, in the air (trimSeedRunning)
        load      each engine settled at the torque that takes (engineSeedLoad)

    The entry has sat it on its wheels first (Sim.wheelsPlaced), so on the
    ground or in the air is known.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/core/core.hpp"

#include "functions/engine/engine.hpp"

namespace bmkhs {

namespace {

//Nothing held it up before Core's first frame. It starts level at the speed it has, and this frame's flight sees
//that; the accelerations start from it, so the change is not read as a g load.
void seedVelocity(Heli& heli) {
    State& state = heli.state;
    Sim& sim     = heli.sim;
    const Vec3 right = vectorCrossProduct(sim.vectorDir, sim.vectorUp);

    sim.velocity.z          = 0.0;
    sim.velocityModelSpace  = Vec3{vectorDotProduct(sim.velocity, right), vectorDotProduct(sim.velocity, sim.vectorDir),
        vectorDotProduct(sim.velocity, sim.vectorUp)};
    heli.rigidBody.rigidBodyVel = sim.velocity;
    stateVelocities(heli);

    state.velWorldSpaceNoWind_prev = state.velWorldSpaceNoWind;
    state.bodyAccel                = Vec3{right.z, sim.vectorDir.z, sim.vectorUp.z} * GRAVITY;
    state.velX_prev = state.velModelSpaceNoWind.x;
    state.velY_prev = state.velModelSpaceNoWind.y;
    state.velZ_prev = state.velModelSpaceNoWind.z;
    state.accelX = 0.0;
    state.accelY = 0.0;
    state.accelZ = 0.0;
}

}

void engineSeedRunning(Heli& heli) {
    if (heli.engines.empty()) return;

    for (const auto& control : heli.controls.ctrlList) {
        if (control.running) controlSet(heli, control.variableName, *control.running);
    }
    //The parking brake is set on the ground, its rest, and released in the air
    const auto brake = heli.controls.ctrlIndex.find(heli.suspension.brakeControl);
    if (!heli.suspension.brakeControl.empty() && brake != heli.controls.ctrlIndex.end() && !stateOnGround(heli)) {
        const auto& positions = heli.controls.ctrlList[brake->second].positions;
        for (std::size_t p = 0; p < positions.size(); ++p) {
            if (positions[p].value != 0.0) continue;
            controlSet(heli, heli.suspension.brakeControl, static_cast<int>(p));
            break;
        }
    }
    for (std::size_t e = 0; e < heli.engines.size(); ++e) {
        const Engine& engine   = heli.engines[e];
        EngineRuntime& runtime = heli.engineRuntime[e];
        if (runtime.engFailed) continue;

        runtime.engState           = EngState::on;
        runtime.engPowerLeverState = EngPowerLeverState::fly;
        controlSet(heli, "eng" + std::to_string(e + 1) + "PwrLvr", 2);
        //Already at FLY: no light-off to take residual heat from
        runtime.engPrevLever = EngPowerLeverState::fly;
        //The freewheel gripping
        runtime.engClutch        = true;
        runtime.engFreewheelGrip = 1.0;
        //The lever has travelled
        runtime.engLeverSched = engine.fuelFly;
    }

    //The drivetrain at governed speed, on the shaft reference the transmission and Nr read
    const double governedRpm = heli.engines[0].npFly * heli.engDesignRpm;
    heli.xmsnOutputRpm = governedRpm;
    heli.state.rtrRpm  = governedRpm / heli.engDesignRpm;

    //Nothing to solve without systems: the solve returns at once
    systemsSolve(heli, GT_SEED_SYSTEMS_SEC);

    if (heli.sim.placedInAir && !stateOnGround(heli)) seedVelocity(heli);

    const TrimLoad load = trimSeedRunning(heli);
    engineSeedLoad(heli, load.torque, load.rotorTq);
}

}
