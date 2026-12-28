/* ----------------------------------------------------------------------------
Function: coreUpdate

Description:
    Updates all of the modules core functions. Runs the whole frame for one
    helicopter. Does nothing until the helicopter is initialised and configured.

Parameters:
    heli      - The helicopter [Heli]
    deltaTime - Frame time, s. The caller's, as the DLL reads no sim's clock [Number]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/core/core.h"

#include <algorithm>
#include <cmath>

#include "functions/core/core.hpp"

namespace bmkhs {

namespace {

//The sim's aircraft put where a step's rigid body left it, for the next step to work from. The surface under it is the frame's.
void moveSim(Heli& heli) {
    Sim& sim              = heli.sim;
    const RigidBody& body = heli.rigidBody;

    sim.pos      = Vec3{body.writtenPosASL.x, body.writtenPosASL.y, sim.pos.z + (body.writtenPosASL.z - sim.posASL.z)};
    sim.posASL   = body.writtenPosASL;
    sim.posWorld = body.rigidBodyPos;
    sim.moved    = false;
    sim.velocity = body.rigidBodyVel;
    sim.vectorDir = body.rigidBodyDir;
    sim.vectorUp  = body.rigidBodyUp;

    const Vec3 right       = vectorCrossProduct(sim.vectorDir, sim.vectorUp);
    sim.velocityModelSpace = Vec3{vectorDotProduct(sim.velocity, right), vectorDotProduct(sim.velocity, sim.vectorDir), vectorDotProduct(sim.velocity, sim.vectorUp)};
    sim.angularVelocityModelSpace = body.rigidBodyAngVel;
    sim.direction = std::fmod(atan2Deg(sim.vectorDir.x, sim.vectorDir.y) + 360.0, 360.0);
    sim.pitch     = asinDeg(std::clamp(sim.vectorDir.z, -1.0, 1.0));
    sim.bank      = atan2Deg(-right.z, sim.vectorUp.z);
}

}

void coreUpdate(Heli& heli, double deltaTime) {
    //Last frame's forces have been taken
    heli.force  = Vec3{};
    heli.moment = Vec3{};
    heli.dbgForces.clear();

    //Repair - before the idle gate: a shut-down aircraft is repaired with nobody aboard
    repair(heli);

    //Idle gate - no player aboard and nothing left running
    const bool engineRunning = std::any_of(heli.engineRuntime.begin(), heli.engineRuntime.end(),
        [](const EngineRuntime& engine) { return engine.engState != EngState::off; });
    if (!heli.sim.crewHasPlayer
        && !engineRunning
        && heli.state.rtrRpm <= 0.01
        && !heli.systems.apuOn
        && !heli.systems.battBusOn) {
        //The frame clock keeps running: the wheels need the frame time, and the first frame awake does not see the whole wait
        stateDeltaTime(heli, deltaTime);
        //The wheels hold a parked aircraft; Core's rigid body has it until they do
        suspensionUpdate(heli);
        rigidBodyUpdate(heli);
        return;
    }

    stateDeltaTime(heli, deltaTime);

    //The steps this frame is worked in - one, unless it is long and Core's rigid body moves the aircraft: a sim's physics
    //moves it only once a frame, so there is nothing between to work from
    const double frameTime = heli.state.deltaTime;
    const int steps        = heli.rigidBody.rigidBodyActive ? std::max(static_cast<int>(std::ceil(frameTime / CORE_STEP_MAX)), 1) : 1;
    const double stepTime  = frameTime / steps;
    heli.state.frameSteps  = steps;

    //Environment
    environment(heli);

    for (int step = 0; step < steps; ++step) {
        heli.state.deltaTime = stepTime;
        //The force rows are the last step's
        heli.dbgForces.clear();

        //State
        stateVelocities(heli);
        stateAccelerations(heli);
        stateAltitude(heli);

        //G-stress fatigue
        damageGStress(heli);

        //Input
        trimUpdate(heli);
        fmc(heli);
        inputUpdate(heli);

        stateAeroValues(heli);

        //Once a frame, for all of it
        if (step == 0) {
            heli.state.deltaTime = frameTime;
            //Fuel
            fuelUpdate(heli);
            fuelMgmtUpdate(heli);

            //Mass and Balance
            massUpdate(heli);
            heli.state.deltaTime = stepTime;
        }

        //Engines
        engineUpdate(heli);

        //Transmission
        transmissionUpdate(heli);

        //Nr, from the RPM the transmission just published
        stateRtrRpm(heli);

        //Systems - once a frame, for all of it
        if (step == 0) {
            heli.state.deltaTime = frameTime;
            systemsUpdate(heli);
            heli.state.deltaTime = stepTime;
        }

        //Flight Model
        coreUpdateFlightModel(heli);

        //Wheels - after the flight model's forces, before the state goes out
        suspensionUpdate(heli);
        //Core's rigid body - after every force of the step
        rigidBodyUpdate(heli);

        if (step + 1 == steps) break;
        //The sim's physics has it now: the rest of the frame is the sim's
        if (!heli.rigidBody.rigidBodyActive) {
            heli.state.frameSteps = step + 1;
            break;
        }
        moveSim(heli);
    }
    //Flight log - to Core's log, for analysis
    debugFlightLog(heli);

    //The rest of fn_coreUpdate is the sim's: damageEffects' camera shake, the network, the displays and the debug readouts
}

}

void coreUpdate(int heli, double deltaTime) {
    bmkhs::Heli& helicopter = bmkhs::coreHeli(heli);
    if (!helicopter.initialised || !helicopter.configured) return;

    bmkhs::coreUpdate(helicopter, deltaTime);
}
