/* ----------------------------------------------------------------------------
Function: armaState

Description:
    Hands a frame of Arma's state to Core: fn_dllState's array, in its order. A
    position comes as its whole meters and the rest apart: Arma writes a number
    with six figures, too few for a map's.

Parameters:
    heli  - The helicopter [Heli]
    state - The numbers [Array]

Returns:
    The array was the one this reads [Boolean]
---------------------------------------------------------------------------- */
#include "functions/arma/arma.h"
#include "functions/core/core.h"
#include "functions/frame/frame.h"

#include <algorithm>
#include <cmath>

namespace bmkhs {

namespace {

//The numbers before the wheels', which are two to a wheel
constexpr std::size_t STATE_COUNT = 58;
constexpr std::size_t PER_WHEEL   = 2;

}

bool armaState(Heli& heli, const std::vector<double>& state) {
    if (state.size() < STATE_COUNT || (state.size() - STATE_COUNT) % PER_WHEEL != 0) return false;
    std::size_t at    = 0;
    const auto number = [&] { return state[at++]; };
    const auto truth  = [&] { return state[at++] > 0.5; };
    const auto vector = [&] {
        const Vec3 v{state[at], state[at + 1], state[at + 2]};
        at += 3;
        return v;
    };
    Sim& sim         = heli.sim;
    Mission& mission = coreMission();

    mission.missionTime = number();
    mission.dayTime     = number();
    mission.overcast    = number();
    mission.rain        = number();
    mission.fog         = number();
    mission.gusts       = number();
    mission.wind        = vector();

    FrameMotion motion;
    motion.position  = vector();
    motion.position  = motion.position + vector();
    const Vec3 offset = vector();
    motion.velocity  = vector();
    motion.forward   = vector();
    motion.up        = vector();
    frameMotion(heli, Game::arma, motion);
    //Arma places an aircraft by a second point, that rides on the gear animation
    sim.posASL                    = sim.posWorld + offset;
    sim.angularVelocityModelSpace = vector();
    const double height           = number();
    sim.pos                       = Vec3{sim.posASL.x, sim.posASL.y, height};
    sim.terrainHeightASL          = number();
    const Vec3 right              = vectorCrossProduct(sim.vectorDir, sim.vectorUp);
    sim.pitch                     = deg(std::asin(std::clamp(sim.vectorDir.z, -1.0, 1.0)));
    sim.bank                      = deg(std::atan2(-right.z, sim.vectorUp.z));

    sim.centerOfMass = vector();
    sim.mass         = number();
    sim.fuel         = number();

    sim.isTouchingGround = truth();
    sim.placedInAir      = !sim.isTouchingGround && height >= 0.15;
    //Seconds since it last touched something: fn_rigidBodyContact's
    heli.rigidBody.rigidBodyContactTime = std::max(heli.rigidBody.rigidBodyContactTime, mission.missionTime - number());
    //Core did not run the frame before this one: it takes the aircraft again from where Arma has it
    //- or, given it by its last owner, goes on with that one's speed and rates from where this machine draws it
    const bool taken = truth();
    if (taken) heli.input.propCollState = PropCollState::off;
    if (taken && heli.netReceived) {
        heli.rigidBody.rigidBodyPos = sim.posWorld;
        heli.rigidBody.rigidBodyDir = sim.vectorDir;
        heli.rigidBody.rigidBodyUp  = sim.vectorUp;
        //The accelerations start from that speed, so the change is not read as a load
        if (heli.rigidBody.rigidBodyActive) trimSeedVelocity(heli, heli.rigidBody.rigidBodyVel);
    } else if (taken) {
        heli.rigidBody.rigidBodyActive = false;
    }
    heli.netReceived = false;
    sim.crewHasPlayer   = truth();
    sim.timeAccelerated = truth();
    sim.wheelsPlaced    = truth();
    sim.moved           = truth();
    sim.isEngineOn      = truth();
    //Placed running, the editor's Hot Start among it
    if (truth()) heli.engFirstFrame = true;

    sim.inputGiven           = true;
    sim.piloted              = truth();
    sim.currentPilotIsPlayer = sim.piloted;
    sim.pitchScheme          = static_cast<int>(number());
    sim.rollScheme           = static_cast<int>(number());
    sim.pedalScheme          = static_cast<int>(number());
    sim.keyboardCollective   = truth();
    sim.inputPitch           = number();
    sim.inputRoll            = number();
    sim.inputPedal           = number();
    sim.inputPedalBind       = number();
    sim.inputCollective      = number();
    sim.inputCollectiveMoved = truth();
    sim.inputCollectiveKey   = static_cast<int>(number());

    //The surface under each wheel.
    sim.wheelGround.clear();
    while (at < state.size()) {
        const bool hit      = truth();
        const double height = number();
        sim.wheelGround.push_back({hit, height});
    }
    return true;
}

}