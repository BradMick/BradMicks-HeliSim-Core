/* ----------------------------------------------------------------------------
Function: dcsSim

Description:
    Hands what DCS gave for the frame to Core, as what Core reads of a sim -
    Arma's commands, under their names (3.3).

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/dcs/dcs.h"

#include "functions/core/core.h"
#include "functions/frame/frame.h"

#include "functions/core/core.hpp"

namespace bmkhs {

void dcsSim(Heli& heli) {
    const Dcs& dcs = dcsEntry();
    Sim& sim       = heli.sim;

    //Core's rates are Arma's, left-handed (3.8); DCS's are right-handed
    frameMotion(heli, Game::dcs, FrameMotion{dcs.position, dcs.velocity, dcs.angularVelocity * -1.0, dcs.forward, dcs.up});
    sim.terrainHeightASL = dcs.surfaceHeight;
    //getPos: its height above the ground under it, objects included
    sim.pos   = Vec3{sim.posASL.x, sim.posASL.y, sim.posASL.z - dcs.surfaceHeightObjects};
    sim.pitch = deg(dcs.pitch);
    sim.bank  = deg(dcs.roll);

    //DCS's suspension holds it on the ground, and DCS's physics moves it
    sim.isTouchingGround = dcs.contact;
    sim.epeContactStart  = false;

    //An EFM flies the player's own aircraft
    sim.crewHasPlayer        = true;
    sim.currentPilotIsPlayer = true;
    sim.isEngineOn           = dcs.engineOn;
    sim.placedInAir          = dcs.placedInAir;

    sim.airGiven       = dcs.airGiven;
    sim.airTemperature = dcs.airTemperature - DEG_C_TO_KELVIN;
    sim.airPressure    = dcs.airPressure / 100.0;   //Pa to hPa
    sim.airDensity     = dcs.airDensity;
    sim.airWind        = frameToCore(Game::dcs, Axes::world, Quantity::vector, dcs.airWind);

    sim.massGiven    = dcs.massGiven;
    sim.mass         = dcs.mass;
    sim.centerOfMass = frameToCore(Game::dcs, Axes::model, Quantity::vector, dcs.centerOfMass);
}

}
