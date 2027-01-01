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
    Dcs& dcs = dcsEntry();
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

    sim.movesAircraft  = true;
    sim.airGiven       = dcs.airGiven;
    sim.airTemperature = dcs.airTemperature - DEG_C_TO_KELVIN;
    sim.airPressure    = dcs.airPressure / 100.0;   //Pa to hPa
    sim.airDensity     = dcs.airDensity;
    sim.airWind        = frameToCore(Game::dcs, Axes::world, Quantity::vector, dcs.airWind);

    sim.massGiven    = dcs.massGiven;
    //DCS's mass, with the loads it has not been told of yet - all of it on the first frame
    double mass = dcs.mass;
    Vec3 moment = dcs.centerOfMass * dcs.mass;
    for (const DcsLoad* load : dcs.loads()) {
        mass  += load->mass - load->told;
        moment = moment + (load->position * load->mass) - (load->toldPosition * load->told);
    }
    sim.mass         = mass;
    sim.centerOfMass = frameToCore(Game::dcs, Axes::model, Quantity::vector, mass > 0.0 ? moment * (1.0 / mass) : dcs.centerOfMass);
}

}
