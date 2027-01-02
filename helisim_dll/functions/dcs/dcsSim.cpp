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

#include <algorithm>

#include "functions/core/core.hpp"

namespace bmkhs {

void dcsSim(Heli& heli) {
    Dcs& dcs = dcsEntry();
    Sim& sim       = heli.sim;

    //Core's rates are Arma's, left-handed (3.8); DCS's are right-handed
    //The pack's forward and up, where its model is drawn at another pitch than DCS's
    const DcsPack& pack = heli.dcsPack;
    const double c      = cosDeg(pack.pitch);
    const double s      = sinDeg(pack.pitch);
    frameMotion(heli, Game::dcs, FrameMotion{dcs.position, dcs.velocity, dcs.angularVelocity * -1.0, (dcs.forward * c) - (dcs.up * s), (dcs.up * c) + (dcs.forward * s)});
    //And its origin, from DCS's. Its height is its gear's
    const Vec3 right = vectorCrossProduct(sim.vectorDir, sim.vectorUp);
    sim.posWorld     = sim.posWorld - (((right * pack.origin.x) + (sim.vectorDir * pack.origin.y)) + (sim.vectorUp * pack.origin.z));
    sim.posASL       = sim.posWorld - (sim.vectorUp * pack.gearHeight);
    sim.terrainHeightASL = dcs.surfaceHeight;
    //getPos: its height above the ground under it, objects included
    sim.pos   = Vec3{sim.posASL.x, sim.posASL.y, sim.posASL.z - dcs.surfaceHeightObjects};
    sim.pitch = deg(dcs.pitch);
    sim.bank  = deg(dcs.roll);
    if (pack.pitch != 0.0) {
        sim.pitch = asinDeg(std::clamp(sim.vectorDir.z, -1.0, 1.0));
        sim.bank  = atan2Deg(-right.z, sim.vectorUp.z);
    }

    //DCS's suspension holds it on the ground, and DCS's physics moves it
    sim.isTouchingGround = dcs.contact;
    sim.epeContactStart  = false;
    for (std::size_t i = 0; i < heli.suspension.wheels.size(); ++i) heli.suspension.wheelCompression[i] = dcs.contact ? heli.suspension.wheels[i].sag : -1.0;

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
    sim.centerOfMass = dcsPositionToCore(heli, mass > 0.0 ? moment * (1.0 / mass) : dcs.centerOfMass);
}

}
