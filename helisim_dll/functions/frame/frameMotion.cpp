/* ----------------------------------------------------------------------------
Function: frameMotion

Description:
    Hands a helicopter's motion from a game to the model. The game gives what
    it knows in its own world axes; this turns it into Core's and works out
    the rest - the heading, and the motion along and about the aircraft's own
    axes - so those are found one way for every game, not by each game's own
    convention for a heading or an angle.

Parameters:
    heli   - The helicopter [Heli]
    game   - The game the motion is from [Game]
    motion - Its position, velocity, angular velocity and its forward and up
             axes, in the game's world axes [FrameMotion]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/frame/frame.h"

#include "functions/core/core.h"

namespace bmkhs {

void frameMotion(Heli& heli, Game game, const FrameMotion& motion) {
    Sim& sim = heli.sim;

    sim.posASL    = frameToCore(game, Axes::world, Quantity::vector, motion.position);
    //One point: Arma alone places an aircraft by a second, getPosASL, that rides on the gear animation
    sim.posWorld  = sim.posASL;
    sim.velocity  = frameToCore(game, Axes::world, Quantity::vector, motion.velocity);
    sim.vectorDir = frameToCore(game, Axes::world, Quantity::vector, motion.forward);
    sim.vectorUp  = frameToCore(game, Axes::world, Quantity::vector, motion.up);
    const Vec3 angularVelocity = frameToCore(game, Axes::world, Quantity::rotation, motion.angularVelocity);

    //Heading, deg clockwise from north
    sim.direction = std::fmod(atan2Deg(sim.vectorDir.x, sim.vectorDir.y) + 360.0, 360.0);

    //Along and about the aircraft's own axes
    const Vec3 right = vectorCrossProduct(sim.vectorDir, sim.vectorUp);
    sim.velocityModelSpace = Vec3{
        vectorDotProduct(sim.velocity, right),
        vectorDotProduct(sim.velocity, sim.vectorDir),
        vectorDotProduct(sim.velocity, sim.vectorUp)
    };
    sim.angularVelocityModelSpace = Vec3{
        vectorDotProduct(angularVelocity, right),
        vectorDotProduct(angularVelocity, sim.vectorDir),
        vectorDotProduct(angularVelocity, sim.vectorUp)
    };
}

}
